//  ╔══════════════════════════════════════════════════════════════════╗
//  ║  LilyGO T-CAN485 – AC Monitor & Control                         ║
//  ║  ESP32 + TWAI (BMW K-CAN) + MCP2515 (ZombieVerter)              ║
//  ║                                                                  ║
//  ║  BMW K-CAN (100 kbps, TWAI):                                     ║
//  ║    RX: 0x2D2 → refrigerant pressure                              ║
//  ║    RX: 0x242 → AC button state                                   ║
//  ║    RX: 0x678 → UDS response (temp/fan dials, evaporator temp)   ║
//  ║                                                                  ║
//  ║  ZombieVerter CAN (500 kbps, MCP2515):                           ║
//  ║    TX: 0x500 @ 100ms → [heater, compressor, fan, pressure, evap]║
//  ║                                                                  ║
//  ║  Safety Features:                                                ║
//  ║    • CAN watchdog (2s timeout)                                   ║
//  ║    • Pressure limits (2–22 bar)                                  ║
//  ║    • Evaporator freeze protection (3–5°C hysteresis)             ║
//  ╚══════════════════════════════════════════════════════════════════╝

#include <Arduino.h>
#include "driver/twai.h"
#include "pins.h"
#include <FastLED.h>
#include <ACAN2515.h>

// MCP2515 CAN controller - using dedicated SPI instance like Battery-Emulator
SPIClass SPI_MCP2515;
static ACAN2515* zombieCAN = nullptr;

// ZombieVerter CAN broadcast
static constexpr uint32_t ZOMBIE_CAN_ID       = 0x500;
static constexpr uint32_t ZOMBIE_TX_INTERVAL  = 100;  // Broadcast every 100ms

// WS2812B LED
CRGB leds[WS2812B_COUNT];

// ── CAN IDs ───────────────────────────────────────────────────────────
static constexpr uint32_t ID_PRESSURE  = 0x2D2;
static constexpr uint32_t ID_AC_STATE  = 0x242;
static constexpr uint32_t ID_UDS_REQ   = 0x6F1;
static constexpr uint32_t ID_UDS_RESP  = 0x678;

// ── Passive frame config ──────────────────────────────────────────────
static constexpr float   PRESSURE_SCALE = 0.5f;
static constexpr uint8_t AC_BIT_MASK    = 0x01;

// ── UDS / ISO-TP config ───────────────────────────────────────────────
static constexpr uint8_t UDS_REQ_ADDR  = 0x78;
static constexpr uint8_t UDS_RESP_ADDR = 0xF1;
static constexpr uint8_t UDS_SID       = 0x30;
static constexpr uint8_t UDS_DID_HIGH  = 0x16;
static constexpr uint8_t UDS_DID_LOW   = 0x01;

static constexpr uint8_t IDX_EVAP_TEMP_A      = 8;
static constexpr uint8_t IDX_EVAP_TEMP_B      = 9;
static constexpr uint8_t IDX_TEMP_DIAL        = 12;
static constexpr uint8_t IDX_FAN_DIAL         = 14;
static constexpr uint8_t IDX_AC_COMPRESSOR_FL = 16;

static const uint8_t UDS_REQUEST[8]   = { UDS_REQ_ADDR, 0x03, UDS_SID, UDS_DID_HIGH, UDS_DID_LOW, 0x00, 0x00, 0x00 };
static const uint8_t UDS_FLOW_CTRL[8] = { UDS_REQ_ADDR, 0x30, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00 };

static constexpr uint32_t UDS_POLL_MS       = 300;
static constexpr uint32_t PRINT_INTERVAL_MS = 1000;

// ── Control thresholds ────────────────────────────────────────────────
static constexpr uint8_t  HEATER_TEMP_MIN     = 155;
static constexpr uint8_t  HEATER_FAN_MIN      = 1;

static constexpr float    COMP_PRESSURE_MIN   = 2.0f;
static constexpr float    COMP_PRESSURE_MAX   = 22.0f;

static constexpr int8_t   EVAP_FREEZE_CUTOUT  = 3;
static constexpr int8_t   EVAP_FREEZE_RESET   = 5;

static constexpr uint32_t CAN_TIMEOUT_MS      = 2000;

// ── Fan curve constants ───────────────────────────────────────────────
static constexpr float FAN_FLOOR_BAR   = 8.0f;
static constexpr float FAN_RAMP_START  = 13.0f;
static constexpr float FAN_RAMP_END    = 18.0f;
static constexpr float FAN_DUTY_FLOOR  = 0.35f;
static constexpr float FAN_DUTY_MAX    = 0.85f;

// ── Shared state (written by RX task, read by loop) ──────────────────
static portMUX_TYPE      g_pressureMux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    g_pressure    = 0.0f;
static volatile bool     g_pressureRx  = false;

static volatile bool     g_acState = false;
static volatile bool     g_acRx    = false;

static volatile uint8_t  g_fanDial  = 0;
static volatile uint8_t  g_tempDial = 0;
static volatile bool     g_fanRx    = false;
static volatile bool     g_tempRx   = false;

static volatile uint8_t  g_evapTempRawA   = 0;
static volatile uint8_t  g_evapTempRawB   = 0;
static volatile uint8_t  g_compressorFlag = 0;
static volatile bool     g_evapRx         = false;
static volatile uint32_t g_lastEvapMs     = 0;
static volatile uint32_t g_lastFrameMs    = 0;

// ── Control state (written by loop only) ─────────────────────────────
static bool  g_evapFreezeLatched = true;
static bool  g_heaterEnable      = false;
static bool  g_compressorEnable  = false;
static float g_fanDuty           = 0.0f;

// ── ISO-TP reassembly state ───────────────────────────────────────────
struct IsoTpRx {
    bool    active   = false;
    uint8_t expectSN = 1;
    uint8_t buf[64]  = {};
    uint8_t received = 0;
    uint8_t total    = 0;
};
static IsoTpRx g_isotp;

// ─────────────────────────────────────────────────────────────────────
static float fanDutyForPressure(float bar)
{
    if (bar < FAN_FLOOR_BAR)  return 0.0f;
    if (bar < FAN_RAMP_START) return FAN_DUTY_FLOOR;
    if (bar >= FAN_RAMP_END)  return FAN_DUTY_MAX;

    float t = (bar - FAN_RAMP_START) / (FAN_RAMP_END - FAN_RAMP_START);
    return FAN_DUTY_FLOOR + t * (FAN_DUTY_MAX - FAN_DUTY_FLOOR);
}

// ─────────────────────────────────────────────────────────────────────
static void sendFrame(uint32_t id, const uint8_t* data, uint8_t len)
{
    twai_message_t msg = {};
    msg.identifier      = id;
    msg.extd            = 0;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);
    twai_transmit(&msg, pdMS_TO_TICKS(10));
}

// ─────────────────────────────────────────────────────────────────────
static void processUdsPayload(const uint8_t* p, uint8_t len)
{
    if (len < 17 || p[0] != (UDS_SID | 0x40)) {
        return;
    }

    g_tempDial       = p[IDX_TEMP_DIAL];
    g_fanDial        = p[IDX_FAN_DIAL];
    g_evapTempRawA   = p[IDX_EVAP_TEMP_A];
    g_evapTempRawB   = p[IDX_EVAP_TEMP_B];
    g_compressorFlag = p[IDX_AC_COMPRESSOR_FL];

    g_tempRx    = true;
    g_fanRx     = true;
    g_evapRx    = true;
    g_lastEvapMs = millis();
}

// ─────────────────────────────────────────────────────────────────────
static void handlePressureFrame(const twai_message_t& f)
{
    if (f.data_length_code < 1) return;

    float pressure = f.data[0] * PRESSURE_SCALE;
    portENTER_CRITICAL(&g_pressureMux);
    g_pressure = pressure;
    portEXIT_CRITICAL(&g_pressureMux);
    g_pressureRx = true;
}

// ─────────────────────────────────────────────────────────────────────
static void handleAcStateFrame(const twai_message_t& f)
{
    if (f.data_length_code < 1) return;

    g_acState = (f.data[0] & AC_BIT_MASK) != 0;
    g_acRx = true;
}

// ─────────────────────────────────────────────────────────────────────
static void handleUdsResponse(const twai_message_t& f)
{
    if (f.data_length_code < 2 || f.data[0] != UDS_RESP_ADDR) {
        return;
    }

    uint8_t pci = f.data[1];

    if ((pci & 0xF0) == 0x10) {
        uint16_t totalLen = ((uint16_t)(pci & 0x0F) << 8) | f.data[2];
        g_isotp.active   = true;
        g_isotp.total    = (uint8_t)min((uint16_t)sizeof(g_isotp.buf), totalLen);
        g_isotp.received = 0;
        g_isotp.expectSN = 1;

        uint8_t toCopy = min((uint8_t)5, g_isotp.total);
        memcpy(g_isotp.buf, &f.data[3], toCopy);
        g_isotp.received = toCopy;

        sendFrame(ID_UDS_REQ, UDS_FLOW_CTRL, 8);
    }
    else if ((pci & 0xF0) == 0x20) {
        if (!g_isotp.active) return;

        uint8_t sn = pci & 0x0F;
        if (sn != (g_isotp.expectSN & 0x0F)) {
            g_isotp.active = false;
            return;
        }

        g_isotp.expectSN++;
        uint8_t remaining = g_isotp.total - g_isotp.received;
        uint8_t toCopy = min((uint8_t)6, remaining);

        if (g_isotp.received + toCopy <= sizeof(g_isotp.buf)) {
            memcpy(&g_isotp.buf[g_isotp.received], &f.data[2], toCopy);
            g_isotp.received += toCopy;
        }

        if (g_isotp.received >= g_isotp.total) {
            g_isotp.active = false;
            processUdsPayload(g_isotp.buf, g_isotp.total);
        }
    }
}

// ─────────────────────────────────────────────────────────────────────
static void handleFrame(const twai_message_t& f)
{
    switch (f.identifier) {
        case ID_PRESSURE:
            handlePressureFrame(f);
            break;
        case ID_AC_STATE:
            handleAcStateFrame(f);
            break;
        case ID_UDS_RESP:
            handleUdsResponse(f);
            break;
        default:
            break;
    }
}

// ─────────────────────────────────────────────────────────────────────
//  RX Task – core 0
// ─────────────────────────────────────────────────────────────────────
static void canRxTask(void*)
{
    uint32_t dumpCount = 0;
    static char buf[80];

    for (;;) {
        twai_message_t msg;
        esp_err_t err = twai_receive(&msg, pdMS_TO_TICKS(100));
        if (err == ESP_ERR_TIMEOUT) continue;
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        g_lastFrameMs = millis();

        if (dumpCount < 10) {
            int n = snprintf(buf, sizeof(buf), "RX 0x%03lX [%d]",
                           (unsigned long)msg.identifier, msg.data_length_code);
            for (int i = 0; i < msg.data_length_code && i < 8; i++) {
                n += snprintf(buf + n, sizeof(buf) - n, " %02X", msg.data[i]);
            }
            Serial.println(buf);
            dumpCount++;
        }

        handleFrame(msg);
    }
}

// ─────────────────────────────────────────────────────────────────────
//  UDS Poll Task – core 0
// ─────────────────────────────────────────────────────────────────────
static void udsRequestTask(void*)
{
    twai_message_t req = {};
    req.identifier       = ID_UDS_REQ;
    req.extd             = 0;
    req.data_length_code = 8;
    memcpy(req.data, UDS_REQUEST, 8);

    for (;;) {
        // twai_transmit silently fails in TWAI_MODE_LISTEN_ONLY – that's fine
        twai_transmit(&req, pdMS_TO_TICKS(10));
        vTaskDelay(pdMS_TO_TICKS(UDS_POLL_MS));
    }
}

// ─────────────────────────────────────────────────────────────────────
//  Alert monitoring task – prints bus errors to Serial
// ─────────────────────────────────────────────────────────────────────
static void alertTask(void*)
{
    for (;;) {
        uint32_t alerts = 0;
        twai_read_alerts(&alerts, pdMS_TO_TICKS(1000));

        if (alerts & TWAI_ALERT_BUS_OFF) {
            Serial.println("[TWAI] BUS OFF – recovering…");
        }
        if (alerts & TWAI_ALERT_BUS_ERROR) {
            Serial.println("[TWAI] Bus error detected");
        }
        if (alerts & TWAI_ALERT_ERR_PASS) {
            Serial.println("[TWAI] Error passive state");
        }
        if (alerts & TWAI_ALERT_TX_FAILED) {
            Serial.println("[TWAI] TX failed");
        }
        if (alerts & TWAI_ALERT_BUS_RECOVERED) {
            Serial.println("[TWAI] Bus recovered");
        }
    }
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Update WS2812B LED status indicator
// ─────────────────────────────────────────────────────────────────────
static void updateLedStatus(bool canTimedOut)
{
    leds[0] = canTimedOut ? CRGB::Red : CRGB::Green;
    FastLED.show();
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Transmit parameters to ZombieVerter over MCP2515 CAN
// Message format (5 bytes):
//   [0] heater enable (0/1)
//   [1] compressor enable (0/1)
//   [2] fan PWM (0-100%)
//   [3] pressure (bar * 10, 0-255 → 0.0-25.5 bar)
//   [4] evap temp (signed int8, -128 to +127°C)
// ─────────────────────────────────────────────────────────────────────
static void sendZombieParameters(bool heaterEnable, bool compressorEnable, float fanDuty)
{
    float pressure;
    portENTER_CRITICAL(&g_pressureMux);
    pressure = g_pressure;
    portEXIT_CRITICAL(&g_pressureMux);

    CANMessage msg;
    msg.id = ZOMBIE_CAN_ID;
    msg.ext = false;
    msg.rtr = false;
    msg.len = 5;

    msg.data[0] = heaterEnable ? 1 : 0;
    msg.data[1] = compressorEnable ? 1 : 0;

    if (fanDuty > 0.0f) {
        float pwmPct = (1.0f - fanDuty) * 100.0f;
        msg.data[2] = (uint8_t)constrain(pwmPct, 10.0f, 90.0f);
    } else {
        msg.data[2] = 0;
    }

    msg.data[3] = (uint8_t)constrain(pressure * 10.0f, 0.0f, 255.0f);
    msg.data[4] = (int8_t)constrain((int)g_evapTempRawA, -128, 127);

    if (zombieCAN != nullptr) {
        zombieCAN->tryToSend(msg);
    }
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Print current system status to USB Serial
// ─────────────────────────────────────────────────────────────────────
static void printStatus(uint32_t now, bool canTimedOut)
{
    float pressure;
    portENTER_CRITICAL(&g_pressureMux);
    pressure = g_pressure;
    portEXIT_CRITICAL(&g_pressureMux);

    const char* timeoutStr = canTimedOut ? " [TIMEOUT]" : "";
    uint32_t lastFrameAge = g_lastFrameMs ? (now - g_lastFrameMs) : now;

    Serial.printf("[%8lu ms] CAN Last Frame        : %lu ms ago%s\n", now, lastFrameAge, timeoutStr);
    Serial.printf("[%8lu ms] Refrigerant Pressure : %s%s\n", now,
        g_pressureRx ? String(pressure, 1).c_str() : "waiting…", timeoutStr);
    Serial.printf("[%8lu ms] AC Button State       : %s%s\n", now,
        g_acRx ? (g_acState ? "ON" : "OFF") : "waiting…", timeoutStr);
    Serial.printf("[%8lu ms] Fan Dial Position     : %s%s\n", now,
        g_fanRx ? String(g_fanDial).c_str() : "waiting for UDS…", timeoutStr);
    Serial.printf("[%8lu ms] Temp Dial Position    : %s%s\n", now,
        g_tempRx ? String(g_tempDial).c_str() : "waiting for UDS…", timeoutStr);
    Serial.printf("[%8lu ms] Evap Temp Raw (A/B)   : %s%s\n", now,
        g_evapRx ? (String(g_evapTempRawA) + " / " + String(g_evapTempRawB)).c_str() : "waiting for UDS…", timeoutStr);
    Serial.printf("[%8lu ms] AC Compressor Flag    : %s%s\n", now,
        g_evapRx ? String(g_compressorFlag).c_str() : "waiting for UDS…", timeoutStr);
    Serial.printf("[%8lu ms] Evap Freeze Protect   : %s (cutout<=%dC, reset>=%dC)\n", now,
        g_evapFreezeLatched ? "LATCHED - compressor blocked" : "clear", EVAP_FREEZE_CUTOUT, EVAP_FREEZE_RESET);
    Serial.printf("[%8lu ms] Heater Enable         : %s\n", now, g_heaterEnable ? "YES" : "NO");
    Serial.printf("[%8lu ms] Compressor Enable     : %s\n", now, g_compressorEnable ? "YES" : "NO");

    float pwmPct = (g_fanDuty > 0.0f) ? max(10.0f, min(90.0f, (1.0f - g_fanDuty) * 100.0f)) : 0.0f;
    Serial.printf("[%8lu ms] Fan PWM               : %.0f%% (duty=%.1f%%)\n", now, pwmPct, g_fanDuty * 100.0f);
    Serial.println();
}

// ─────────────────────────────────────────────────────────────────────
// TWAI config – static so they're not allocated on setup()'s stack
// ─────────────────────────────────────────────────────────────────────
static twai_timing_config_t s_tConfig = TWAI_TIMING_CONFIG_100KBITS();
static twai_filter_config_t s_fConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

// ─────────────────────────────────────────────────────────────────────
static void initLed()
{
    FastLED.addLeds<WS2812B, WS2812B_PIN, GRB>(leds, WS2812B_COUNT);
    FastLED.setBrightness(50);

    Serial.println("[LED] Testing WS2812B...");
    const CRGB colors[] = {CRGB::Red, CRGB::Green, CRGB::Blue, CRGB::Black};
    for (const auto& color : colors) {
        leds[0] = color;
        FastLED.show();
        delay(500);
    }
    Serial.println("[LED] Test complete");
}

// ─────────────────────────────────────────────────────────────────────
static void initPower()
{
    Serial.println("[INIT] Enabling 5V rail...");
    pinMode(PIN_5V_EN, OUTPUT);
    digitalWrite(PIN_5V_EN, HIGH);
    delay(50);
    Serial.println("[OK] 5V rail enabled");
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Software reset MCP2515
// ─────────────────────────────────────────────────────────────────────
static void resetMcp2515()
{
    pinMode(MCP2515_CS_PIN, OUTPUT);
    digitalWrite(MCP2515_CS_PIN, HIGH);
    delay(10);

    digitalWrite(MCP2515_CS_PIN, LOW);
    SPI.transfer(0xC0);  // RESET command
    digitalWrite(MCP2515_CS_PIN, HIGH);
    delay(10);  // Wait for reset to complete
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Test basic SPI communication with MCP2515
// ─────────────────────────────────────────────────────────────────────
static bool testMcp2515Communication()
{
    // Try to read CANSTAT register (address 0x0E) - should return 0x80 after reset
    pinMode(MCP2515_CS_PIN, OUTPUT);
    digitalWrite(MCP2515_CS_PIN, HIGH);
    delay(10);

    digitalWrite(MCP2515_CS_PIN, LOW);
    SPI.transfer(0x03);  // READ command
    SPI.transfer(0x0E);  // CANSTAT register
    uint8_t canstat = SPI.transfer(0xFF);
    digitalWrite(MCP2515_CS_PIN, HIGH);

    Serial.printf("[TEST] CANSTAT register read: 0x%02X (expect 0x80)\n", canstat);
    return (canstat == 0x80);
}

// ─────────────────────────────────────────────────────────────────────
static void initMcp2515()
{
    Serial.println("[INIT] Starting MCP2515...");
    Serial.printf("[INIT] SPI pins: SCK=%d MISO=%d MOSI=%d CS=%d INT=%d\n",
                  MCP2515_SCK_PIN, MCP2515_MISO_PIN, MCP2515_MOSI_PIN,
                  MCP2515_CS_PIN, MCP2515_INT_PIN);

    // Initialize SPI with correct pin order (SCK, MISO, MOSI) like Battery-Emulator
    SPI_MCP2515.begin(MCP2515_SCK_PIN, MCP2515_MISO_PIN, MCP2515_MOSI_PIN);

    // Create ACAN2515 object with dedicated SPI instance
    Serial.println("[INIT] Creating ACAN2515 object...");
    zombieCAN = new ACAN2515(MCP2515_CS_PIN, SPI_MCP2515, MCP2515_INT_PIN);

    Serial.printf("[INIT] Configuring MCP2515: %lu Hz crystal, 500 kbps\n", MCP2515_QUARTZ_HZ);

    ACAN2515Settings settings(MCP2515_QUARTZ_HZ, 500UL * 1000UL);
    settings.mRequestedMode = ACAN2515Settings::NormalMode;

    // CRITICAL: Pass ISR callback like Battery-Emulator does
    const uint32_t errorCode = zombieCAN->begin(settings, [] { zombieCAN->isr(); });

    if (errorCode != 0) {
        Serial.printf("[ERROR] MCP2515 init failed, error 0x%X\n", errorCode);
        if (errorCode & 0x01) Serial.println("  - No MCP2515 detected");
        if (errorCode & 0x02) Serial.println("  - Bit rate error");
        if (errorCode & 0x04) Serial.println("  - Inconsistent bit rate settings");
        if (errorCode & 0x08) Serial.println("  - INT pin not valid interrupt");
        if (errorCode & 0x10) Serial.println("  - ISR is null or mode timeout");
        Serial.println("[ERROR] Halting.");
        while (true) delay(1000);
    }

    Serial.printf("[OK] MCP2515 started at 500 kbps (CS=GPIO%d, INT=GPIO%d)\n",
                  MCP2515_CS_PIN, MCP2515_INT_PIN);
}

// ─────────────────────────────────────────────────────────────────────
static void initTwai()
{
    pinMode(CAN_SE_PIN, OUTPUT);
    digitalWrite(CAN_SE_PIN, LOW);
    delay(10);

    Serial.println("[INIT] Starting TWAI...");
    twai_general_config_t gConfig = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
    gConfig.rx_queue_len = 32;
    gConfig.tx_queue_len = 10;
    gConfig.alerts_enabled = TWAI_ALERT_BUS_ERROR | TWAI_ALERT_ERR_PASS |
                             TWAI_ALERT_BUS_OFF | TWAI_ALERT_TX_FAILED |
                             TWAI_ALERT_BUS_RECOVERED;

    if (twai_driver_install(&gConfig, &s_tConfig, &s_fConfig) != ESP_OK ||
        twai_start() != ESP_OK) {
        Serial.println("[ERROR] TWAI initialization failed – halting.");
        while (true) delay(1000);
    }

    Serial.printf("[OK] TWAI started at 100 kbps (TX=GPIO%d, RX=GPIO%d, SE=GPIO%d)\n",
                  CAN_TX_PIN, CAN_RX_PIN, CAN_SE_PIN);
    delay(100);
}

// ─────────────────────────────────────────────────────────────────────
static void initTasks()
{
    Serial.printf("[INIT] Free heap: %u bytes\n", esp_get_free_heap_size());

    BaseType_t r1 = xTaskCreatePinnedToCore(canRxTask,      "CAN_RX",    6144, nullptr, 5, nullptr, 0);
    BaseType_t r2 = xTaskCreatePinnedToCore(udsRequestTask, "UDS_POLL",  4096, nullptr, 4, nullptr, 0);
    BaseType_t r3 = xTaskCreatePinnedToCore(alertTask,      "TWAI_ALRT", 4096, nullptr, 3, nullptr, 0);

    Serial.printf("[INIT] CAN_RX task:    %s\n", r1 == pdPASS ? "OK" : "FAILED");
    Serial.printf("[INIT] UDS_POLL task:  %s\n", r2 == pdPASS ? "OK" : "FAILED");
    Serial.printf("[INIT] TWAI_ALRT task: %s\n", r3 == pdPASS ? "OK" : "FAILED");
}

// ─────────────────────────────────────────────────────────────────────
void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== T-CAN485 AC Monitor ===");

    initLed();
    initPower();
    initMcp2515();
    initTwai();
    initTasks();

    Serial.println("[OK] Setup complete. Listening...\n");
}

// ─────────────────────────────────────────────────────────────────────
// Helper: Update control logic based on CAN inputs
// ─────────────────────────────────────────────────────────────────────
static void updateControlLogic(uint32_t now)
{
    float pressure;
    portENTER_CRITICAL(&g_pressureMux);
    pressure = g_pressure;
    portEXIT_CRITICAL(&g_pressureMux);

    if (g_tempRx && g_fanRx) {
        g_heaterEnable = (g_tempDial > HEATER_TEMP_MIN) && (g_fanDial >= HEATER_FAN_MIN);
    }

    bool evapDataFresh = g_evapRx && ((now - g_lastEvapMs) <= CAN_TIMEOUT_MS);
    if (!evapDataFresh) {
        g_evapFreezeLatched = true;
    } else if ((int8_t)g_evapTempRawA <= EVAP_FREEZE_CUTOUT) {
        g_evapFreezeLatched = true;
    } else if ((int8_t)g_evapTempRawA >= EVAP_FREEZE_RESET) {
        g_evapFreezeLatched = false;
    }

    if (g_acRx && g_pressureRx && g_fanRx) {
        g_compressorEnable = g_acState &&
                            (pressure >= COMP_PRESSURE_MIN) &&
                            (pressure <= COMP_PRESSURE_MAX) &&
                            (g_fanDial >= HEATER_FAN_MIN) &&
                            !g_evapFreezeLatched;
    }

    g_fanDuty = g_compressorEnable ? fanDutyForPressure(pressure) : 0.0f;
}

// ─────────────────────────────────────────────────────────────────────
void loop()
{
    static uint32_t lastPrint   = 0;
    static uint32_t lastCanTx   = 0;
    static bool     wasTimedOut = false;
    uint32_t now = millis();

    if (now - lastCanTx >= ZOMBIE_TX_INTERVAL) {
        lastCanTx = now;
        sendZombieParameters(g_heaterEnable, g_compressorEnable, g_fanDuty);
    }

    if (now - lastPrint < PRINT_INTERVAL_MS) return;
    lastPrint = now;

    bool canTimedOut = (g_lastFrameMs == 0) || ((now - g_lastFrameMs) > CAN_TIMEOUT_MS);

    updateLedStatus(canTimedOut);

    if (canTimedOut) {
        g_heaterEnable     = false;
        g_compressorEnable = false;
        g_fanDuty          = 0.0f;
        if (!wasTimedOut) {
            Serial.println("[WARN] CAN bus timeout – all outputs disabled");
        }
        wasTimedOut = true;
    } else {
        wasTimedOut = false;
        updateControlLogic(now);
    }

    printStatus(now, canTimedOut);
}