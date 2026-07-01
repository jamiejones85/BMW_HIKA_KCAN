//  ╔══════════════════════════════════════════════════════════════════╗
//  ║  LilyGO T-CAN485 – AC Monitor                                   ║
//  ║  Uses ESP-IDF TWAI driver directly (no wrapper library)         ║
//  ║                                                                  ║
//  ║  Passive frames:                                                 ║
//  ║    0x2D2  byte[0] × 0.5     → refrigerant pressure              ║
//  ║    0x242  byte[0] bit 0     → AC button state                   ║
//  ║                                                                  ║
//  ║  UDS polled request every 300 ms:                                ║
//  ║    0x6F1 → 0x678  SID=0x30 DID=0x1601 (extended addressing)    ║
//  ║    Response CF2 byte 12 → temperature dial (0–200 raw)          ║
//  ║    Response CF2 byte 14 → fan dial (0–14 raw)                   ║
//  ║                                                                  ║
//  ║  CONFIRMED against diagnostic scanner:                          ║
//  ║    Response payload[8]  → evaporator temp, raw byte == deg C    ║
//  ║                           (no scaling/offset - verified)        ║
//  ║    Response payload[9]  → paired/secondary channel (raw,        ║
//  ║                           still unconfirmed, logged only)       ║
//  ║    Response payload[16] → AC compressor engaged flag (0/1)      ║
//  ║                                                                  ║
//  ║  Freeze protection: compressor is forced off when evap temp     ║
//  ║  drops to EVAP_FREEZE_CUTOUT_C, and stays off until it recovers ║
//  ║  to EVAP_FREEZE_RESET_C (hysteresis avoids clutch chatter right ║
//  ║  at the threshold). Also fails safe if evap data goes stale.    ║
//  ╚══════════════════════════════════════════════════════════════════╝

#include <Arduino.h>
#include "driver/twai.h"
#include "pins.h"
#include <FastLED.h>

// Serial communication for ZombieVerter on GPIO 25 (TX), 33 (RX)
#define ZOMBIE_SERIAL_TX  25
#define ZOMBIE_SERIAL_RX  33
#define ZOMBIE_SERIAL_BAUD 115200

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

// Offsets into the reassembled UDS payload (p[0]=SID, p[1..2]=DID, p[3..]=data).
// These correspond to "byte 5", "byte 6" and "byte 13" in the CSV log analysis.
static constexpr uint8_t IDX_TEMP_DIAL        = 12;  // existing, confirmed
static constexpr uint8_t IDX_FAN_DIAL         = 14;  // existing, confirmed
static constexpr uint8_t IDX_EVAP_TEMP_A      = 8;   // evaporator temp, raw == deg C (CONFIRMED)
static constexpr uint8_t IDX_EVAP_TEMP_B      = 9;   // paired/secondary channel, raw (UNCONFIRMED)
static constexpr uint8_t IDX_AC_COMPRESSOR_FL = 16;  // compressor engaged flag, 0/1 (UNCONFIRMED)

static const uint8_t UDS_REQUEST[8]   = { UDS_REQ_ADDR, 0x03, UDS_SID, UDS_DID_HIGH, UDS_DID_LOW, 0x00, 0x00, 0x00 };
static const uint8_t UDS_FLOW_CTRL[8] = { UDS_REQ_ADDR, 0x30, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00 };

static constexpr uint32_t UDS_POLL_MS       = 300;
static constexpr uint32_t PRINT_INTERVAL_MS = 1000;

// ── Control thresholds ────────────────────────────────────────────────
static constexpr uint8_t  HEATER_TEMP_MIN       = 155;   // temp dial raw value
static constexpr uint8_t  HEATER_FAN_MIN        = 1;     // fan dial must be >= 1

static constexpr float    COMP_PRESSURE_MIN     = 2.0f;  // bar – low pressure cutoff
static constexpr float    COMP_PRESSURE_MAX     = 22.0f; // bar – high pressure cutoff

// Evaporator freeze protection (payload[8], confirmed raw byte == deg C).
// Compressor latches off at/below CUTOUT and stays off until it recovers
// to/above RESET. The gap between the two is hysteresis, not slop - without
// it the compressor would chatter on/off every poll cycle right at 3 deg C.
static constexpr int8_t   EVAP_FREEZE_CUTOUT_C  = 3;      // compressor off at/below this
static constexpr int8_t   EVAP_FREEZE_RESET_C   = 5;      // compressor allowed back on at/above this

// CAN timeout: if no frame is received within this window, all outputs go false
static constexpr uint32_t CAN_TIMEOUT_MS        = 2000;

// ── Fan curve constants ───────────────────────────────────────────────
// Piecewise curve mirroring BMW DME behaviour (pressure in bar):
//   < FLOOR_BAR             → 0.0  (off)
//   FLOOR_BAR – RAMP_START  → FAN_DUTY_FLOOR  (fixed low speed)
//   RAMP_START – RAMP_END   → linear ramp FLOOR → MAX
//   > RAMP_END              → FAN_DUTY_MAX    (fixed high speed)
static constexpr float FAN_FLOOR_BAR   =  8.0f;
static constexpr float FAN_RAMP_START  = 13.0f;
static constexpr float FAN_RAMP_END    = 18.0f;
static constexpr float FAN_DUTY_FLOOR  =  0.35f;  // 35%
static constexpr float FAN_DUTY_MAX    =  0.85f;  // 85% – never reach 100%

// ── Shared state ──────────────────────────────────────────────────────
static portMUX_TYPE   g_pressureMux = portMUX_INITIALIZER_UNLOCKED;
static volatile float g_pressure    = 0.0f;
static volatile bool  g_pressureRx  = false;
static volatile bool  g_acState     = false;
static volatile bool  g_acRx        = false;
static volatile uint8_t g_fanDial   = 0;
static volatile bool    g_fanRx     = false;
static volatile uint8_t g_tempDial  = 0;
static volatile bool    g_tempRx    = false;

// Candidate evaporator temp bytes – raw, unscaled. Logging only for now.
static volatile uint8_t g_evapTempRawA   = 0;  // payload[8] - confirmed deg C
static volatile uint8_t g_evapTempRawB   = 0;  // payload[9] - unconfirmed
static volatile uint8_t g_compressorFlag = 0;  // payload[16], expected 0/1
static volatile bool    g_evapRx         = false;
static volatile uint32_t g_lastEvapMs    = 0;  // millis() at last evap reading

// Freeze-protection latch. true = compressor held off due to low evap temp
// (or stale/missing evap data). Cleared only once evap recovers above
// EVAP_FREEZE_RESET_C with a fresh reading.
static bool g_evapFreezeLatched = true;  // start latched until we have a real reading

// ── Derived state ─────────────────────────────────────────────────────
// Computed in loop() from the latest sensor values.
// Both go false immediately if CAN has been silent for CAN_TIMEOUT_MS.
static bool g_heaterEnable     = false;
static bool g_compressorEnable = false;

// Timestamp of the most recently received CAN frame (any ID).
// Written by RX task, read by loop() – uint32_t aligned write is atomic on Xtensa.
static volatile uint32_t g_lastFrameMs = 0;

// Current fan duty (0.0–1.0), passed to ZombieSDO each loop tick
static float g_fanDuty = 0.0f;

// ── Piecewise fan curve ───────────────────────────────────────────────
// Returns a duty cycle 0.0–1.0 for a given refrigerant pressure in bar.
// Returns 0.0 if compressor is disabled (caller's responsibility to check).
static float fanDutyForPressure(float bar)
{
    if (bar < FAN_FLOOR_BAR)   return 0.0f;
    if (bar < FAN_RAMP_START)  return FAN_DUTY_FLOOR;
    if (bar >= FAN_RAMP_END)   return FAN_DUTY_MAX;

    // Linear interpolation across the ramp band
    float t = (bar - FAN_RAMP_START) / (FAN_RAMP_END - FAN_RAMP_START);
    return FAN_DUTY_FLOOR + t * (FAN_DUTY_MAX - FAN_DUTY_FLOOR);
}

// ── ISO-TP reassembly (RX task only) ─────────────────────────────────
struct IsoTpRx {
    bool    active    = false;
    uint8_t expectSN  = 1;
    uint8_t buf[64]   = {};
    uint8_t received  = 0;
    uint8_t total     = 0;
};
static IsoTpRx g_isotp;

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
    // Bumped from 15 → 17: IDX_AC_COMPRESSOR_FL (16) is the last byte we read.
    if (len < 17) return;
    if (p[0] != (UDS_SID | 0x40)) return;

    g_tempDial = p[IDX_TEMP_DIAL];
    g_tempRx   = true;
    g_fanDial  = p[IDX_FAN_DIAL];
    g_fanRx    = true;

    // payload[8] (evap temp, confirmed deg C) feeds freeze protection below.
    // payload[9] is still just logged for comparison.
    g_evapTempRawA   = p[IDX_EVAP_TEMP_A];
    g_evapTempRawB   = p[IDX_EVAP_TEMP_B];
    g_compressorFlag = p[IDX_AC_COMPRESSOR_FL];
    g_evapRx         = true;
    g_lastEvapMs      = millis();
}

// ─────────────────────────────────────────────────────────────────────
static void handleFrame(const twai_message_t& f)
{
    switch (f.identifier)
    {
        case ID_PRESSURE:
            if (f.data_length_code >= 1) {
                float v = f.data[0] * PRESSURE_SCALE;
                portENTER_CRITICAL(&g_pressureMux);
                g_pressure = v;
                portEXIT_CRITICAL(&g_pressureMux);
                g_pressureRx = true;
            }
            break;

        case ID_AC_STATE:
            if (f.data_length_code >= 1) {
                g_acState = (f.data[0] & AC_BIT_MASK) != 0;
                g_acRx    = true;
            }
            break;

        case ID_UDS_RESP:
        {
            if (f.data_length_code < 2) break;
            if (f.data[0] != UDS_RESP_ADDR) break;

            uint8_t pci = f.data[1];

            if ((pci & 0xF0) == 0x10) {
                // First Frame
                uint16_t totalLen     = ((uint16_t)(pci & 0x0F) << 8) | f.data[2];
                g_isotp.active    = true;
                g_isotp.total     = (uint8_t)min((uint16_t)sizeof(g_isotp.buf), totalLen);
                g_isotp.received  = 0;
                g_isotp.expectSN  = 1;
                uint8_t toCopy = min((uint8_t)5, g_isotp.total);
                memcpy(g_isotp.buf, &f.data[3], toCopy);
                g_isotp.received = toCopy;
                // Send Flow Control
                sendFrame(ID_UDS_REQ, UDS_FLOW_CTRL, 8);
            }
            else if ((pci & 0xF0) == 0x20) {
                // Consecutive Frame
                if (!g_isotp.active) break;
                uint8_t sn = pci & 0x0F;
                if (sn != (g_isotp.expectSN & 0x0F)) { g_isotp.active = false; break; }
                g_isotp.expectSN++;
                uint8_t remaining = g_isotp.total - g_isotp.received;
                uint8_t toCopy    = min((uint8_t)6, remaining);
                if (g_isotp.received + toCopy <= sizeof(g_isotp.buf)) {
                    memcpy(&g_isotp.buf[g_isotp.received], &f.data[2], toCopy);
                    g_isotp.received += toCopy;
                }
                if (g_isotp.received >= g_isotp.total) {
                    g_isotp.active = false;
                    processUdsPayload(g_isotp.buf, g_isotp.total);
                }
            }
            break;
        }

        default: break;
    }
}

// ─────────────────────────────────────────────────────────────────────
//  RX Task – core 0
// ─────────────────────────────────────────────────────────────────────
static void canRxTask(void*)
{
    uint32_t dumpCount = 0;
    static char buf[80];  // static so it doesn't live on the task stack

    for (;;) {
        twai_message_t msg;
        // Use a short timeout instead of portMAX_DELAY so the task can
        // recover gracefully if the TWAI peripheral enters an error state
        esp_err_t err = twai_receive(&msg, pdMS_TO_TICKS(100));
        if (err == ESP_ERR_TIMEOUT) continue;
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        g_lastFrameMs = millis();

        //Optionally dump first few frames for debugging
        if (dumpCount < 10) {
            int n = snprintf(buf, sizeof(buf), "RX 0x%03lX [%d]",
                             (unsigned long)msg.identifier, msg.data_length_code);
            for (int i = 0; i < msg.data_length_code && i < 8; i++)
                n += snprintf(buf + n, sizeof(buf) - n, " %02X", msg.data[i]);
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
        if (alerts & TWAI_ALERT_BUS_OFF)
            Serial.println("[TWAI] BUS OFF – recovering…");
        if (alerts & TWAI_ALERT_BUS_ERROR)
            Serial.println("[TWAI] Bus error detected");
        if (alerts & TWAI_ALERT_ERR_PASS)
            Serial.println("[TWAI] Error passive state");
        if (alerts & TWAI_ALERT_TX_FAILED)
            Serial.println("[TWAI] TX failed (arbitration loss or no ACK)");
        if (alerts & TWAI_ALERT_BUS_RECOVERED)
            Serial.println("[TWAI] Bus recovered");

        // Periodic status disabled - uncomment for debugging
        // static uint32_t statusTick = 0;
        // if (++statusTick % 5 == 0) {
        //     twai_status_info_t status;
        //     twai_get_status_info(&status);
        //     Serial.printf("[TWAI] state=%d tx_err=%lu rx_err=%lu rx_missed=%lu\n",
        //                   (int)status.state,
        //                   (unsigned long)status.tx_error_counter,
        //                   (unsigned long)status.rx_error_counter,
        //                   (unsigned long)status.rx_missed_count);
        // }
    }
}

// ─────────────────────────────────────────────────────────────────────
// TWAI config – static so they're not allocated on setup()'s stack
// ─────────────────────────────────────────────────────────────────────
static twai_timing_config_t s_tConfig = TWAI_TIMING_CONFIG_100KBITS();
static twai_filter_config_t s_fConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

// ─────────────────────────────────────────────────────────────────────
void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== T-CAN485 AC Monitor ===");

    // Initialize WS2812B LED
    FastLED.addLeds<WS2812B, WS2812B_PIN, GRB>(leds, WS2812B_COUNT);
    FastLED.setBrightness(50);  // 0-255, adjust brightness

    // LED test at startup
    Serial.println("[LED] Testing WS2812B...");
    leds[0] = CRGB::Red;
    FastLED.show();
    delay(500);
    leds[0] = CRGB::Green;
    FastLED.show();
    delay(500);
    leds[0] = CRGB::Blue;
    FastLED.show();
    delay(500);
    leds[0] = CRGB::Black;  // Off
    FastLED.show();
    Serial.println("[LED] Test complete");

    // 1. Enable 5V boost converter FIRST → powers CAN transceivers
    Serial.println("[INIT] Enabling 5V rail...");
    pinMode(PIN_5V_EN, OUTPUT);
    digitalWrite(PIN_5V_EN, HIGH);
    delay(50);  // Increased delay for power rail stabilization
    Serial.println("[OK] 5V rail enabled");

    // 2. Initialize Serial1 for ZombieVerter communication (GPIO 25=TX, 33=RX)
    Serial.println("[INIT] Starting ZombieVerter Serial...");
    Serial1.begin(ZOMBIE_SERIAL_BAUD, SERIAL_8N1, ZOMBIE_SERIAL_RX, ZOMBIE_SERIAL_TX);
    Serial.printf("[OK] ZombieVerter Serial ready at %d baud (TX=GPIO%d, RX=GPIO%d)\n",
                  ZOMBIE_SERIAL_BAUD, ZOMBIE_SERIAL_TX, ZOMBIE_SERIAL_RX);

    // 3. Take SN65HVD230 transceiver out of standby (for BMW K-CAN)
    pinMode(CAN_SE_PIN, OUTPUT);
    digitalWrite(CAN_SE_PIN, LOW);
    delay(10);

    // 4. TWAI driver initialization
    Serial.println("[INIT] Starting TWAI...");
    twai_general_config_t gConfig = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
    gConfig.rx_queue_len   = 32;
    gConfig.tx_queue_len   = 10;
    gConfig.alerts_enabled =
        TWAI_ALERT_BUS_ERROR   |
        TWAI_ALERT_ERR_PASS    |
        TWAI_ALERT_BUS_OFF     |
        TWAI_ALERT_TX_FAILED   |
        TWAI_ALERT_BUS_RECOVERED;
    if (twai_driver_install(&gConfig, &s_tConfig, &s_fConfig) != ESP_OK) {
        Serial.println("[ERROR] TWAI install failed – halting.");
        while (true) delay(1000);
    }
    if (twai_start() != ESP_OK) {
        Serial.println("[ERROR] TWAI start failed – halting.");
        while (true) delay(1000);
    }
    Serial.printf("[OK] TWAI started at 100 kbps. TX=GPIO%d RX=GPIO%d SE=GPIO%d 5V_EN=GPIO%d\n",
                  CAN_TX_PIN, CAN_RX_PIN, CAN_SE_PIN, PIN_5V_EN);
    delay(100);

    // 5. FreeRTOS tasks
    Serial.printf("[INIT] Free heap: %u bytes\n", esp_get_free_heap_size());

    BaseType_t r1 = xTaskCreatePinnedToCore(canRxTask,      "CAN_RX",    6144, nullptr, 5, nullptr, 0);
    Serial.printf("[INIT] CAN_RX task:    %s\n", r1 == pdPASS ? "OK" : "FAILED");
    BaseType_t r2 = xTaskCreatePinnedToCore(udsRequestTask, "UDS_POLL",  4096, nullptr, 4, nullptr, 0);
    Serial.printf("[INIT] UDS_POLL task:  %s\n", r2 == pdPASS ? "OK" : "FAILED");
    BaseType_t r3 = xTaskCreatePinnedToCore(alertTask,      "TWAI_ALRT", 4096, nullptr, 3, nullptr, 0);
    Serial.printf("[INIT] TWAI_ALRT task: %s\n", r3 == pdPASS ? "OK" : "FAILED");

    Serial.println("[OK] Setup complete. Listening...\n");
}

// ─────────────────────────────────────────────────────────────────────
void loop()
{
    static uint32_t lastPrint   = 0;
    static uint32_t lastSerialTx = 0;
    static bool     wasTimedOut = false;
    uint32_t now = millis();

    // Broadcast parameter values over Serial1 every 2000 ms (slower to avoid overwhelming receiver)
    if (now - lastSerialTx >= 2000) {
        lastSerialTx = now;

        // Boolean values: 0 or 1
        int32_t heatReq = g_heaterEnable ? 1 : 0;
        int32_t airConCtrl = g_compressorEnable ? 1 : 0;
        int32_t fanPwm = 0;

        if (g_fanDuty > 0.0f) {
            float pwmPct = (1.0f - g_fanDuty) * 100.0f;
            pwmPct = max(10.0f, min(90.0f, pwmPct));
            fanPwm = (int32_t)(pwmPct + 0.5f);
        }

        // Send id:value; format with delays between messages
        Serial1.printf("155:%ld;\n", heatReq);      // HeatReq (0 or 1)
        delay(20);
        Serial1.printf("144:%ld;\n", airConCtrl);    // AirConCtrl (0 or 1)
        delay(20);
        Serial1.printf("154:%ld;\n", fanPwm);        // FanPwm (0-100%)
    }

    if (now - lastPrint < PRINT_INTERVAL_MS) return;
    lastPrint = now;

    // ── CAN watchdog ──────────────────────────────────────────────────
    bool canTimedOut = (g_lastFrameMs == 0) ||
                       ((now - g_lastFrameMs) > CAN_TIMEOUT_MS);

    // Update WS2812B LED: Red = no CAN data, Green = CAN OK
    if (canTimedOut) {
        leds[0] = CRGB::Red;
    } else {
        leds[0] = CRGB::Green;
    }
    FastLED.show();

    if (canTimedOut) {
        // CAN watchdog triggered – force all outputs OFF for safety
        g_heaterEnable     = false;
        g_compressorEnable = false;
        g_fanDuty          = 0.0f;
        if (!wasTimedOut)
            Serial.println("[WARN] CAN bus timeout – all outputs disabled");
        wasTimedOut = true;
    } else {
        wasTimedOut = false;

        // Safe-read pressure float
        float pressure;
        portENTER_CRITICAL(&g_pressureMux);
        pressure = g_pressure;
        portEXIT_CRITICAL(&g_pressureMux);

        // ── heaterEnable ──────────────────────────────────────────────
        if (g_tempRx && g_fanRx)
            g_heaterEnable = (g_tempDial > HEATER_TEMP_MIN) &&
                             (g_fanDial  >= HEATER_FAN_MIN);

        // ── Evaporator freeze protection ────────────────────────────
        // Latches off at/below EVAP_FREEZE_CUTOUT_C, stays off until
        // recovery to/above EVAP_FREEZE_RESET_C. Fails safe (stays/goes
        // latched) if we haven't heard a fresh evap reading recently.
        bool evapDataFresh = g_evapRx && ((now - g_lastEvapMs) <= CAN_TIMEOUT_MS);
        if (!evapDataFresh) {
            g_evapFreezeLatched = true;
        } else if ((int8_t)g_evapTempRawA <= EVAP_FREEZE_CUTOUT_C) {
            g_evapFreezeLatched = true;
        } else if ((int8_t)g_evapTempRawA >= EVAP_FREEZE_RESET_C) {
            g_evapFreezeLatched = false;
        }
        // else: between cutout and reset → hold whatever state it was already in

        // ── compressorEnable ──────────────────────────────────────────
        // AC button must be ON, pressure must be within safe operating range,
        // fan must be running (at least position 1) to move air over condenser,
        // and the evaporator must not be at risk of icing.
        if (g_acRx && g_pressureRx && g_fanRx)
            g_compressorEnable = g_acState &&
                                 (pressure >= COMP_PRESSURE_MIN) &&
                                 (pressure <= COMP_PRESSURE_MAX) &&
                                 (g_fanDial >= HEATER_FAN_MIN) &&
                                 !g_evapFreezeLatched;

        // ── Fan duty ──────────────────────────────────────────────────
        // 0.0 when compressor is off; piecewise curve when on.
        g_fanDuty = g_compressorEnable ? fanDutyForPressure(pressure) : 0.0f;
    }

    // ── Status output to USB Serial ───────────────────────────────────
    float pressure;
    portENTER_CRITICAL(&g_pressureMux);
    pressure = g_pressure;
    portEXIT_CRITICAL(&g_pressureMux);

    const char* timeoutStr = canTimedOut ? " [TIMEOUT]" : "";

    Serial.printf("[%8lu ms] CAN Last Frame        : %lu ms ago%s\n", now,
                  g_lastFrameMs ? (now - g_lastFrameMs) : now, timeoutStr);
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
        g_evapFreezeLatched ? "LATCHED - compressor blocked" : "clear", EVAP_FREEZE_CUTOUT_C, EVAP_FREEZE_RESET_C);
    Serial.printf("[%8lu ms] Heater Enable         : %s\n", now,
        g_heaterEnable ? "YES" : "NO");
    Serial.printf("[%8lu ms] Compressor Enable     : %s\n", now,
        g_compressorEnable ? "YES" : "NO");
    float pwmPct = (g_fanDuty > 0.0f) ? max(10.0f, min(90.0f, (1.0f - g_fanDuty) * 100.0f)) : 0.0f;
    Serial.printf("[%8lu ms] Fan PWM               : %.0f%% (duty=%.1f%%)\n", now,
        pwmPct, g_fanDuty * 100.0f);
    Serial.println();
}