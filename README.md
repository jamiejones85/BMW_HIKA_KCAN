# T-CAN485 AC Monitor & Control

ESP32-based AC monitoring and control system for the LilyGO T-CAN485 board. Monitors vehicle CAN bus data (refrigerant pressure, AC button, temperature/fan dials) and controls a ZombieVerter VCU via MCP2515 CAN interface.

## Features

- **Dual CAN Bus Architecture**
  - BMW K-CAN (100 kbps) via ESP32 TWAI peripheral - monitors AC system
  - ZombieVerter CAN (500 kbps) via MCP2515 - sends control commands

- **Safety Features**
  - CAN watchdog (2s timeout) - disables all outputs if bus is lost
  - Pressure limits (2-22 bar) - prevents compressor operation outside safe range
  - Evaporator freeze protection (3-5°C hysteresis) - prevents icing

- **WS2812B Status LED**
  - Red: CAN bus timeout
  - Green: CAN bus OK

## Hardware Requirements

- LilyGO T-CAN485 board
- MCP2515 CAN module (16MHz crystal, 500 kbps)
- BMW K-CAN connection (100 kbps)
- ZombieVerter CAN connection (500 kbps)

## Build & Flash

```bash
pio run                  # Compile
pio run --target upload  # Flash to device
pio device monitor       # Serial monitor at 115200 baud
```

## ZombieVerter CAN Mapping Setup

The ESP32 broadcasts control data on **CAN ID 0x500** (1280 decimal) at **100ms intervals**.

### Message Format (5 bytes)

| Byte | Bits | Parameter | Range | Description |
|------|------|-----------|-------|-------------|
| 0 | 0-7 | Heater Enable | 0-1 | 0=OFF, 1=ON |
| 1 | 8-15 | Compressor Enable | 0-1 | 0=OFF, 1=ON |
| 2 | 16-23 | Fan PWM | 0-100 | PWM % (inverted: lower=faster) |
| 3 | 24-31 | Pressure | 0-255 | Refrigerant pressure × 10 (÷10 for bar) |
| 4 | 32-39 | Evap Temp | -128 to +127 | Evaporator temp (°C, signed) |

### Web Interface Configuration

Navigate to **CAN Mapping** in the ZombieVerter web interface and add these RX mappings:

#### 1. Heater Enable
```
CAN ID:         500 (hex) or 1280 (decimal)
Start Bit:      0
Length:         8 bits
Target Param:   HeatReq (or your heater control parameter)
Gain:           1
Offset:         0
```

#### 2. Compressor Enable
```
CAN ID:         500
Start Bit:      8
Length:         8 bits
Target Param:   AirConCtrl (or your AC compressor parameter)
Gain:           1
Offset:         0
```

#### 3. Fan PWM
```
CAN ID:         500
Start Bit:      16
Length:         8 bits
Target Param:   FanPwm (or your fan PWM parameter)
Gain:           1
Offset:         0
```

#### 4. Refrigerant Pressure (optional - for monitoring)
```
CAN ID:         500
Start Bit:      24
Length:         8 bits
Target Param:   RefrigPressure (custom parameter)
Gain:           0.1  (converts to bar)
Offset:         0
```

#### 5. Evaporator Temperature (optional - for monitoring)
```
CAN ID:         500
Start Bit:      32
Length:         8 bits
Signed:         Yes
Target Param:   EvapTemp (custom parameter)
Gain:           1
Offset:         0
```

### Important Notes

- **Parameter Names:** Use the exact parameter names from your ZombieVerter configuration
- **CAN Bus Speed:** Ensure ZombieVerter MCP2515 bus is configured for **500 kbps**
- **Message Rate:** 100ms (10 Hz) broadcast from ESP32
- **Verification:** Monitor the web interface to confirm values update in real-time

## Control Logic

### Heater Enable
- Temperature dial > 155 (raw value)
- Fan dial ≥ 1

### Compressor Enable
- AC button pressed
- Refrigerant pressure 2.0-22.0 bar
- Fan dial ≥ 1
- Evaporator temp > 3°C (or recovered to > 5°C if previously frozen)

### Fan Duty Curve
- < 8 bar: 0% (off)
- 8-13 bar: 35% (constant low speed)
- 13-18 bar: Linear ramp 35% → 85%
- > 18 bar: 85% (max, never reaches 100%)

**Note:** Fan PWM value is inverted - lower percentage = faster fan speed

## Pin Assignments

### BMW K-CAN (TWAI)
```
GPIO 27: CAN TX
GPIO 26: CAN RX
GPIO 23: CAN Standby/Enable
GPIO 16: 5V Boost Enable (powers CAN transceiver)
```

### ZombieVerter CAN (MCP2515 - SPI)
```
GPIO 18: CS
GPIO 35: INT (input-only)
GPIO 12: SCK
GPIO 34: MISO/SO (input-only)
GPIO 5:  MOSI/SI
```

### Status LED
```
GPIO 4: WS2812B RGB LED
```

## Debugging

Serial output at 115200 baud shows:
- CAN bus status and frame age
- Refrigerant pressure (bar)
- AC button state
- Fan and temperature dial positions
- Evaporator temperature (raw A/B channels)
- Compressor engaged flag
- Freeze protection status
- Computed outputs (heater, compressor, fan PWM)
