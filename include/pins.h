#pragma once

// ──────────────────────────────────────────────
//  LilyGO T-CAN485 – hardware pin assignments
// ──────────────────────────────────────────────

// CAN (TWAI) – SN65HVD230 transceiver
#define CAN_TX_PIN  GPIO_NUM_27
#define CAN_RX_PIN  GPIO_NUM_26

// CAN standby / enable – pull LOW to enable the transceiver
#define CAN_SE_PIN  GPIO_NUM_23

// 5V boost converter enable – must be pulled HIGH before using CAN or RS-485.
// The SN65HVD230 transceiver runs off this rail; without it neither
// CAN TX nor RX will function at all.
#define PIN_5V_EN   GPIO_NUM_16

// WS2812B RGB LED – indicates CAN bus status
#define WS2812B_PIN     4
#define WS2812B_COUNT   1

// MCP2515 – ZombieVerter SDO bus (500 kbps, SPI)
#define MCP2515_CS_PIN    18
#define MCP2515_INT_PIN   33
#define MCP2515_SCK_PIN   25
#define MCP2515_MISO_PIN  12  // Try GPIO 19 (standard VSPI MISO)
#define MCP2515_MOSI_PIN  32
#define MCP2515_QUARTZ_HZ 8000000UL
