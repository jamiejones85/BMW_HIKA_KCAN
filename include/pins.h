#pragma once

// ──────────────────────────────────────────────
//  LilyGO T-CAN485 – hardware pin assignments
// ──────────────────────────────────────────────

// BMW K-CAN (TWAI) – SN65HVD230 transceiver
#define CAN_TX_PIN  GPIO_NUM_27
#define CAN_RX_PIN  GPIO_NUM_26
#define CAN_SE_PIN  GPIO_NUM_23

// 5V boost converter enable
#define PIN_5V_EN   GPIO_NUM_16

// WS2812B RGB LED
#define WS2812B_PIN     4
#define WS2812B_COUNT   1

// MCP2515 – ZombieVerter CAN (500 kbps, SPI)
#define MCP2515_CS_PIN    18
#define MCP2515_INT_PIN   35
#define MCP2515_SCK_PIN   12
#define MCP2515_MISO_PIN  34  // SO (input-only pin, OK for MISO)
#define MCP2515_MOSI_PIN  5   // SI
#define MCP2515_QUARTZ_HZ 16000000UL
