#pragma once

#define FW_VERSION "5.7"

#include "secrets.h"  // WIFI_SSID, WIFI_PASSWORD, MQTT_USER, MQTT_PASS (.gitignored)

// ---- MQTT ----
#define MQTT_BROKER   "192.168.1.108"
#define MQTT_PORT     1883
#define MQTT_CLIENT   "cetetherm-cmo"

// MQTT Topics
#define TOPIC_SETPOINT       "cetetherm/setpoint"        // subscribe: receive new setpoint
#define TOPIC_SETPOINT_STATE "cetetherm/setpoint/state"  // publish: current setpoint
#define TOPIC_STATUS         "cetetherm/status"           // publish: status JSON
#define TOPIC_AVAILABLE      "cetetherm/available"        // LWT: online/offline
#define TOPIC_SENSORS        "cetetherm/sensors"          // publish: input regs 0-36 JSON
#define TOPIC_SENSORS2       "cetetherm/sensors2"         // publish: input regs 1000-1047 JSON
#define TOPIC_RMU            "cetetherm/rmu"              // publish: RMU (addr 168) write-sniff JSON
#define TOPIC_LOG            "cetetherm/log"              // publish: serial log over MQTT
#define TOPIC_BUS            "cetetherm/bus"              // publish: <addr>/<w|r3|r4>/<start> → JSON array, on change

// ---- RS-485 UART ----
// TTL485-v2.0 board with MAX13487 (auto direction control)
// Wiring:
//   TTL485 VCC → ESP32 3.3V (confirmed working, no voltage divider needed)
//   TTL485 GND → ESP32 GND
//   TTL485 TX  → GPIO16 (direct, no voltage divider)
//   TTL485 RX  → GPIO17
//   TTL485 A   → Cetetherm pin 5
//   TTL485 B   → Cetetherm pin 6
#define RS485_RX_PIN  16   // GPIO16 = UART2 RX ← TTL485 TX
#define RS485_TX_PIN  17   // GPIO17 = UART2 TX → TTL485 RX
#define RS485_BAUD    57600

// ---- Modbus ----
#define CMO_ADDR      0xF6  // 246 — CMO address on internal bus

// ---- Boot timing (seconds) — matched from real CMO hot-plug capture ----
#define BOOT_PHASE0_TIME   3.0f   // Silent phase (no response)
#define BOOT_PHASE1B_TIME  7.0f   // Status 3 → 6 transition
#define BOOT_PHASE2_TIME  13.0f   // Status 38 (ready for config)
#define BOOT_PHASE3_TIME  23.0f   // Status 46 (configured)
#define REBOOT_DURATION   10.0f   // Exception Code 6 duration

// ---- Status publish interval ----
#define STATUS_INTERVAL_MS 10000  // Publish MQTT status every 10s
