# Cetetherm CMO Replacement — ESP32 Firmware

Replaces the CMO40 cloud module on a Cetetherm Mini Retro P district heating substation with an ESP32. Control room temperature setpoint via MQTT and read all sensor data locally — no cloud dependency.

## What it does

- Impersonates the CMO (Modbus slave 246) on the internal RS-485 bus
- Controls room temperature setpoint via MQTT (for Home Assistant, Node-RED, etc.)
- Passively sniffs all sensor data from the controller (temperatures, pressures, valve positions, flow)
- Publishes sensor data as JSON via MQTT every 10 seconds
- Supports OTA firmware updates after initial USB flash

## Prerequisites

1. **RMU operating mode**: The RMU (wall display) must be set to **inomhusgivare** (indoor sensor) or **utomhusgivare + inomhusgivare** (outdoor + indoor). In **utomhusgivare** (outdoor only) mode, the CMO setpoint is ignored — the RMU shows _förskjutningstemperatur_ (heating curve offset) instead of room temperature setpoint.

2. **Disconnect the original CMO40** from the internal bus (pins 5-6). Only one device can respond as slave 246.

3. **MQTT broker** on the local network (e.g. Mosquitto).

## Hardware

### Components

- ESP32-WROOM-32 dev board (CP2102 USB-UART chip)
- TTL485-v2.0 RS-485 transceiver board (MAX13487, automatic direction control)

### Wiring

| TTL485 Pin | ESP32 Pin | Notes |
|------------|-----------|-------|
| VCC | 3.3V | Works at 3.3V (confirmed, no voltage divider needed) |
| GND | GND | |
| TX | GPIO16 | UART2 RX |
| RX | GPIO17 | UART2 TX |
| A | Cetetherm pin 5 | RS-485 bus A |
| B | Cetetherm pin 6 | RS-485 bus B |

GPIO16/17 (UART2) are not used during USB flashing (which uses GPIO1/3 — UART0), so the RS-485 module can stay connected.

![ESP32 pinout](pinout.png)

## Configuration

1. Create `include/secrets.h` (this file is gitignored):

```cpp
#pragma once
#define WIFI_SSID     "your_wifi_ssid"
#define WIFI_PASSWORD "your_wifi_password"
#define MQTT_USER     ""  // leave empty if no auth
#define MQTT_PASS     ""
```

2. Edit `include/config.h` — set `MQTT_BROKER` to your broker's IP address.

## Building & Flashing

Requires [PlatformIO](https://platformio.org/).

```bash
# Flash via USB
pio run -t upload
pio device monitor    # 115200 baud

# Flash via OTA (after first USB flash)
pio run -e esp32-ota -t upload
```

## MQTT Interface

### Controllable

| Topic | Description | Example |
|-------|-------------|---------|
| `cetetherm/setpoint` | Set room temperature setpoint (°C) | `"23.5"` |

- Valid range: 5.0–35.0°C
- Delivery takes ~4 seconds (2 bus cycles) via notification mechanism
- The bus master remembers the last setpoint and restores it after reboot

### Readable

| Topic | Interval | Description |
|-------|----------|-------------|
| `cetetherm/setpoint/state` | On change | Current setpoint value (retained) |
| `cetetherm/sensors` | 10s | Controller sensor data as JSON (scaled values, named keys) |
| `cetetherm/sensors2` | 10s | Controller sensor data as JSON (regs 1000-1047, numeric keys) |
| `cetetherm/rmu` | 10s | RMU (wall display, addr 168) input registers as JSON |
| `cetetherm/status` | 10s | Firmware status: version, uptime, poll counts, notification state |
| `cetetherm/bus/<addr>/<w\|r3\|r4>/<start>` | On change, ≥1/min | Raw register blocks seen on the bus (master writes, slave FC03/FC04 answers) as JSON arrays |
| `cetetherm/available` | LWT | `"online"` / `"offline"` |

## Sensor Data

The `cetetherm/sensors` topic publishes a JSON object with named keys for identified registers and numeric keys for unknown ones. Values are pre-scaled to physical units (°C, bar, %).

Controller software 1.6.9 (asb v21) reads regs 0-38 instead of 0-36; regs 0-36 keep the layout below, and 37-38 are not yet identified (see `cetetherm/bus/226/r4/0`).

### Register Map

| JSON Key | Reg | Description | Unit |
|----------|-----|-------------|------|
| `BT2_supply` | 0 | Supply temperature (framledning) | °C |
| `BT3_return` | 1 | Return temperature (returledning) | °C |
| `BT4_coldwater` | 2 | Cold water temperature (kallvatten) | °C |
| `BT38_hotwater_out` | 3 | Hot water outlet (varmvatten ut) | °C |
| `BT68_primary_in` | 4 | Primary inlet temperature | °C |
| `BT69_1_pri_ret_heat` | 5 | Primary return, heating side | °C |
| `BT69_2_pri_ret_hw` | 6 | Primary return, hot water side | °C |
| `outdoor_avg` | 7 | Outdoor temperature average | °C |
| `outdoor_avg2` | 8 | Outdoor temperature average 2 | °C |
| `ext_sensor` | 9 | External sensor | raw (-32768 = disconnected) |
| `BT1_outdoor` | 10 | Outdoor temperature (utetemp) | °C |
| `BP17_pri_press_in` | 14 | Primary pressure in | bar |
| `BP18_pri_press_out` | 15 | Primary pressure out | bar |
| `BP19_heat_press` | 16 | Heating circuit pressure | bar |
| `BF4_hw_flow` | 17 | Hot water flow rate | raw |
| `hw_power` | 18 | HW heating power | raw |
| `hw_mode` | 19 | Hot water mode | 7 = idle, 1 = active |
| `QN11_2_ctrl_hw` | 20 | HW valve control signal | % |
| `QN11_1_ctrl_heat` | 21 | Heat valve control signal | % |
| `hw_energy` | 22 | HW energy | raw |
| `hw_reg23` | 23 | Unknown (HW related) | raw |
| `hw_reg24` | 24 | Unknown (HW related) | raw |
| `supply_target` | 25 | Calculated supply target temp | °C |
| `hw_reg26` | 26 | Unknown (HW related) | raw |
| `QN11_2_pos_hw` | 30 | HW valve position | % |
| `QN11_1_pos_heat` | 31 | Heat valve position | % |
| `QN11_2_runtime` | 35 | HW valve exercise time (motionering) | minutes |
| 11–13, 27–29, 32–34, 36 | — | Unknown registers | raw (numeric JSON keys) |

### Example JSON

```json
{
  "BT2_supply": 48.9,
  "BT3_return": 37.8,
  "BT4_coldwater": 13.3,
  "BT38_hotwater_out": 51.2,
  "BT68_primary_in": 68.9,
  "BT69_1_pri_ret_heat": 35.1,
  "BT69_2_pri_ret_hw": 35.1,
  "outdoor_avg": -1.3,
  "outdoor_avg2": -1.4,
  "ext_sensor": -32768,
  "BT1_outdoor": -1.7,
  "11": 0,
  "BP17_pri_press_in": 10.355,
  "BP18_pri_press_out": 5.901,
  "BP19_heat_press": 1.31,
  "BF4_hw_flow": 0,
  "hw_mode": 7,
  "QN11_2_pos_hw": 0.0,
  "QN11_1_pos_heat": 8.1,
  "QN11_2_runtime": 10000
}
```

### RMU Data

The `cetetherm/rmu` topic publishes register values written by the bus master to the RMU wall display (addr 168). The master pushes display data to the RMU via FC06/FC16 writes. Keys are numeric register addresses. The register map is not yet decoded — observe the data to identify useful values.

## How It Works

The ESP32 sits on the RS-485 bus and sees **all traffic** (not just frames addressed to it). It uses gap-based frame detection — 2ms of silence marks a frame boundary.

- **Impersonation**: When a frame is addressed to slave 246, the ESP32 responds as the CMO. It simulates the full 51-second boot sequence (status 3→6→38→46→reboot→46) so the bus master accepts it as a real CMO.
- **Setpoint delivery**: Uses the notification/mailbox mechanism — sets reg 40000=1, master reads the notification payload pointing to reg 134, reads the setpoint, writes acknowledgement. This is how the real CMO works.
- **Sensor sniffing**: Passively captures read-responses from the controller (addr 226) by tracking request/response pairs. No bus interference.
- **Why not direct writes?** The bus master overwrites all controller holding registers via FC16 every ~2 seconds. Any direct write gets reverted immediately.

## Example Usage

```bash
# Set temperature to 23.5°C
mosquitto_pub -h 192.168.1.108 -t cetetherm/setpoint -m "23.5"

# Monitor all topics
mosquitto_sub -h 192.168.1.108 -t "cetetherm/#" -v

# Watch sensor data
mosquitto_sub -h 192.168.1.108 -t cetetherm/sensors | python -m json.tool
```

## Protocol Details

### Internal Bus Architecture

The Cetetherm Mini Retro P has an internal RS-485 bus (pins 5-6) running Modbus RTU at 57600 baud, 8-E-1. A bus master on the main controller board polls three slave devices every ~2 seconds:

| Address | Device | Role |
|---------|--------|------|
| 226 (0xE2) | Controller | Sensors, heating valve, supply temp calculation |
| 168 (0xA8) | RMU (wall display) | Shows temperatures, allows manual setpoint |
| 246 (0xF6) | CMO40 (cloud module) | Receives setpoint from cloud, notifies bus master |

The bus master **controls everything**. It reads sensor data from the controller, writes display data to the RMU, and reads the setpoint from the CMO. You cannot write directly to the controller — the bus master overwrites all holding registers every 2 seconds. The only way to change the setpoint is to **impersonate the CMO** as a Modbus slave.

**Note:** The CMO has two Modbus addresses: **246** on the internal bus (pins 5-6) and **247** on the external Modbus interface (pins 1-2). This project only uses the internal bus.

### Setpoint Flow

```
MQTT message → ESP32 stores new setpoint
    ↓
ESP32 sets reg 40000 = 1 (notification pending)
    ↓
Bus master reads reg 40001 → ESP32 responds [3, 1, 134]
    ↓
Bus master reads reg 134 → ESP32 responds with setpoint × 10
    ↓
Bus master writes reg 45000 = 3 (acknowledgement)
    ↓
ESP32 sets reg 40000 = 3 (idle)
    ↓
Bus master recalculates supply temperature
    ↓
Controller adjusts heating valve
```

When idle, reg 40000 must return **3** (not 0 or 1). When a notification is pending, return **1**.

### CMO Boot Sequence

The bus master expects the CMO to go through a specific boot sequence (~51 seconds) before it accepts setpoints:

| Phase | Time | Status (reg 39998) | What happens |
|-------|------|--------------------|--------------|
| 0 | 0–3s | No response | Simulated boot delay |
| 1 | 3–13s | 3 → 6 | Identity queries (article, serial, firmware, config checksum) |
| 2 | 13–23s | 38 | Capability queries |
| 3 | 23–39s | 46 | Master writes config blocks via FC16, then triggers reboot (reg 45102=1) |
| 4 | 41–50s | Exception Code 6 | Simulated reboot — all requests return Modbus exception |
| 5 | 51s+ | 46 | Operational — data stream + notification polling |

**Critical**: The initial status must be **3** (for hot-plug). Reg 65402 **must return values** (config checksum `[14131,14645,13619,12853,13105,12592,12599]`). Without these, the master never progresses to FC16 config writes.

### CMO Register Reference (addr 246)

**Heartbeat (polled every ~2s):**

| Function | Register | Response | Description |
|----------|----------|----------|-------------|
| FC04 | 39998 | Boot status (3/6/38/46) | Heartbeat, see boot phases above |
| FC03 | 49985 | 247 | CMO identity |
| FC03 | 39900 | 1 | Online/ready flag |

**Notification mechanism:**

| Function | Register | Response | Description |
|----------|----------|----------|-------------|
| FC04 | 40000 | 3 (idle) or 1 (pending) | Notification flag |
| FC04 | 40001 (×3) | [3, 1, 134] | Notification payload (when pending) |
| FC04 | 134 | Setpoint × 10 | Room temperature setpoint |
| FC04 | 40150 | 0 | Secondary notification channel (must respond, timeout causes reboot) |

**Boot identity (read once during Phase 1-2):**

| Function | Register | Count | Response | Description |
|----------|----------|-------|----------|-------------|
| FC04 | 65535 | 1 | 2 | Protocol version |
| FC04 | 65524 | 2 | [4, 0] | Firmware version |
| FC04 | 39920 | 9 | [21313,19245,...] | Article number |
| FC04 | 39930 | 5 | [31082,26994,...] | Serial number |
| FC04 | 39948 | 2 | [0x83F9, 0x6987] | Checksum |
| FC04 | 42000 | 1 | 1 | Feature flag |
| FC04 | 42003 | 1 | 1 | Feature flag |
| FC03 | 49996 | 4 | [6304, 0, 2, 0] | Device descriptor |
| FC03 | 45500 | 3 | [1, 5, 1] | Capabilities |
| FC03 | 50105 | 1 | 1 | Feature flag |
| FC03 | 65402 | 7 | [14131,14645,13619,12853,13105,12592,12599] | Config checksum (CRITICAL) |

**Writes you must accept:**

| Function | What to do |
|----------|-----------|
| FC06 (any register) | Echo back the request (first 6 bytes + CRC) |
| FC16 (any register) | ACK (first 6 bytes of request + CRC) |
| FC06 reg 45102 = 1 | Echo, then return Exception Code 6 for ~10s (reboot) |
| FC06 reg 45000 = 3 | Echo, clear notification flag (40000 → 3) |
| FC06 reg 134 | Echo, store as initial setpoint (master restores last known value) |

### How This Was Reverse Engineered

This protocol was decoded by:
1. Sniffing the internal bus with a passive RS-485 adapter while changing setpoints via the Cetetherm app
2. Capturing the CMO boot sequence by hot-plugging the real CMO module and recording all Modbus frames
3. Iteratively building an impersonation script (v1→v4) until the bus master accepted it as a real CMO
4. The key breakthroughs were discovering:
   - The notification/mailbox mechanism (setpoint is NOT continuously polled)
   - Hot-plug boot status must start at **3** (not 7)
   - Reg 65402 must return config checksum values (without this, master never sends config)
   - Reg 40000 idle value is **3** (not 0)
