/*
 * Cetetherm CMO Impersonation Firmware
 *
 * Replaces the CMO40 cloud module on the Cetetherm Mini Retro P internal bus.
 * Acts as Modbus slave 246 (0xF6), simulates boot sequence, and delivers
 * setpoint changes via the notification/mailbox mechanism.
 *
 * Also passively sniffs sensor data from the controller (addr 226) and
 * publishes it via MQTT.
 *
 * Hardware: ESP32-WROOM + TTL485-v2.0 (auto direction control)
 * Protocol: Modbus RTU, 57600 baud, 8-E-1
 *
 * MQTT topics:
 *   cetetherm/setpoint       — subscribe: set new setpoint (e.g. "23.5")
 *   cetetherm/setpoint/state — publish: current setpoint value
 *   cetetherm/sensors        — publish: controller input registers as JSON (scaled)
 *   cetetherm/rmu            — publish: RMU (addr 168) input registers as JSON
 *   cetetherm/status         — publish: status JSON every 10s
 *   cetetherm/available      — LWT: "online" / "offline"
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "config.h"

// Forward declarations
static void mqttLog(const char* fmt, ...);
static uint8_t uartBuf[512];
static size_t uartBufLen = 0;

// Modbus RTU inter-frame gap: 3.5 char times @ 57600 = ~0.7ms, use 2ms
#define FRAME_GAP_MS 2
#define CONTROLLER_ADDR 0xE2  // 226
#define RMU_ADDR        0xA8  // 168
#define SENSOR_REG_COUNT 37   // Input registers 0-36
#define SENSOR2_REG_START 1000
#define SENSOR2_REG_COUNT 48  // Input registers 1000-1047

// ---------------------------------------------------------------------------
// Modbus CRC16
// ---------------------------------------------------------------------------
static uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else         crc >>= 1;
        }
    }
    return crc;
}

static bool crcValid(const uint8_t* frame, size_t len) {
    if (len < 4) return false;
    uint16_t expected = crc16(frame, len - 2);
    uint16_t actual = frame[len - 2] | (frame[len - 1] << 8);
    return expected == actual;
}

// ---------------------------------------------------------------------------
// Response builders
// ---------------------------------------------------------------------------
static uint8_t respBuf[256];

static size_t finalize(uint8_t* buf, size_t len) {
    uint16_t crc = crc16(buf, len);
    buf[len]     = crc & 0xFF;
    buf[len + 1] = (crc >> 8) & 0xFF;
    return len + 2;
}

static size_t fcResponse(uint8_t fc, uint8_t regCount, const uint16_t* values) {
    respBuf[0] = CMO_ADDR;
    respBuf[1] = fc;
    respBuf[2] = regCount * 2;
    for (int i = 0; i < regCount; i++) {
        respBuf[3 + i * 2]     = (values[i] >> 8) & 0xFF;
        respBuf[3 + i * 2 + 1] = values[i] & 0xFF;
    }
    return finalize(respBuf, 3 + regCount * 2);
}

static size_t exceptionResponse(uint8_t fc, uint8_t excCode) {
    respBuf[0] = CMO_ADDR;
    respBuf[1] = fc | 0x80;
    respBuf[2] = excCode;
    return finalize(respBuf, 3);
}

static size_t fc06Echo(const uint8_t* frame) {
    memcpy(respBuf, frame, 6);
    return finalize(respBuf, 6);
}

static size_t fc16Ack(const uint8_t* frame) {
    memcpy(respBuf, frame, 6);
    return finalize(respBuf, 6);
}

// ---------------------------------------------------------------------------
// CMO State
// ---------------------------------------------------------------------------
static struct {
    unsigned long startTime;
    bool rebooting;
    unsigned long rebootStart;

    int16_t setpointRaw;       // current setpoint * 10
    bool setpointReceived;     // true once master writes initial setpoint
    bool notificationPending;
    bool notificationAcked;

    // Stats
    uint32_t polls;
    uint32_t fc06Count;
    uint32_t fc16Count;
    uint32_t bootQueries;
    uint32_t fc04_40000;
    uint32_t fc04_134;
    uint32_t notifications;
    uint32_t exceptions;
    uint32_t unknown;
} cmo;

static void cmoInit(float setpointCelsius) {
    cmo.startTime = millis();
    cmo.rebooting = false;
    cmo.rebootStart = 0;
    cmo.setpointRaw = (int16_t)(setpointCelsius * 10);
    cmo.setpointReceived = false;
    cmo.notificationPending = false;
    cmo.notificationAcked = false;
    cmo.polls = 0;
    cmo.fc06Count = 0;
    cmo.fc16Count = 0;
    cmo.bootQueries = 0;
    cmo.fc04_40000 = 0;
    cmo.fc04_134 = 0;
    cmo.notifications = 0;
    cmo.exceptions = 0;
    cmo.unknown = 0;
}

static float elapsed() {
    return (millis() - cmo.startTime) / 1000.0f;
}

static bool isRebooting() {
    if (!cmo.rebooting) return false;
    if ((millis() - cmo.rebootStart) >= (unsigned long)(REBOOT_DURATION * 1000)) {
        cmo.rebooting = false;
        mqttLog("[CMO] Reboot complete, back online\n");
        return false;
    }
    return true;
}

static void triggerReboot() {
    cmo.rebooting = true;
    cmo.rebootStart = millis();
    mqttLog("[CMO] REBOOT triggered (Exception 6)\n");
}

static int getBootStatus() {
    float t = elapsed();
    if (t < BOOT_PHASE0_TIME)  return -1;  // no response
    if (t < BOOT_PHASE1B_TIME) return 3;   // early boot (hot-plug)
    if (t < BOOT_PHASE2_TIME)  return 6;   // booting
    if (t < BOOT_PHASE3_TIME)  return 38;  // ready for config
    return 46;  // operational
}

// ---------------------------------------------------------------------------
// Sensor sniffing state
// ---------------------------------------------------------------------------
static int16_t sensorRegs[SENSOR_REG_COUNT];
static bool sensorsValid = false;
static int16_t sensor2Regs[SENSOR2_REG_COUNT];
static bool sensors2Valid = false;
// RMU: master writes to RMU (it's a display), so we sniff write requests
#define RMU_MAX_REG 256
static int16_t rmuRegs[RMU_MAX_REG];
static bool rmuRegSeen[RMU_MAX_REG];  // tracks which regs have been written
static bool rmuValid = false;

// Generic bus capture: every register block on the bus that is not ours
// (master writes via FC06/FC16, slave answers to FC03/FC04), keyed by
// (addr, kind, start). Published on change to cetetherm/bus/<addr>/<kind>/<start>
// so unknown commands (e.g. RMU forced control) can be found by diffing.
#define BUS_MAX_BLOCKS     32
#define BUS_MAX_REGS       64
#define BUS_MIN_GAP_MS     100   // spacing between bus publishes (keeps UART serviced)
#define BUS_REFRESH_MS     60000 // republish every block at least this often
enum BusKind : uint8_t { BUS_W = 0, BUS_R3 = 3, BUS_R4 = 4 };
struct BusBlock {
    uint8_t addr;
    BusKind kind;
    uint16_t start;
    uint16_t count;
    int16_t vals[BUS_MAX_REGS];
    bool dirty;
    unsigned long lastPub;
};
static BusBlock busBlocks[BUS_MAX_BLOCKS];
static int busBlockCount = 0;
static uint32_t busDropped = 0;  // blocks that did not fit in the table

static void busCapture(uint8_t addr, BusKind kind, uint16_t start,
                       uint16_t count, const uint8_t* data) {
    if (count > BUS_MAX_REGS) count = BUS_MAX_REGS;
    BusBlock* b = nullptr;
    for (int i = 0; i < busBlockCount; i++) {
        BusBlock& c = busBlocks[i];
        if (c.addr == addr && c.kind == kind && c.start == start && c.count == count) {
            b = &c;
            break;
        }
    }
    if (!b) {
        if (busBlockCount >= BUS_MAX_BLOCKS) { busDropped++; return; }
        b = &busBlocks[busBlockCount++];
        b->addr = addr; b->kind = kind; b->start = start; b->count = count;
        b->dirty = true; b->lastPub = 0;
    }
    for (uint16_t i = 0; i < count; i++) {
        int16_t v = (int16_t)((data[i * 2] << 8) | data[i * 2 + 1]);
        if (b->vals[i] != v) { b->vals[i] = v; b->dirty = true; }
    }
}

// Track last request to match responses
static uint8_t lastReqAddr = 0;
static uint8_t lastReqFC = 0;
static uint16_t lastReqStartReg = 0;
static uint16_t lastReqCount = 0;

// ---------------------------------------------------------------------------
// CMO register handler
// ---------------------------------------------------------------------------
static size_t handleCmoRequest(const uint8_t* frame, size_t frameLen) {
    uint8_t fc = frame[1];

    // Reboot phase: Exception Code 6 for all requests
    if (isRebooting()) {
        cmo.exceptions++;
        return exceptionResponse(fc, 6);
    }

    // Phase 0: no response
    int bootStatus = getBootStatus();
    if (bootStatus < 0) return 0;

    // FC03/FC04 — Read registers (8-byte request)
    if ((fc == 3 || fc == 4) && frameLen == 8) {
        uint16_t startReg = (frame[2] << 8) | frame[3];
        uint16_t count    = (frame[4] << 8) | frame[5];

        if (fc == 4) {  // Input registers
            if (startReg == 39998 && count == 1) {
                cmo.polls++;
                uint16_t v = bootStatus;
                return fcResponse(4, 1, &v);
            }
            if (startReg == 134 && count == 1) {
                cmo.fc04_134++;
                if (cmo.notificationPending) cmo.notificationAcked = true;
                uint16_t v = (uint16_t)cmo.setpointRaw;
                mqttLog("[CMO] SETPOINT READ: %.1f°C\n", cmo.setpointRaw / 10.0f);
                return fcResponse(4, 1, &v);
            }
            if (startReg == 40000 && count == 1) {
                cmo.fc04_40000++;
                uint16_t v = cmo.notificationPending ? 1 : 3;
                return fcResponse(4, 1, &v);
            }
            if (startReg == 40001 && count == 3) {
                if (cmo.notificationPending) {
                    uint16_t vals[] = {3, 1, 134};
                    return fcResponse(4, 3, vals);
                } else {
                    uint16_t vals[] = {0, 0, 0};
                    return fcResponse(4, 3, vals);
                }
            }
            if (startReg == 40150 && count == 1) {
                cmo.fc04_40000++;
                uint16_t v = 0;
                return fcResponse(4, 1, &v);
            }
            if (startReg == 65535 && count == 1) {
                cmo.bootQueries++;
                uint16_t v = 2;
                return fcResponse(4, 1, &v);
            }
            if (startReg == 65524 && count == 2) {
                cmo.bootQueries++;
                uint16_t vals[] = {4, 0};
                return fcResponse(4, 2, vals);
            }
            if (startReg == 39920 && count == 9) {
                cmo.bootQueries++;
                uint16_t vals[] = {21313, 19245, 12611, 13875, 13369, 13123, 13112, 17731, 0};
                return fcResponse(4, 9, vals);
            }
            if (startReg == 39930 && count == 5) {
                cmo.bootQueries++;
                uint16_t vals[] = {31082, 26994, 13914, 21092, 30322};
                return fcResponse(4, 5, vals);
            }
            if (startReg == 39948 && count == 2) {
                cmo.bootQueries++;
                uint16_t vals[] = {0x83F9, 0x6987};
                return fcResponse(4, 2, vals);
            }
            if (startReg == 42000 && count == 1) {
                cmo.bootQueries++;
                uint16_t v = 1;
                return fcResponse(4, 1, &v);
            }
            if (startReg == 42003 && count == 1) {
                cmo.bootQueries++;
                uint16_t v = 1;
                return fcResponse(4, 1, &v);
            }
            cmo.unknown++;
            return 0;

        } else {  // FC03 — Holding registers
            if (startReg == 49985 && count == 1) {
                cmo.polls++;
                uint16_t v = 247;
                return fcResponse(3, 1, &v);
            }
            if (startReg == 39900 && count == 1) {
                cmo.polls++;
                uint16_t v = 1;
                return fcResponse(3, 1, &v);
            }
            if (startReg == 49996 && count == 4) {
                cmo.bootQueries++;
                uint16_t vals[] = {6304, 0, 2, 0};
                return fcResponse(3, 4, vals);
            }
            if (startReg == 45500 && count == 3) {
                cmo.bootQueries++;
                uint16_t vals[] = {1, 5, 1};
                return fcResponse(3, 3, vals);
            }
            if (startReg == 50105 && count == 1) {
                cmo.bootQueries++;
                uint16_t v = 1;
                return fcResponse(3, 1, &v);
            }
            if (startReg == 65402 && count == 7) {
                cmo.bootQueries++;
                uint16_t vals[] = {14131, 14645, 13619, 12853, 13105, 12592, 12599};
                return fcResponse(3, 7, vals);
            }
            cmo.unknown++;
            return 0;
        }
    }

    // FC06 — Write Single Register
    if (fc == 6 && frameLen == 8) {
        cmo.fc06Count++;
        uint16_t reg = (frame[2] << 8) | frame[3];
        int16_t val = (int16_t)((frame[4] << 8) | frame[5]);

        if (reg == 134) {
            mqttLog("[CMO] Master wrote initial setpoint: %.1f°C\n", val / 10.0f);
            if (!cmo.notificationPending && cmo.fc04_134 == 0) {
                cmo.setpointRaw = val;
            }
            cmo.setpointReceived = true;
        }
        if (reg == 45000 && val == 3) {
            if (cmo.notificationAcked) {
                cmo.notificationPending = false;
                cmo.notificationAcked = false;
                cmo.notifications++;
                mqttLog("[CMO] Notification acknowledged! Setpoint delivered.\n");
            }
        }
        if (reg == 45102 && val == 1) {
            size_t len = fc06Echo(frame);
            triggerReboot();
            return len;
        }
        return fc06Echo(frame);
    }

    // FC16 — Write Multiple Registers
    if (fc == 16 && frameLen > 8) {
        cmo.fc16Count++;
        return fc16Ack(frame);
    }

    cmo.unknown++;
    return 0;
}

// ---------------------------------------------------------------------------
// Frame dispatcher — called for every complete frame from the bus
// ---------------------------------------------------------------------------
static void processFrame(const uint8_t* frame, size_t len) {
    if (len < 4 || !crcValid(frame, len)) return;

    uint8_t addr = frame[0];
    uint8_t fc = frame[1];

    // --- Track requests (to match responses later) ---
    // A request is always 8 bytes for FC03/04/06
    if (len == 8 && (fc == 3 || fc == 4 || fc == 6)) {
        lastReqAddr = addr;
        lastReqFC = fc;
        lastReqStartReg = (frame[2] << 8) | frame[3];
        lastReqCount = (frame[4] << 8) | frame[5];
    }
    // FC16 request: variable length, first 4 bytes are addr/fc/regHi/regLo
    if (fc == 16 && len > 8) {
        lastReqAddr = addr;
        lastReqFC = fc;
        lastReqStartReg = (frame[2] << 8) | frame[3];
        lastReqCount = (frame[4] << 8) | frame[5];
    }

    // --- Handle CMO requests (addressed to us) ---
    if (addr == CMO_ADDR) {
        size_t respLen = handleCmoRequest(frame, len);
        if (respLen > 0) {
            Serial2.write(respBuf, respLen);
        }
        return;
    }

    // --- Generic bus capture (everything that is not the CMO) ---
    if (fc == 16 && len > 9) {  // master write request: addr fc start count bytes data crc
        uint16_t start = (frame[2] << 8) | frame[3];
        uint16_t count = (frame[4] << 8) | frame[5];
        if (frame[6] == count * 2 && len == (size_t)(9 + frame[6]))
            busCapture(addr, BUS_W, start, count, &frame[7]);
    } else if (fc == 6 && len == 8) {  // single write (request and echo are identical)
        uint16_t start = (frame[2] << 8) | frame[3];
        busCapture(addr, BUS_W, start, 1, &frame[4]);
    } else if ((fc == 3 || fc == 4) && len > 5 && len == (size_t)(5 + frame[2]) &&
               lastReqAddr == addr && lastReqFC == fc && frame[2] == lastReqCount * 2) {
        busCapture(addr, fc == 3 ? BUS_R3 : BUS_R4, lastReqStartReg, lastReqCount, &frame[3]);
    }

    // --- Sniff sensor data from controller responses ---
    // Response from addr 226, FC04, regs 0..N (N >= 36)
    if (addr == CONTROLLER_ADDR && fc == 4 && len > 5) {
        uint8_t byteCount = frame[2];

        // Match: last request was to addr 226, FC04, regs 0-36 or more.
        // Controller sw 1.6.9 reads 39 regs (0-38); 0-36 keep their layout.
        if (byteCount == lastReqCount * 2 &&
            lastReqAddr == CONTROLLER_ADDR &&
            lastReqFC == 4 &&
            lastReqStartReg == 0 &&
            lastReqCount >= SENSOR_REG_COUNT) {

            for (int i = 0; i < SENSOR_REG_COUNT; i++) {
                sensorRegs[i] = (int16_t)((frame[3 + i * 2] << 8) | frame[3 + i * 2 + 1]);
            }
            sensorsValid = true;
        }

        // Match: last request was to addr 226, FC04, regs 1000-1047
        uint8_t expected2 = SENSOR2_REG_COUNT * 2;  // 96
        if (byteCount == expected2 &&
            lastReqAddr == CONTROLLER_ADDR &&
            lastReqFC == 4 &&
            lastReqStartReg == SENSOR2_REG_START &&
            lastReqCount == SENSOR2_REG_COUNT) {

            for (int i = 0; i < SENSOR2_REG_COUNT; i++) {
                sensor2Regs[i] = (int16_t)((frame[3 + i * 2] << 8) | frame[3 + i * 2 + 1]);
            }
            sensors2Valid = true;
        }
    }

    // --- Sniff RMU (addr 168) write requests ---
    // The master pushes data to the RMU display via FC06/FC16
    if (addr == RMU_ADDR && fc == 6 && len == 8) {
        uint16_t reg = (frame[2] << 8) | frame[3];
        int16_t val = (int16_t)((frame[4] << 8) | frame[5]);
        if (reg < RMU_MAX_REG) {
            rmuRegs[reg] = val;
            rmuRegSeen[reg] = true;
            rmuValid = true;
        }
    }
    if (addr == RMU_ADDR && fc == 16 && len > 8) {
        uint16_t startReg = (frame[2] << 8) | frame[3];
        uint16_t count = (frame[4] << 8) | frame[5];
        uint8_t byteCount = frame[6];
        if (byteCount == count * 2 && startReg + count <= RMU_MAX_REG &&
            len >= (size_t)(7 + byteCount + 2)) {
            for (uint16_t i = 0; i < count; i++) {
                rmuRegs[startReg + i] = (int16_t)((frame[7 + i * 2] << 8) | frame[7 + i * 2 + 1]);
                rmuRegSeen[startReg + i] = true;
            }
            rmuValid = true;
        }
    }
}

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// Printf-style logger: writes to Serial AND publishes to MQTT
static void mqttLog(const char* fmt, ...) {
    char buf[200];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.print(buf);
    if (mqtt.connected()) {
        // Strip trailing newline for cleaner MQTT messages
        size_t len = strlen(buf);
        while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) buf[--len] = 0;
        if (len > 0) mqtt.publish(TOPIC_LOG, buf);
    }
}

static unsigned long lastStatusPublish = 0;
static int16_t lastPublishedSetpoint = -1;  // track to detect changes

static void mqttCallback(char* topic, byte* payload, unsigned int length) {
    if (strcmp(topic, TOPIC_SETPOINT) == 0) {
        char buf[16];
        size_t n = min((unsigned int)sizeof(buf) - 1, length);
        memcpy(buf, payload, n);
        buf[n] = 0;

        float sp = atof(buf);
        if (sp >= 5.0f && sp <= 35.0f) {
            cmo.setpointRaw = (int16_t)(sp * 10);
            cmo.setpointReceived = true;
            cmo.notificationPending = true;
            cmo.notificationAcked = false;
            mqttLog("[MQTT] Setpoint changed to %.1f°C\n", sp);

            char state[8];
            snprintf(state, sizeof(state), "%.1f", sp);
            mqtt.publish(TOPIC_SETPOINT_STATE, state, true);
        }
    }
}

static void mqttReconnect() {
    if (mqtt.connected()) return;

    Serial.print("[MQTT] Connecting...");
    if (mqtt.connect(MQTT_CLIENT, MQTT_USER, MQTT_PASS,
                     TOPIC_AVAILABLE, 0, true, "offline")) {
        Serial.println(" connected");
        mqtt.publish(TOPIC_AVAILABLE, "online", true);
        mqtt.subscribe(TOPIC_SETPOINT);
        lastPublishedSetpoint = -1;  // force re-publish on next loop
    } else {
        Serial.printf(" failed (rc=%d)\n", mqtt.state());
    }
}

static void publishStatus() {
    JsonDocument doc;
    doc["fw"] = FW_VERSION;
    doc["setpoint"] = cmo.setpointRaw / 10.0f;
    doc["boot_status"] = getBootStatus();
    doc["rebooting"] = cmo.rebooting;
    doc["notification"] = cmo.notificationPending ? "pending" : "idle";
    doc["polls"] = cmo.polls;
    doc["fc06"] = cmo.fc06Count;
    doc["fc16"] = cmo.fc16Count;
    doc["boot_queries"] = cmo.bootQueries;
    doc["setpoint_reads"] = cmo.fc04_134;
    doc["delivered"] = cmo.notifications;
    doc["exceptions"] = cmo.exceptions;
    doc["uptime_s"] = millis() / 1000;
    doc["bus_blocks"] = busBlockCount;
    doc["bus_dropped"] = busDropped;

    char buf[400];
    serializeJson(doc, buf, sizeof(buf));
    mqtt.publish(TOPIC_STATUS, buf);
}

// Register name lookup — NULL means use numeric key
static const char* sensorRegName(int reg) {
    switch (reg) {
        case 0:  return "BT2_supply";         // Framledning
        case 1:  return "BT3_return";          // Returledning
        case 2:  return "BT4_coldwater";       // Kallvatten
        case 3:  return "BT38_hotwater_out";   // Varmvatten ut
        case 4:  return "BT68_primary_in";     // Primär in
        case 5:  return "BT69_1_pri_ret_heat"; // Primär retur (värme)
        case 6:  return "BT69_2_pri_ret_hw";   // Primär retur (vatten)
        case 7:  return "outdoor_avg";         // Utetemp medel
        case 8:  return "outdoor_avg2";        // Utetemp medel
        case 9:  return "ext_sensor";          // Extern sensor (disconnected)
        case 10: return "BT1_outdoor";         // Utetemp
        case 14: return "BP17_pri_press_in";   // Primärtryck in (bar)
        case 15: return "BP18_pri_press_out";  // Primärtryck ut (bar)
        case 16: return "BP19_heat_press";     // Värmetryck (bar)
        case 17: return "BF4_hw_flow";         // Varmvattenflöde
        case 18: return "hw_power";            // Active during HW draw
        case 19: return "hw_mode";             // 7=idle, 1=HW active
        case 20: return "QN11_2_ctrl_hw";      // Correlates with reg 30 (HW valve)
        case 21: return "QN11_1_ctrl_heat";    // Correlates with reg 31 (heat valve)
        case 22: return "hw_energy";           // Active during HW draw
        case 23: return "hw_reg23";            // Active during HW draw
        case 24: return "hw_reg24";            // Active during HW draw
        case 25: return "supply_target";       // ~48 idle, changes during HW
        case 26: return "hw_reg26";            // Active during HW draw
        case 30: return "QN11_2_pos_hw";       // Ventil varmvatten (raw/32000 = %)
        case 31: return "QN11_1_pos_heat";     // Ventil värme (raw/32000 = %)
        case 35: return "QN11_2_runtime";      // Motionering (min)
        default: return nullptr;
    }
}

// Apply physical scaling to a sensor register value
static void addScaledSensor(JsonDocument& doc, const char* key, int reg, int16_t raw) {
    switch (reg) {
        // Temperatures: ÷10 = °C
        case 0: case 1: case 2: case 3: case 4:
        case 5: case 6: case 7: case 8: case 10:
        case 25:
            doc[key] = raw / 10.0f;
            break;
        // Pressures: ÷1000 = bar
        case 14: case 15: case 16:
            doc[key] = raw / 1000.0f;
            break;
        // Valve control signals and positions: ÷320 = %
        case 20: case 21: case 30: case 31:
            doc[key] = raw / 320.0f;
            break;
        // Everything else: raw integer
        default:
            doc[key] = raw;
            break;
    }
}

static void publishSensors() {
    if (!sensorsValid) return;

    JsonDocument doc;
    for (int i = 0; i < SENSOR_REG_COUNT; i++) {
        const char* name = sensorRegName(i);
        char numKey[4];
        if (!name) {
            snprintf(numKey, sizeof(numKey), "%d", i);
            name = numKey;
        }
        addScaledSensor(doc, name, i, sensorRegs[i]);
    }

    char buf[768];
    serializeJson(doc, buf, sizeof(buf));
    mqtt.publish(TOPIC_SENSORS, buf);
}

static void publishSensors2() {
    if (!sensors2Valid) return;

    JsonDocument doc;
    for (int i = 0; i < SENSOR2_REG_COUNT; i++) {
        doc[String(SENSOR2_REG_START + i)] = sensor2Regs[i];
    }

    char buf[800];
    serializeJson(doc, buf, sizeof(buf));
    mqtt.publish(TOPIC_SENSORS2, buf);
}

static void publishRmu() {
    if (!rmuValid) return;

    JsonDocument doc;
    for (uint16_t i = 0; i < RMU_MAX_REG; i++) {
        if (rmuRegSeen[i]) {
            doc[String(i)] = rmuRegs[i];
        }
    }

    char buf[1024];
    serializeJson(doc, buf, sizeof(buf));
    mqtt.publish(TOPIC_RMU, buf);
}

// Publish at most one bus block per call, spaced BUS_MIN_GAP_MS apart, so a
// burst of changes never stalls the UART long enough to miss a CMO poll.
static void publishBusOne() {
    static unsigned long lastBusPub = 0;
    static int next = 0;  // round-robin so one busy block cannot starve the rest
    unsigned long now = millis();
    if (now - lastBusPub < BUS_MIN_GAP_MS || busBlockCount == 0) return;

    for (int n = 0; n < busBlockCount; n++) {
        int i = (next + n) % busBlockCount;
        BusBlock& b = busBlocks[i];
        if (!b.dirty && now - b.lastPub < BUS_REFRESH_MS) continue;

        char topic[48];
        const char* kind = b.kind == BUS_W ? "w" : (b.kind == BUS_R3 ? "r3" : "r4");
        snprintf(topic, sizeof(topic), "%s/%u/%s/%u", TOPIC_BUS, b.addr, kind, b.start);

        char buf[BUS_MAX_REGS * 7 + 4];
        size_t pos = 0;
        buf[pos++] = '[';
        for (uint16_t k = 0; k < b.count; k++) {
            pos += snprintf(buf + pos, sizeof(buf) - pos, k ? ",%d" : "%d", b.vals[k]);
        }
        buf[pos++] = ']';
        buf[pos] = 0;

        mqtt.publish(topic, buf);
        b.dirty = false;
        b.lastPub = now;
        lastBusPub = now;
        next = i + 1;
        return;
    }
}

// ---------------------------------------------------------------------------
// UART / gap-based frame detection
// ---------------------------------------------------------------------------
static unsigned long lastByteTime = 0;

static void processUart() {
    // Read available bytes
    while (Serial2.available()) {
        if (uartBufLen < sizeof(uartBuf)) {
            uartBuf[uartBufLen++] = Serial2.read();
        } else {
            Serial2.read();  // discard overflow
        }
        lastByteTime = millis();
    }

    // Complete frame when silence gap detected
    if (uartBufLen > 0 && (millis() - lastByteTime) >= FRAME_GAP_MS) {
        processFrame(uartBuf, uartBufLen);
        uartBufLen = 0;
    }
}

// ---------------------------------------------------------------------------
// Setup & Loop
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    Serial.println();
    Serial.printf("Cetetherm CMO Impersonation v%s — ESP32\n", FW_VERSION);
    Serial.printf("RS-485: UART2 @ %d baud, 8-E-1\n", RS485_BAUD);
    Serial.printf("Pins: RX=GPIO%d, TX=GPIO%d\n", RS485_RX_PIN, RS485_TX_PIN);

    Serial2.setRxBufferSize(2048);  // headroom while an MQTT publish blocks the loop
    Serial2.begin(RS485_BAUD, SERIAL_8E1, RS485_RX_PIN, RS485_TX_PIN);

    cmoInit(22.0f);
    Serial.println("Boot sequence: 3s silent -> 3 -> 6 -> 38 -> 46 -> reboot -> 46");
    Serial.println("Sensor sniffing: addr 226 regs 0-36 + 1000-1047, addr 168 (RMU)");

    // WiFi
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("Connecting to WiFi '%s'", WIFI_SSID);
    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) {
        delay(250);
        Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf(" connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println(" FAILED (will retry in background)");
    }

    // OTA
    ArduinoOTA.setHostname(MQTT_CLIENT);  // "cetetherm-cmo"
    ArduinoOTA.onStart([]() { Serial.println("[OTA] Update starting..."); });
    ArduinoOTA.onEnd([]() { Serial.println("\n[OTA] Done!"); });
    ArduinoOTA.onError([](ota_error_t error) { Serial.printf("[OTA] Error %u\n", error); });
    ArduinoOTA.begin();

    // MQTT — buffer needs to fit sensor JSON (~500 bytes)
    mqtt.setServer(MQTT_BROKER, MQTT_PORT);
    mqtt.setCallback(mqttCallback);
    mqtt.setBufferSize(1024);
}

void loop() {
    // RS-485 frame processing — highest priority
    processUart();

    // WiFi reconnect
    if (WiFi.status() != WL_CONNECTED) {
        static unsigned long lastWifiRetry = 0;
        if (millis() - lastWifiRetry > 30000) {
            WiFi.reconnect();
            lastWifiRetry = millis();
        }
    }

    // MQTT
    if (WiFi.status() == WL_CONNECTED) {
        if (!mqtt.connected()) {
            static unsigned long lastMqttRetry = 0;
            if (millis() - lastMqttRetry > 5000) {
                mqttReconnect();
                lastMqttRetry = millis();
            }
        }
        mqtt.loop();
        ArduinoOTA.handle();

        // Re-publish setpoint/state when it changes — only after master has written it
        if (cmo.setpointReceived && cmo.setpointRaw != lastPublishedSetpoint) {
            lastPublishedSetpoint = cmo.setpointRaw;
            char state[8];
            snprintf(state, sizeof(state), "%.1f", cmo.setpointRaw / 10.0f);
            mqtt.publish(TOPIC_SETPOINT_STATE, state, true);
        }

        // Publish status + sensors periodically
        if (millis() - lastStatusPublish > STATUS_INTERVAL_MS) {
            publishStatus();
            publishSensors();
            publishSensors2();
            publishRmu();
            lastStatusPublish = millis();
        }
        publishBusOne();
    }
}
