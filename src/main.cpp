// Rover firmware: MQTT command interface over HiveMQ Cloud (TLS).
// Put this file at src/main.cpp.
//
// platformio.ini lib_deps:
//   knolleary/PubSubClient
//   bblanchon/ArduinoJson @ ^7
//   pololu/VL53L0X
//
// secrets.h must define: WIFI_SSID, WIFI_PASS, MQTT_HOST, MQTT_USER, MQTT_PASS
//
// Commands go to  rover/cmd   as JSON, replies come on rover/evt with the same "id":
//   CAR MODE (rear motors in parallel on OUT1/OUT2, steering motor on OUT3/OUT4):
//   {"id":1,"op":"move","dir":1,"pct":100,"ms":1000,"steer":-1,"sms":800}
//        dir: 1 forward, -1 reverse | steer: -1 left, 1 right, 0 none | steer pulse capped at MAX_STEER_MS
//   DIFFERENTIAL MODE (one motor per L298N channel, no steering motor):
//   {"id":1,"op":"tank","l":100,"r":100,"ms":700}
//        two-motor differential drive: l / r = -100..100 (negative = reverse), ms = duration
//        spin in place: l=-100, r=100 (turns left) | reply when finished: {"id":1,"ok":true,"done":"move"}
//   {"id":2,"op":"scan","from":0,"to":180,"step":5}
//        servo angles (90 = straight ahead, <90 right, >90 left)
//        reply: {"id":2,"scan":[[angle_from_front_deg, mm], ...]}   (+ = left)
//        mm: distance, or -1 = sensor timeout, -2 = nothing in range
//   {"id":3,"op":"stop"}
//   {"id":4,"op":"sensors"}   -> {"id":4,"ok":true,"cm":42,"ina":true,"v":8.12,"ma":0,"guard":15}
//        cm = HC-SR04 distance straight ahead (-1 = no echo), v / ma = supply voltage and current (INA219)
//   {"id":6,"op":"guard","cm":15}   forward moves stop by themselves closer than this (0 = off); spins never stop
//        every finished move replies {"done":"move"|"obstacle","ma_peak":..,"ma_avg":..} (+ "cm" if an obstacle stopped it)
//   {"id":5,"op":"ping"}      -> health info (uptime, heap, wifi, last reset reason)
// Also published: rover/status ("online"/"offline", retained, offline = last will)
//                 rover/hb     heartbeat every 5 s, so the PC can tell "ESP hung" from "serial monitor died"
// Wireless tools (after the first USB upload):
//   OTA upload:      platformio.ini env with upload_protocol = espota (see rover_platformio_ota.ini)
//   wireless serial: pio device monitor --port socket://<rover-ip>:23     (also keeps the last ~1 KB of
//                    output, so you see the boot messages when you connect)
// Nothing blocks: motors stop on their own timers, "stop" works at any moment, and
// everything stops if Wi-Fi or MQTT drops.
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <VL53L0X.h>
#include <ArduinoOTA.h>
#include "secrets.h"

// ---------------- pins (same as the hardware test) ----------------
const uint8_t MOTOR_A_IN1 = D1;   // L298N IN1 -> OUT1/OUT2
const uint8_t MOTOR_A_IN2 = D2;
const uint8_t MOTOR_B_IN1 = D5;   // L298N IN3 -> OUT3/OUT4 (used to be the steering motor)
const uint8_t MOTOR_B_IN2 = D6;
const uint8_t SERVO_PIN = D4;
const uint8_t I2C_SDA = D7;
const uint8_t I2C_SCL = D3;
const uint8_t SONAR_ECHO = D0;    // HC-SR04 ECHO, through a 1k / 2k divider (echo is 5 V, the ESP8266 is 3.3 V)
const uint8_t SONAR_TRIG = D8;    // HC-SR04 TRIG (D8 must be low at boot: the sensor leaves it low)

// ---------------- settings ----------------
const char* TOPIC_CMD = "rover/cmd";
const char* TOPIC_EVT = "rover/evt";
const char* TOPIC_STATUS = "rover/status";
const char* TOPIC_HB = "rover/hb";
const uint16_t MQTT_PORT = 8883;

const unsigned long MAX_STEER_MS = 2000;
const unsigned long MAX_DRIVE_MS = 3000;    // hard caps, whatever the PC asks for
// Wiring as measured with the `pin` test (wheels lifted, seen from behind the car):
//   a1 (D1) = left wheel backward     b1 (D5) = left wheel forward
//   a2 (D2) = right wheel forward     b2 (D6) = right wheel backward
// i.e. each wheel is driven by one input from each L298N channel (IN2 and IN3 are effectively swapped).
// These are only the DEFAULTS: `python rover.py wiring` re-measures the wiring and stores it in the ESP's
// EEPROM, so after a rewire there is nothing to edit or reflash.
const uint8_t WIRE_PINS[4] = {MOTOR_A_IN1, MOTOR_A_IN2, MOTOR_B_IN1, MOTOR_B_IN2};
const char* WIRE_NAMES[4] = {"a1", "a2", "b1", "b2"};
int wire[4] = {2, 0, 1, 3};   // indices into WIRE_PINS for: left forward, left backward, right forward, right backward
uint8_t leftFwd = D5;
uint8_t leftBack = D1;
uint8_t rightFwd = D2;
uint8_t rightBack = D6;
const bool INVERT_LEFT = false;   // flip a whole wheel here if it ever needs it
const bool INVERT_RIGHT = false;
const unsigned long SCAN_SETTLE_MS = 150;   // wait after each servo move before reading
const unsigned long HEARTBEAT_MS = 5000;
const int MIN_DUTY_PCT = 40;
const int SERVO_CENTER = 90;
const int TOF_TIMEOUT = -1;
const int TOF_OUT_OF_RANGE = -2;

WiFiClientSecure net;
PubSubClient mqtt(net);
Servo pan;
VL53L0X tof;
bool tofOk = false;
int tofFails = 0;

// connection bookkeeping (reported in heartbeats)
bool mqttUp = false;
unsigned long mqttReconnects = 0, wifiReconnects = 0;

// motion state
bool driving = false, steering = false, moveActive = false;
unsigned long driveEnd = 0, steerEnd = 0;
long moveId = 0;

// scan state
bool scanning = false;
long scanId = 0;
int scanAngle = 0, scanTo = 0, scanStep = 5;
unsigned long scanNext = 0;
unsigned long servoDetachAt = 0;
char scanBuf[1500];
int scanLen = 0;

// ---------------- extra sensors: INA219 (I2C 0x40) and HC-SR04 ----------------
const uint8_t INA219_ADDR = 0x40;
const unsigned long SONAR_PERIOD_MS = 80;       // front check while driving forward
const unsigned long CURRENT_PERIOD_MS = 25;     // current sampling while driving
bool inaOk = false;
int guardCm = 15;                               // forward moves stop closer than this (0 = off), see op "guard"
bool movingForward = false, blocked = false;
int blockedCm = 0;
float maPeak = 0, maSum = 0;
int maCount = 0;
unsigned long lastSonarCheck = 0, lastCurrentSample = 0;

void resetStats() {
    maPeak = 0;
    maSum = 0;
    maCount = 0;
    blocked = false;
}

bool inaWrite(uint8_t reg, uint16_t value) {
    Wire.beginTransmission(INA219_ADDR);
    Wire.write(reg);
    Wire.write((uint8_t)(value >> 8));
    Wire.write((uint8_t)(value & 0xFF));
    return Wire.endTransmission() == 0;
}

bool inaRead(uint8_t reg, int16_t& out) {
    Wire.beginTransmission(INA219_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) {
        return false;
    }
    if (Wire.requestFrom(INA219_ADDR, (uint8_t)2) != 2) {
        return false;
    }
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    out = (int16_t)((hi << 8) | lo);
    return true;
}

// Default config: 32 V range, +-320 mV shunt range (= +-3.2 A with the module's 0.1 ohm shunt), 12 bit.
// No calibration register needed: current is computed from the raw shunt voltage (10 uV per count).
bool configureIna() {
    return inaWrite(0x00, 0x399F);
}

bool readIna(float& volts, float& ma) {
    int16_t bus, shunt;
    if (!inaRead(0x02, bus) || !inaRead(0x01, shunt)) {
        return false;
    }
    volts = ((uint16_t)bus >> 3) * 0.004f;          // 4 mV per count, measured on the load side (VIN-)
    ma = fabsf(shunt / 10.0f);                      // 10 uV / 0.1 ohm = 0.1 mA per count
    return true;
}

void sampleCurrent() {
    int16_t shunt;
    if (!inaRead(0x01, shunt)) {
        return;
    }
    float ma = fabsf(shunt / 10.0f);
    if (ma > maPeak) {
        maPeak = ma;
    }
    maSum += ma;
    maCount++;
}

// Distance straight ahead in cm, or -1 if no echo (nothing within ~2 m, or sensor not connected).
int readSonarCm() {
    digitalWrite(SONAR_TRIG, LOW);
    delayMicroseconds(3);
    digitalWrite(SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(SONAR_TRIG, LOW);
    unsigned long us = pulseIn(SONAR_ECHO, HIGH, 12000UL);     // 12 ms = about 2 m
    if (us == 0) {
        return -1;
    }
    return (int)(us / 58);
}

// ---------------- wireless serial (telnet on port 23) ----------------
// Log.printf/println go to the USB serial AND to one telnet client. The last ~1 KB is kept
// and replayed when a client connects, so boot messages are not lost.
void abortAll();
WiFiServer telnetServer(23);
WiFiClient telnetClient;

class DualPrint : public Print {
  public:
    size_t write(uint8_t c) override {
        return write(&c, 1);
    }
    size_t write(const uint8_t* buf, size_t size) override {
        Serial.write(buf, size);
        for (size_t i = 0; i < size; i++) {
            ring[ringPos++] = (char)buf[i];
            if (ringPos >= sizeof(ring)) {
                ringPos = 0;
                ringFull = true;
            }
        }
        if (telnetClient && telnetClient.connected() && telnetClient.availableForWrite() >= (int)size) {
            telnetClient.write(buf, size);   // skipped if the client is not keeping up: never blocks the rover
        }
        return size;
    }
    void replay(WiFiClient& client) {
        if (ringFull) {
            client.write((const uint8_t*)ring + ringPos, sizeof(ring) - ringPos);
        }
        client.write((const uint8_t*)ring, ringPos);
    }

  private:
    char ring[1024];
    size_t ringPos = 0;
    bool ringFull = false;
};
DualPrint Log;

void handleTelnet() {
    if (telnetServer.hasClient()) {
        WiFiClient fresh = telnetServer.available();
        if (telnetClient && telnetClient.connected()) {
            telnetClient.stop();             // newest connection wins
        }
        telnetClient = fresh;
        telnetClient.setNoDelay(true);
        telnetClient.println("--- last output ---");
        Log.replay(telnetClient);
        telnetClient.println("--- live ---");
    }
    while (telnetClient && telnetClient.available()) {
        telnetClient.read();                 // ignore anything typed
    }
}

// ---------------- OTA ----------------
bool servicesStarted = false;

void startNetworkServices() {
    if (servicesStarted) {
        return;
    }
    servicesStarted = true;
    ArduinoOTA.setHostname("rover");
#ifdef OTA_PASS
    ArduinoOTA.setPassword(OTA_PASS);        // optional: #define OTA_PASS "..." in secrets.h
#endif
    ArduinoOTA.onStart([]() {
        abortAll();                          // motors off while flashing
        mqtt.disconnect();
        Log.println("OTA: update starting");
    });
    ArduinoOTA.onEnd([]() { Log.println("OTA: done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t error) { Log.printf("OTA: error %u\n", (unsigned)error); });
    ArduinoOTA.begin();
    telnetServer.begin();
    Log.printf("Services up: OTA host 'rover', telnet log on %s:23\n", WiFi.localIP().toString().c_str());
}

// ---------------- wheel wiring (stored in EEPROM) ----------------
int wireIndex(const char* name) {
    for (int i = 0; i < 4; i++) {
        if (!strcmp(name, WIRE_NAMES[i])) {
            return i;
        }
    }
    return -1;
}

bool wiringValid(const int idx[4]) {
    for (int i = 0; i < 4; i++) {
        if (idx[i] < 0 || idx[i] > 3) {
            return false;
        }
        for (int j = i + 1; j < 4; j++) {
            if (idx[i] == idx[j]) {
                return false;
            }
        }
    }
    return true;
}

void applyWiring(const int idx[4]) {
    for (int i = 0; i < 4; i++) {
        wire[i] = idx[i];
    }
    leftFwd = WIRE_PINS[idx[0]];
    leftBack = WIRE_PINS[idx[1]];
    rightFwd = WIRE_PINS[idx[2]];
    rightBack = WIRE_PINS[idx[3]];
}

void loadWiring() {
    EEPROM.begin(16);
    int idx[4];
    if (EEPROM.read(0) == 0xA5) {
        for (int i = 0; i < 4; i++) {
            idx[i] = EEPROM.read(1 + i);
        }
        if (wiringValid(idx)) {
            applyWiring(idx);
            Log.println("Wiring: loaded from EEPROM");
            return;
        }
    }
    Log.println("Wiring: using defaults (run `python rover.py wiring` to measure it)");
}

void saveWiring(const int idx[4]) {
    EEPROM.write(0, 0xA5);
    for (int i = 0; i < 4; i++) {
        EEPROM.write(1 + i, idx[i]);
    }
    EEPROM.commit();
}

// ---------------- helpers ----------------
int dutyFromPct(int pct) {
    pct = constrain(pct, 0, 100);
    if (pct == 0) {
        return 0;
    }
    int minDuty = (MIN_DUTY_PCT * 1023) / 100;
    return minDuty + (int)(((long)(1023 - minDuty) * (pct - 1)) / 99);
}

void stopMotors() {
    analogWrite(MOTOR_A_IN1, 0);
    analogWrite(MOTOR_A_IN2, 0);
    analogWrite(MOTOR_B_IN1, 0);
    analogWrite(MOTOR_B_IN2, 0);
    driving = false;
    steering = false;
    movingForward = false;
}

void replyOk(long id, const char* extra = "") {
    char buf[128];
    snprintf(buf, sizeof(buf), "{\"id\":%ld,\"ok\":true%s}", id, extra);
    mqtt.publish(TOPIC_EVT, buf);
}

void replyErr(long id, const char* why) {
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"id\":%ld,\"ok\":false,\"err\":\"%s\"}", id, why);
    mqtt.publish(TOPIC_EVT, buf);
}

// Health fields shared by ping replies, the hello message and heartbeats.
int healthJson(char* out, size_t size) {
    return snprintf(out, size,
                    "\"tof\":%s,\"up\":%lu,\"heap\":%u,\"rssi\":%d,\"reset\":\"%s\",\"mq\":%lu,\"wf\":%lu,\"busy\":%d",
                    tofOk ? "true" : "false", millis() / 1000, (unsigned)ESP.getFreeHeap(), (int)WiFi.RSSI(),
                    ESP.getResetReason().c_str(), mqttReconnects, wifiReconnects,
                    (scanning || moveActive) ? 1 : 0);
}

void publishWithHealth(const char* topic, const char* prefix) {
    char health[200];
    healthJson(health, sizeof(health));
    char buf[280];
    snprintf(buf, sizeof(buf), "{%s,%s}", prefix, health);
    mqtt.publish(topic, buf);
}

void replyPing(long id) {
    char prefix[40];
    snprintf(prefix, sizeof(prefix), "\"id\":%ld,\"ok\":true", id);
    publishWithHealth(TOPIC_EVT, prefix);
}

// pct: -100..100, positive = forward (after the polarity flags)
void setMotor(uint8_t fwdPin, uint8_t backPin, int pct, bool invert) {
    pct = constrain(pct, -100, 100);
    if (invert) {
        pct = -pct;
    }
    int duty = dutyFromPct(abs(pct));
    analogWrite(fwdPin, pct > 0 ? duty : 0);
    analogWrite(backPin, pct < 0 ? duty : 0);
}

void startTank(int left, int right, unsigned long ms) {
    ms = min(ms, MAX_DRIVE_MS);
    resetStats();
    movingForward = (left > 0 && right > 0);         // spins are never stopped by the front sensor
    setMotor(leftFwd, leftBack, left, INVERT_LEFT);
    setMotor(rightFwd, rightBack, right, INVERT_RIGHT);
    driveEnd = millis() + ms;
    driving = true;
}

// Car mode: drive motors (in parallel) on channel A = D1/D2, steering motor on channel B = D5/D6.
void startCarDrive(int dir, int pct, unsigned long ms) {
    ms = min(ms, MAX_DRIVE_MS);
    int duty = dutyFromPct(pct);
    resetStats();
    movingForward = dir > 0;
    analogWrite(MOTOR_A_IN1, dir > 0 ? duty : 0);
    analogWrite(MOTOR_A_IN2, dir < 0 ? duty : 0);
    driveEnd = millis() + ms;
    driving = true;
}

void startSteer(int dir, unsigned long ms) {
    ms = min(ms, MAX_STEER_MS);
    digitalWrite(MOTOR_B_IN1, dir < 0 ? HIGH : LOW);   // -1 = left
    digitalWrite(MOTOR_B_IN2, dir > 0 ? HIGH : LOW);   // +1 = right
    steerEnd = millis() + ms;
    steering = true;
}

// ---------------- ToF ----------------
bool configureTof() {
    tof.setTimeout(200);
    if (!tof.init()) {
        return false;
    }
    // Long-range profile (from Pololu's examples): detects weaker echoes, so dark or
    // distant things show up. Costs a little accuracy and ~30 ms per reading.
    tof.setSignalRateLimit(0.1);
    tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
    tof.setMeasurementTimingBudget(66000);           // 66 ms per reading
    return true;
}

int readTof() {
    if (!tofOk) {
        return TOF_TIMEOUT;
    }
    uint16_t mm = tof.readRangeSingleMillimeters();
    if (tof.timeoutOccurred()) {
        if (++tofFails >= 3) {                       // sensor stuck: try to bring it back
            tofFails = 0;
            tofOk = configureTof();
            Log.printf("ToF: 3 timeouts in a row, re-init %s\n", tofOk ? "ok" : "FAILED");
        }
        return TOF_TIMEOUT;
    }
    tofFails = 0;
    if (mm >= 8000) {                                // 8190+ = nothing in range
        return TOF_OUT_OF_RANGE;
    }
    return mm;
}

// ---------------- scan ----------------
void abortScan() {
    if (scanning) {
        scanning = false;
        pan.detach();
    }
}

void abortAll() {
    stopMotors();
    abortScan();
    moveActive = false;
}

void startScan(long id, int from, int to, int step) {
    from = constrain(from, 0, 180);
    to = constrain(to, 0, 180);
    if (from > to) {
        int t = from; from = to; to = t;
    }
    scanId = id;
    scanTo = to;
    scanStep = max(step, 2);
    scanAngle = from;
    scanLen = snprintf(scanBuf, sizeof(scanBuf), "{\"id\":%ld,\"scan\":[", id);
    servoDetachAt = 0;
    pan.attach(SERVO_PIN, 500, 2400);
    pan.write(from);
    scanning = true;
    scanNext = millis() + 500;                       // first move can be long
}

void finishScan() {
    if (scanBuf[scanLen - 1] == ',') {
        scanLen--;
    }
    snprintf(scanBuf + scanLen, sizeof(scanBuf) - scanLen, "]}");
    mqtt.publish(TOPIC_EVT, scanBuf);
    scanning = false;
    pan.write(SERVO_CENTER);
    servoDetachAt = millis() + 600;
}

void updateScan() {
    if (!scanning || (long)(millis() - scanNext) < 0) {
        return;
    }
    int mm = readTof();
    scanLen += snprintf(scanBuf + scanLen, sizeof(scanBuf) - scanLen, "[%d,%d],",
                        scanAngle - SERVO_CENTER, mm);
    scanAngle += scanStep;
    if (scanAngle > scanTo || scanLen > (int)sizeof(scanBuf) - 40) {
        finishScan();
    } else {
        pan.write(scanAngle);
        scanNext = millis() + SCAN_SETTLE_MS;
    }
}

// ---------------- motion ----------------
void updateMotion() {
    unsigned long now = millis();
    if (driving && inaOk && now - lastCurrentSample >= CURRENT_PERIOD_MS) {
        lastCurrentSample = now;
        sampleCurrent();
    }
    if (driving && movingForward && guardCm > 0 && now - lastSonarCheck >= SONAR_PERIOD_MS) {
        lastSonarCheck = now;
        int cm = readSonarCm();
        if (cm > 0 && cm < guardCm) {                // something right in front: stop, and say so
            blockedCm = cm;
            blocked = true;
            stopMotors();
        }
    }
    if (driving && (long)(now - driveEnd) >= 0) {
        analogWrite(MOTOR_A_IN1, 0);
        analogWrite(MOTOR_A_IN2, 0);
        if (!steering) {                    // differential mode drives all four pins from here
            analogWrite(MOTOR_B_IN1, 0);
            analogWrite(MOTOR_B_IN2, 0);
        }
        driving = false;
        movingForward = false;
    }
    if (steering && (long)(now - steerEnd) >= 0) {
        digitalWrite(MOTOR_B_IN1, LOW);
        digitalWrite(MOTOR_B_IN2, LOW);
        steering = false;
    }
    if (moveActive && !driving && !steering) {
        moveActive = false;
        char ex[96];
        int avg = maCount ? (int)(maSum / maCount) : 0;
        if (blocked) {
            snprintf(ex, sizeof(ex), ",\"done\":\"obstacle\",\"cm\":%d,\"ma_peak\":%d,\"ma_avg\":%d",
                     blockedCm, (int)maPeak, avg);
        } else {
            snprintf(ex, sizeof(ex), ",\"done\":\"move\",\"ma_peak\":%d,\"ma_avg\":%d", (int)maPeak, avg);
        }
        replyOk(moveId, ex);
    }
}

// ---------------- MQTT ----------------
void onMessage(char* topic, byte* payload, unsigned int len) {
    JsonDocument doc;
    if (deserializeJson(doc, payload, len)) {
        replyErr(0, "bad json");
        return;
    }
    long id = doc["id"] | 0L;
    const char* op = doc["op"] | "";

    if (!strcmp(op, "stop")) {
        bool wasMoving = moveActive;
        abortAll();
        if (wasMoving) {
            replyErr(moveId, "stopped");
        }
        replyOk(id);
    } else if (!strcmp(op, "move")) {
        if (scanning || moveActive) {
            replyErr(id, "busy");
            return;
        }
        int dir = doc["dir"] | 0;
        int pct = doc["pct"] | 100;
        long ms = doc["ms"] | 0L;
        int steer = doc["steer"] | 0;
        long sms = doc["sms"] | ms;
        if (dir != 0 && ms > 0) {
            startCarDrive(dir, pct, ms);
        }
        if (steer != 0 && sms > 0) {
            startSteer(steer, sms);
        }
        if (driving || steering) {
            moveActive = true;
            moveId = id;
        } else {
            replyOk(id, ",\"done\":\"move\"");
        }
    } else if (!strcmp(op, "tank")) {
        if (scanning || moveActive) {
            replyErr(id, "busy");
            return;
        }
        int l = doc["l"] | 0;
        int r = doc["r"] | 0;
        long ms = doc["ms"] | 0L;
        if (ms > 0 && (l != 0 || r != 0)) {
            startTank(l, r, ms);
            moveActive = true;
            moveId = id;
        } else {
            replyOk(id, ",\"done\":\"move\"");
        }
    } else if (!strcmp(op, "scan")) {
        if (scanning || moveActive) {
            replyErr(id, "busy");
            return;
        }
        if (!tofOk) {
            replyErr(id, "no tof");
            return;
        }
        startScan(id, doc["from"] | 0, doc["to"] | 180, doc["step"] | 5);
    } else if (!strcmp(op, "sensors")) {
        int cm = readSonarCm();
        float volts = 0, ma = 0;
        bool inaGood = inaOk && readIna(volts, ma);
        char ex[100];
        snprintf(ex, sizeof(ex), ",\"cm\":%d,\"ina\":%s,\"v\":%.2f,\"ma\":%d,\"guard\":%d",
                 cm, inaGood ? "true" : "false", volts, (int)ma, guardCm);
        replyOk(id, ex);
    } else if (!strcmp(op, "guard")) {
        guardCm = constrain(doc["cm"] | guardCm, 0, 200);
        char ex[32];
        snprintf(ex, sizeof(ex), ",\"guard\":%d", guardCm);
        replyOk(id, ex);
    } else if (!strcmp(op, "pin")) {
        // Wiring test: drives ONE L298N input pin (a1,a2,b1,b2) and nothing else.
        if (scanning || moveActive) {
            replyErr(id, "busy");
            return;
        }
        const char* name = doc["pin"] | "";
        long ms = doc["ms"] | 600L;
        int pct = doc["pct"] | 100;
        int pin = -1;
        if (!strcmp(name, "a1")) pin = MOTOR_A_IN1;
        else if (!strcmp(name, "a2")) pin = MOTOR_A_IN2;
        else if (!strcmp(name, "b1")) pin = MOTOR_B_IN1;
        else if (!strcmp(name, "b2")) pin = MOTOR_B_IN2;
        if (pin < 0 || ms <= 0) {
            replyErr(id, "pin must be a1, a2, b1 or b2");
            return;
        }
        stopMotors();
        resetStats();
        analogWrite(pin, dutyFromPct(pct));
        driveEnd = millis() + min((unsigned long)ms, MAX_DRIVE_MS);
        driving = true;
        moveActive = true;
        moveId = id;
    } else if (!strcmp(op, "wiring")) {
        // With lf/lb/rf/rb (each one of a1,a2,b1,b2) it sets and stores the wiring; without, it reports it.
        if (!doc["lf"].isNull()) {
            int idx[4] = {wireIndex(doc["lf"] | ""), wireIndex(doc["lb"] | ""),
                          wireIndex(doc["rf"] | ""), wireIndex(doc["rb"] | "")};
            if (!wiringValid(idx)) {
                replyErr(id, "need 4 different pins from a1,a2,b1,b2");
                return;
            }
            stopMotors();
            applyWiring(idx);
            saveWiring(idx);
        }
        char extra[100];
        snprintf(extra, sizeof(extra), ",\"lf\":\"%s\",\"lb\":\"%s\",\"rf\":\"%s\",\"rb\":\"%s\"",
                 WIRE_NAMES[wire[0]], WIRE_NAMES[wire[1]], WIRE_NAMES[wire[2]], WIRE_NAMES[wire[3]]);
        replyOk(id, extra);
    } else if (!strcmp(op, "i2c")) {
        // Lists every device that answers on the I2C bus. The VL53L0X ToF shows up as 41 (0x29).
        char buf[260];
        int n = snprintf(buf, sizeof(buf), "{\"id\":%ld,\"ok\":true,\"i2c\":[", id);
        for (uint8_t addr = 1; addr < 127; addr++) {
            Wire.beginTransmission(addr);
            if (Wire.endTransmission() == 0 && n < (int)sizeof(buf) - 12) {
                n += snprintf(buf + n, sizeof(buf) - n, "%u,", (unsigned)addr);
            }
        }
        if (buf[n - 1] == ',') {
            n--;
        }
        snprintf(buf + n, sizeof(buf) - n, "]}");
        mqtt.publish(TOPIC_EVT, buf);
    } else if (!strcmp(op, "ping")) {
        replyPing(id);
    } else {
        replyErr(id, "unknown op");
    }
}

void connectWifi() {
    static unsigned long last = 0;
    if (WiFi.status() == WL_CONNECTED || (last && millis() - last < 10000)) {
        return;
    }
    last = millis();
    Log.printf("Wi-Fi: connecting to '%s' (status %d)...\n", WIFI_SSID, WiFi.status());
    WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void connectMqtt() {
    static unsigned long last = 0;
    if (millis() - last < 3000) {
        return;
    }
    last = millis();
    Log.printf("MQTT: connecting to %s:%d ...\n", MQTT_HOST, MQTT_PORT);
    if (mqtt.connect("rover-esp8266", MQTT_USER, MQTT_PASS, TOPIC_STATUS, 0, true, "offline")) {
        Log.println("MQTT: connected");
        mqttUp = true;
        mqttReconnects++;
        mqtt.subscribe(TOPIC_CMD);
        mqtt.publish(TOPIC_STATUS, "online", true);
        publishWithHealth(TOPIC_EVT, "\"evt\":\"hello\"");
    } else {
        Log.printf("MQTT: failed, state=%d, heap=%u\n", mqtt.state(), (unsigned)ESP.getFreeHeap());
    }
}

void setup() {
    pinMode(MOTOR_A_IN1, OUTPUT);
    pinMode(MOTOR_A_IN2, OUTPUT);
    pinMode(MOTOR_B_IN1, OUTPUT);
    pinMode(MOTOR_B_IN2, OUTPUT);
    pinMode(SONAR_TRIG, OUTPUT);
    pinMode(SONAR_ECHO, INPUT);
    analogWriteRange(1023);
    analogWriteFreq(1000);
    stopMotors();
    digitalWrite(SONAR_TRIG, LOW);

    Serial.begin(115200);
    delay(300);
    Log.printf("\nBoot, last reset: %s\n", ESP.getResetReason().c_str());
    loadWiring();
    Wire.begin(I2C_SDA, I2C_SCL);
    tofOk = configureTof();
    Log.printf("ToF %s\n", tofOk ? "found" : "NOT found");
    inaOk = configureIna();
    Log.printf("INA219 %s\n", inaOk ? "found" : "NOT found");

    WiFi.mode(WIFI_STA);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);   // no modem sleep: steadier latency for MQTT
    WiFi.setAutoReconnect(true);
    net.setInsecure();                    // TLS without certificate check; fine for a hobby rover
    net.setBufferSizes(512, 512);         // saves RAM on the ESP8266
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setBufferSize(2048);
    mqtt.setKeepAlive(30);
    mqtt.setCallback(onMessage);
}

void loop() {
    static unsigned long lastReport = 0, lastHeartbeat = 0;
    static bool wasWifi = false;
    static bool firstWifi = true;

    if (WiFi.status() != WL_CONNECTED) {
        if (wasWifi) {
            Log.println("Wi-Fi: connection lost");
        }
        wasWifi = false;
        mqttUp = false;
        abortAll();
        connectWifi();
        return;
    }
    if (!wasWifi) {
        wasWifi = true;
        if (!firstWifi) {
            wifiReconnects++;
        }
        firstWifi = false;
        Log.printf("Wi-Fi: connected, IP %s, %d dBm\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    }
    startNetworkServices();
    ArduinoOTA.handle();                  // keep OTA reachable even when MQTT is down
    handleTelnet();
    if (!mqtt.connected()) {
        if (mqttUp) {
            mqttUp = false;
            Log.printf("MQTT: connection lost, state=%d\n", mqtt.state());
        }
        abortAll();                       // never keep moving without a controller
        connectMqtt();
        return;
    }
    mqtt.loop();
    updateMotion();
    updateScan();
    static unsigned long lastTofTry = 0;
    if (!tofOk && !scanning && !moveActive && millis() - lastTofTry > 10000) {
        lastTofTry = millis();                       // sensor missing at boot: keep trying, no reboot needed
        tofOk = configureTof();
        Log.printf("ToF retry: %s\n", tofOk ? "found" : "still missing");
    }
    if (servoDetachAt && (long)(millis() - servoDetachAt) >= 0) {
        pan.detach();
        servoDetachAt = 0;
    }
    if (millis() - lastHeartbeat > HEARTBEAT_MS) {
        lastHeartbeat = millis();
        publishWithHealth(TOPIC_HB, "\"evt\":\"hb\"");
    }
    if (millis() - lastReport > 10000) {
        lastReport = millis();
        Log.printf("alive, up %lus, heap=%u\n", millis() / 1000, (unsigned)ESP.getFreeHeap());
    }
}