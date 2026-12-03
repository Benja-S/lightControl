// ESP32 auto-light: LDR -> lux -> PWM LED, EMQX MQTT, VL53L0X hand gestures (PlatformIO, Arduino framework)
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Adafruit_VL53L0X.h>
#include "secrets.h"

const char* T_STATE = "esp32light/state";
const char* T_CMD   = "esp32light/cmd";

#define LED_PIN 13
#define LDR_PIN 34          // 3.3V - LDR - D34 - 10k - GND (more light = higher reading)
const int N = 10;           // brightness curve buckets (log-spaced, 0..1000 lux)
const float GAMMA_LDR = 0.7;

WiFiClientSecure net;
PubSubClient mqtt(net);
Preferences prefs;
Adafruit_VL53L0X tof;

float curve[N];             // brightness % per lux bucket (learned via hand hold)
float thr = 50, hyst = 20;  // darkness threshold (lux), hysteresis band (% of thr)
float r10 = 15000;          // LDR resistance at 10 lux (set by calibration)
float lux = 0, lastR = 10000, cur = 0, targetB = 0;
bool ledOn = false, manual = false;
int dist = 9999;
bool wasPresent = false, holding = false;
uint32_t pressT = 0, lastStep = 0, lastPub = 0, lastLoop = 0;
int dir = 1;

void saveCurve() { prefs.putBytes("curve", curve, sizeof(curve)); }

float bucketPos() { return constrain(log10(lux + 1) / 3.0, 0.0, 1.0) * (N - 1); }

float curveAt() {
  float p = bucketPos(); int i = (int)p; float f = p - i;
  return i >= N - 1 ? curve[N - 1] : curve[i] * (1 - f) + curve[i + 1] * f;
}

void readLux() {
  long s = 0;
  for (int i = 0; i < 16; i++) s += analogRead(LDR_PIN);
  float raw = s / 16.0;
  lastR = 10000.0 * (4095.0 - raw) / max(raw, 1.0f);
  lastR = max(lastR, 1.0f);
  float l = 10.0 * pow(r10 / lastR, 1.0 / GAMMA_LDR);
  lux += 0.1 * (l - lux);
}

void publishState() {
  JsonDocument d;
  d["lux"] = round(lux * 10) / 10.0; d["on"] = ledOn; d["auto"] = !manual;
  d["bri"] = (int)round(cur); d["thr"] = thr; d["hyst"] = hyst; d["dist"] = dist;
  char buf[256]; size_t n = serializeJson(d, buf);
  mqtt.publish(T_STATE, (const uint8_t*)buf, n, true);
}

void onMsg(char*, byte* p, unsigned int len) {
  JsonDocument d;
  if (deserializeJson(d, p, len)) return;
  if (d["power"].is<bool>()) { manual = true; ledOn = d["power"]; }
  if (d["auto"].is<bool>()) manual = !d["auto"].as<bool>();
  if (!d["thr"].isNull())  { thr = d["thr"];   prefs.putFloat("thr", thr); }
  if (!d["hyst"].isNull()) { hyst = d["hyst"]; prefs.putFloat("hyst", hyst); }
  if (!d["cal"].isNull()) {   // send the real lux (from a phone lux app / lux meter)
    float ref = d["cal"];
    if (ref > 0.5) { r10 = lastR * pow(ref / 10.0, GAMMA_LDR); prefs.putFloat("r10", r10); lux = ref; }
  }
  if (!d["resetCurve"].isNull()) {
    for (int i = 0; i < N; i++) curve[i] = 100 - 80.0 * i / (N - 1);
    saveCurve();
  }
  publishState();
}

void connectNet() {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  }
  if (WiFi.status() == WL_CONNECTED && !mqtt.connected()) {
    if (mqtt.connect("esp32-light", MQTT_USER, MQTT_PASSWD)) mqtt.subscribe(T_CMD);
  }
}

void handleTof() {
  if (tof.isRangeComplete()) dist = tof.readRange();
  bool present = wasPresent ? dist < 200 : dist < 150;
  uint32_t now = millis();
  if (present && !wasPresent) { pressT = now; holding = false; }
  if (present) {
    if (!holding && now - pressT > 500) { holding = true; dir = -dir; }
    if (holding && ledOn && now - lastStep > 30) {       // ping-pong brightness
      lastStep = now;
      int i = (int)round(bucketPos());
      curve[i] += dir * 1.5;
      if (curve[i] >= 100) { curve[i] = 100; dir = -1; }
      if (curve[i] <= 5)   { curve[i] = 5;   dir = 1; }
    }
  }
  if (!present && wasPresent) {
    if (holding) saveCurve();                            // keep learned brightness
    else { manual = true; ledOn = !ledOn; publishState(); } // quick pass = toggle
  }
  wasPresent = present;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  ledcAttach(LED_PIN, 5000, 10);
  prefs.begin("light", false);
  thr = prefs.getFloat("thr", thr); hyst = prefs.getFloat("hyst", hyst); r10 = prefs.getFloat("r10", r10);
  for (int i = 0; i < N; i++) curve[i] = 100 - 80.0 * i / (N - 1);
  if (prefs.getBytesLength("curve") == sizeof(curve)) prefs.getBytes("curve", curve, sizeof(curve));
  if (tof.begin()) tof.startRangeContinuous(); else Serial.println("VL53L0X not found");
  net.setInsecure();                                     // skips cert check; load the EMQX CA cert for production
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMsg);
  mqtt.setBufferSize(512);
  lux = 0;
}

void loop() {
  uint32_t now = millis();
  if (!mqtt.connected() && now % 5000 < 20) connectNet();
  mqtt.loop();
  if (now - lastLoop < 20) return;
  lastLoop = now;

  readLux();
  handleTof();

  if (!manual) {                                          // hysteresis
    if (!ledOn && lux < thr * (1 - hyst / 200.0)) ledOn = true;
    else if (ledOn && lux > thr * (1 + hyst / 200.0)) ledOn = false;
  }
  targetB = ledOn ? curveAt() : 0;
  cur += (targetB - cur) * 0.15;                          // smooth fade
  float duty = pow(cur / 100.0, 2.2) * 1023;              // gamma for perceived brightness
  ledcWrite(LED_PIN, (uint32_t)duty);

  if (now - lastPub > 500 && mqtt.connected()) { lastPub = now; publishState(); }
}