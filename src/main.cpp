// Door-knock detector + MQTT dashboard.
//   - LED1 turns on when a knock is detected, LED2 blinks on each rap.
//   - Every knock is published to iot/T17/knock (Node-RED pops up a notification).
//   - Sensor readings are published to iot/T17/telemetry once per second.
//
// Wi-Fi/MQTT run in their own task on core 0, so a slow TLS connect never
// stalls the 1 kHz sampling in loop() (core 1). Knock detection keeps working
// with LEDs even when the network is down.
//
// Sensors (both mounted on the door):
//   - Analog mic on GPIO 32           -> hears the sharp "rap" sound
//   - MPU-6050 accelerometer on I2C   -> feels the door vibrate
//
// How a knock is told apart from noise:
//   1. Every 1 ms we measure how far each signal is from its quiet baseline.
//      Each sensor has an adaptive noise floor, so steady background noise
//      (fans, traffic, HVAC) raises the threshold instead of triggering.
//   2. A burst of activity is an "event". It ends once both signals fall to
//      END_FRAC of their own peak, so the door ringing after a hard knock
//      doesn't stretch it out. When it ends we classify it:
//        RAP   = sharp (<= MAX_RAP_MS) AND both mic and accelerometer spiked
//                (a sound that also shook the door).
//        NOISE = sustained (voices, music, vacuum), or only one sensor fired
//                (sound in the hallway, or someone leaning on / touching the door).
//   3. A KNOCK is a sequence of MIN_RAPS..MAX_RAPS raps, each 80-1000 ms
//      after the previous one. A single bang (door slam, package dropped)
//      is not a knock; a long run of impacts (hammering, rattling) is not either.
//      Sustained noise in the middle of a sequence cancels it.
//
// Open Serial Monitor at 115200: every event is printed with its numbers so
// the thresholds below can be tuned on the real door.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <math.h>
#include "iot_provision.h"
#include "iot_ca_certs.h"  // Lab 6 / SkillsCheckB: verify EMQX broker cert

// ---------------- MQTT (same broker and topic layout as Lab 5) ----------------
#define TEAM_ID "T17"
const char*    TELEMETRY_TOPIC    = "iot/" TEAM_ID "/telemetry";  // JSON every TELEMETRY_MS, not retained
const char*    KNOCK_TOPIC        = "iot/" TEAM_ID "/knock";      // JSON on each knock, not retained
const char*    STATUS_TOPIC       = "iot/" TEAM_ID "/status";     // "online" / "offline" (Last Will), retained
const uint16_t MQTT_PORT          = 8883;
const uint16_t MQTT_KEEPALIVE_S   = 15;     // broker sends our Will after ~1.5 x this of silence (~22 s)
const uint32_t BACKOFF_START_MS   = 1000;
const uint32_t BACKOFF_MAX_MS     = 30000;

// Telemetry rate: 1 s.
//  - Knock alerts do NOT depend on this: they go out on KNOCK_TOPIC the moment
//    a knock is detected. Telemetry is only the live "what do the sensors see"
//    view, and it reports the PEAK mic level / vibration over each second, so
//    no rap is lost between messages. Slower than ~1 s makes the gauges feel dead
//    while you test the door.
//  - 86,400,000 / 1000 = 86,400 messages/day, 259,200 over the 72-hour test.
//    At ~200 bytes each (payload + MQTT/TLS overhead) that is ~17 MB/day,
//    ~52 MB over 72 h: well inside EMQX Serverless's free 1 GB/month.
//  - It does not change how fast "offline" is detected; the keepalive does.
const uint32_t TELEMETRY_MS       = 1000;
const uint32_t KNOCK_MAX_AGE_MS   = 60000;  // don't send a knock that waited this long for the network
const bool     PRINT_TELEMETRY    = false;  // true = print the JSON each second (buries the tuning output)

// ---------------- Pins (Fall 2026 kit) ----------------
const int LED_1 = 2;     // red: knock detected
const int LED_2 = 4;     // yellow: blinks on each rap (tuning aid)
const int MIC_ADC = 32;  // ADC1 pin, still usable once Wi-Fi is on
const int I2C_SDA = 21, I2C_SCL = 22;

// ---------------- Tuning ----------------
const uint32_t SAMPLE_US      = 1000;  // 1 kHz sampling
const uint32_t CALIBRATE_MS   = 2000;  // keep the door still and quiet at boot

const float    MIC_K          = 5.0f;    // threshold = K x noise floor ...
const float    MIC_MIN_THR    = 100.0f;  // ... but never below this (ADC counts, 0-4095)
const float    ACC_K          = 5.0f;
const float    ACC_MIN_THR    = 0.03f;   // g
// The two minimums above are the defaults. They can be changed live over Serial
// (MIC <level>, ACC <g>) and are saved in NVS, so no re-upload is needed to tune.
volatile float micMinThr      = MIC_MIN_THR;
volatile float accMinThr      = ACC_MIN_THR;
const float    RELEASE_FRAC   = 0.6f;    // event never ends above 60% of threshold (hysteresis)
// A knock is a sharp spike that rings down; sustained noise stays near its peak.
// So an event ends once each signal drops below END_FRAC of ITS OWN peak.
// A hard knock rings longer in absolute terms, but not relative to its peak.
const float    END_FRAC       = 0.25f;
// After an event, the door is still ringing. A new event must beat
// GUARD_FRAC x the last peak, decaying with GUARD_TAU_MS, so the tail isn't a new rap.
const float    GUARD_FRAC     = 0.5f;
const float    GUARD_TAU_MS   = 50.0f;

const uint32_t QUIET_HOLD_MS  = 20;    // this long below release level ends an event
const uint32_t MAX_RAP_MS     = 150;   // longer than this is sustained noise, not a rap
const uint32_t MIN_GAP_MS     = 80;    // raps closer than this are the same rap
const uint32_t MAX_GAP_MS     = 1000;  // longer pause ends the knock sequence
const int      MIN_RAPS       = 2;     // "knock knock"
const int      MAX_RAPS       = 10;    // more than this is hammering / rattling

// Short sound-only events (mic fired, door didn't move) are mostly electrical
// noise on the mic line from the Wi-Fi radio transmitting, plus ordinary sounds
// nearby. They can never be a rap and are too short to cancel a knock, so
// instead of one line each they are summarised every BLIP_REPORT_MS.
// Set LOG_SOUND_ONLY = true to print them all again while tuning.
const bool     LOG_SOUND_ONLY = false;
const uint32_t BLIP_REPORT_MS = 60000;

const uint32_t LED_ON_MS      = 3000;  // how long LED1 stays on after a knock
const uint32_t RAP_BLINK_MS   = 60;

// ---------------- MPU-6050 (register level, as in Lab 3/4) ----------------
const uint8_t MPU_ADDR         = 0x68;
const uint8_t MPU_SMPLRT_DIV   = 0x19;
const uint8_t MPU_CONFIG       = 0x1A;
const uint8_t MPU_ACCEL_CONFIG = 0x1C;
const uint8_t MPU_ACCEL_XOUT_H = 0x3B;
const uint8_t MPU_PWR_MGMT_1   = 0x6B;
const uint8_t MPU_WHO_AM_I     = 0x75;
const float   ACCEL_LSB_PER_G  = 16384.0f;  // +/-2 g: best resolution for small vibrations

struct Vec3 { float x, y, z; };

bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuReadRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, len) < len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool mpuBegin() {
  uint8_t who = 0;
  bool ok = mpuWriteReg(MPU_PWR_MGMT_1, 0x01) &&    // wake, PLL clock
            mpuWriteReg(MPU_SMPLRT_DIV, 0x00) &&    // 1 kHz output
            mpuWriteReg(MPU_CONFIG, 0x01) &&        // ~184 Hz low-pass: keeps sharp knock transients
            mpuWriteReg(MPU_ACCEL_CONFIG, 0x00) &&  // +/-2 g
            mpuReadRegs(MPU_WHO_AM_I, &who, 1);
  if (ok) Serial.printf("MPU-6050 OK (WHO_AM_I=0x%02X)\n", who);
  return ok;
}

bool readAccel(Vec3& a) {
  uint8_t raw[6];
  if (!mpuReadRegs(MPU_ACCEL_XOUT_H, raw, 6)) return false;
  a.x = (int16_t)((raw[0] << 8) | raw[1]) / ACCEL_LSB_PER_G;
  a.y = (int16_t)((raw[2] << 8) | raw[3]) / ACCEL_LSB_PER_G;
  a.z = (int16_t)((raw[4] << 8) | raw[5]) / ACCEL_LSB_PER_G;
  return true;
}

// ---------------- Signal state ----------------
bool  mpuOk = false;
float micDc = 2048.0f;          // mic DC bias (module output sits around Vcc/2)
Vec3  accBase = {0, 0, 0};      // accelerometer at rest (gravity + offsets)
float micFloor = 0, accFloor = 0;  // mean deviation while quiet

float micThr() { return fmaxf(micMinThr, micFloor * MIC_K); }
float accThr() { return fmaxf(accMinThr, accFloor * ACC_K); }

// ---------------- Telemetry shared with the network task ----------------
// The sampler (core 1) folds every sample into this window; the network task
// (core 0) takes a snapshot and resets it once per second.
struct Telemetry {
  int   micLo, micHi;   // raw ADC extremes in the window -> mic_level = hi - lo
  Vec3  acc;            // latest accelerometer reading
  bool  accOk;
  float vibPeak;        // largest deviation from the at-rest baseline (g)
};
Telemetry telem = {4095, 0, {0, 0, 0}, false, 0};
portMUX_TYPE telemMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t knockTotal = 0;

struct KnockEvent { uint8_t raps; uint32_t atMs; };
QueueHandle_t knockQueue;

void noteTelemetry(int lo, int hi, const Vec3* a, float accDev) {
  portENTER_CRITICAL(&telemMux);
  telem.micLo = min(telem.micLo, lo);
  telem.micHi = max(telem.micHi, hi);
  if (a) { telem.acc = *a; telem.accOk = true; }
  telem.vibPeak = fmaxf(telem.vibPeak, accDev);
  portEXIT_CRITICAL(&telemMux);
}

// Returns how far each sensor is from its baseline right now, and slowly
// tracks the baselines so drift and temperature don't matter.
void readDeviations(float& micDev, float& accDev) {
  // Mic: take the largest of a few quick samples so a short click isn't missed.
  int lo = 4095, hi = 0;
  for (int i = 0; i < 4; i++) {
    int v = analogRead(MIC_ADC);
    lo = min(lo, v);
    hi = max(hi, v);
  }
  float mid = (lo + hi) * 0.5f;
  micDc += (mid - micDc) * (1.0f / 1024);  // ~1 s DC tracker
  micDev = fmaxf(fabsf(hi - micDc), fabsf(lo - micDc));

  accDev = 0;
  Vec3 a;
  bool accRead = mpuOk && readAccel(a);
  if (accRead) {
    float dx = a.x - accBase.x, dy = a.y - accBase.y, dz = a.z - accBase.z;
    accDev = sqrtf(dx * dx + dy * dy + dz * dz);
    // ~0.5 s baseline tracker. Each step is clamped so a 2 g knock barely moves
    // the baseline, while a real small shift (board nudged by a hard hit) is
    // absorbed in well under a second instead of looking like vibration.
    const float k = 1.0f / 500, lim = accThr();
    accBase.x += fmaxf(-lim, fminf(lim, dx)) * k;
    accBase.y += fmaxf(-lim, fminf(lim, dy)) * k;
    accBase.z += fmaxf(-lim, fminf(lim, dz)) * k;
  }
  noteTelemetry(lo, hi, accRead ? &a : nullptr, accDev);
}

void updateFloors(float micDev, float accDev) {
  // Only learn from quiet samples, clamped so a stray spike can't inflate the floor.
  const float k = 1.0f / 1000;  // ~1 s
  micFloor += (fminf(micDev, micThr()) - micFloor) * k;
  accFloor += (fminf(accDev, accThr()) - accFloor) * k;
}

void calibrate() {
  Serial.printf("Calibrating for %lu ms: keep the door still and quiet...\n", CALIBRATE_MS);
  // Seed baselines from the first readings.
  long micSum = 0;
  Vec3 accSum = {0, 0, 0};
  const int N = 200;
  for (int i = 0; i < N; i++) {
    micSum += analogRead(MIC_ADC);
    Vec3 a;
    if (mpuOk && readAccel(a)) { accSum.x += a.x; accSum.y += a.y; accSum.z += a.z; }
    delay(2);
  }
  micDc = (float)micSum / N;
  accBase = {accSum.x / N, accSum.y / N, accSum.z / N};

  // Then measure the noise floor directly.
  float micAcc = 0, accAcc = 0;
  int n = 0;
  uint32_t start = millis();
  while (millis() - start < CALIBRATE_MS) {
    float m, a;
    readDeviations(m, a);
    micAcc += m; accAcc += a; n++;
    delayMicroseconds(SAMPLE_US);
  }
  micFloor = micAcc / n;
  accFloor = accAcc / n;
  Serial.printf("Mic: DC=%.0f floor=%.1f thr=%.1f | Accel floor=%.4f g thr=%.4f g\n",
                micDc, micFloor, micThr(), accFloor, accThr());
}

// ---------------- Event + knock state machine ----------------
bool     inEvent = false;
uint32_t evStart = 0, evLastLoud = 0, evMicLast = 0, evAccLast = 0;
float    evMicPeak = 0, evAccPeak = 0;
float    guardMic = 0, guardAcc = 0;  // decaying "ring-down" thresholds from the last event
const float GUARD_DECAY = expf(-1.0f / GUARD_TAU_MS);  // per 1 ms sample

int      rapCount = 0;
uint32_t lastRapAt = 0;

uint32_t blipCount = 0;
float    blipPeak = 0;

uint32_t led1OffAt = 0, led2OffAt = 0;
bool     led1On = false, led2On = false;

void onKnockDetected(int raps) {
  Serial.printf(">>> KNOCK DETECTED (%d raps) <<<\n", raps);
  digitalWrite(LED_1, HIGH);
  led1On = true;
  led1OffAt = millis() + LED_ON_MS;
  knockTotal++;
  // Hand it to the network task; never block the sampler waiting for MQTT.
  KnockEvent ev = {(uint8_t)raps, millis()};
  if (xQueueSend(knockQueue, &ev, 0) != pdTRUE) Serial.println("    (knock queue full, not sent)");
}

void resetSequence() { rapCount = 0; }

void finishSequence() {
  if (rapCount >= MIN_RAPS && rapCount <= MAX_RAPS) {
    onKnockDetected(rapCount);
  } else if (rapCount > 0) {
    Serial.printf("    sequence of %d rap(s) -> not a knock\n", rapCount);
  }
  resetSequence();
}

void classifyEvent(uint32_t now) {
  uint32_t dur = evLastLoud - evStart;
  bool micHit = evMicPeak > micThr();
  bool accHit = !mpuOk || evAccPeak > accThr();  // mic-only fallback if the MPU is missing
  bool isRap = dur <= MAX_RAP_MS && micHit && accHit;

  const char* why = isRap                        ? "RAP"
                  : dur > MAX_RAP_MS && micHit   ? "noise (too long)"
                  : dur > MAX_RAP_MS             ? "ignored (slow vibration, door settling)"
                  : !accHit                      ? "noise (sound only, door didn't move)"
                                                 : "noise (vibration only, no sharp sound)";
  if (!LOG_SOUND_ONLY && !isRap && micHit && !accHit && dur <= MAX_RAP_MS) {
    blipCount++;
    blipPeak = fmaxf(blipPeak, evMicPeak);
    return;  // can't cancel a sequence (too short), so nothing else to do
  }
  Serial.printf("event %3lums (mic %3lu, acc %3lu) mic=%5.0f/%-5.0f acc=%.3f/%.3f g -> %s\n",
                dur, evMicLast - evStart, evAccLast - evStart,
                evMicPeak, micThr(), evAccPeak, accThr(), why);

  if (!isRap) {
    // Sustained SOUND (voices, music, a vacuum) breaks up a knock in progress.
    // Short blips and slow silent vibration (the door settling after hard
    // knocks, someone leaning on it) are just ignored.
    if (dur > MAX_RAP_MS && micHit && rapCount > 0) {
      Serial.println("    sequence cancelled by noise");
      resetSequence();
    }
    return;
  }

  if (rapCount > 0 && evStart - lastRapAt < MIN_GAP_MS) return;  // echo of the last rap
  rapCount++;
  lastRapAt = evStart;
  digitalWrite(LED_2, HIGH);
  led2On = true;
  led2OffAt = now + RAP_BLINK_MS;
}

void processSample(float micDev, float accDev, uint32_t now) {
  guardMic *= GUARD_DECAY;
  guardAcc *= GUARD_DECAY;

  if (!inEvent) {
    bool loud = micDev > fmaxf(micThr(), guardMic) ||
                (mpuOk && accDev > fmaxf(accThr(), guardAcc));
    if (loud) {
      inEvent = true;
      evStart = evLastLoud = evMicLast = evAccLast = now;
      evMicPeak = micDev;
      evAccPeak = accDev;
    } else if (guardMic <= micFloor && guardAcc <= accFloor) {
      updateFloors(micDev, accDev);  // only learn the floor once the door has stopped ringing
    }
  } else {
    evMicPeak = fmaxf(evMicPeak, micDev);
    evAccPeak = fmaxf(evAccPeak, accDev);
    // Each sensor is "still going" while above END_FRAC of its own peak, but only a
    // sensor that actually fired can hold the event open (otherwise ordinary
    // background sound hovering near the mic's threshold stretches a clean rap).
    if (evMicPeak > micThr() &&
        micDev > fmaxf(micThr() * RELEASE_FRAC, evMicPeak * END_FRAC)) evMicLast = now;
    if (mpuOk && evAccPeak > accThr() &&
        accDev > fmaxf(accThr() * RELEASE_FRAC, evAccPeak * END_FRAC)) evAccLast = now;
    evLastLoud = max(evMicLast, evAccLast);
    if (now - evLastLoud >= QUIET_HOLD_MS) {
      inEvent = false;
      guardMic = evMicPeak * GUARD_FRAC;
      guardAcc = evAccPeak * GUARD_FRAC;
      classifyEvent(now);
    }
  }

  // A long enough pause after the last rap closes the sequence.
  // Don't keep a finished knock waiting on an event that is already too long to be a rap.
  bool eventCouldBeRap = inEvent && now - evStart <= MAX_RAP_MS;
  if (rapCount > 0 && !eventCouldBeRap && now - lastRapAt > MAX_GAP_MS) finishSequence();
}

// ---------------- Wi-Fi / MQTT credentials (shared with Lab 5) ----------------
struct Credentials {
  String wifiName, wifiPassword, mqttHost, mqttUser, mqttPassword;
};

Credentials credentials;
Preferences preferences;
WiFiClientSecure secureClient;
PubSubClient mqtt(secureClient);  // only ever touched by networkTask

bool loadCredentials() {
  // Same namespace and keys as Lab 5, so saved Lab 5 details are reused.
  preferences.begin("iot-lab5", true);
  credentials.wifiName = preferences.getString("wifi_ssid", "");
  credentials.wifiPassword = preferences.getString("wifi_pass", "");
  credentials.mqttHost = preferences.getString("mqtt_host", "");
  credentials.mqttUser = preferences.getString("mqtt_user", "");
  credentials.mqttPassword = preferences.getString("mqtt_pass", "");
  preferences.end();
  return credentials.wifiName.length() > 0 &&
         credentials.mqttHost.length() > 0 &&
         credentials.mqttUser.length() > 0;
}

void saveCredentials() {
  preferences.begin("iot-lab5", false);
  preferences.putString("wifi_ssid", credentials.wifiName);
  preferences.putString("wifi_pass", credentials.wifiPassword);
  preferences.putString("mqtt_host", credentials.mqttHost);
  preferences.putString("mqtt_user", credentials.mqttUser);
  preferences.putString("mqtt_pass", credentials.mqttPassword);
  preferences.end();
}

void provision() {
  Serial.println("\nEnter the same details used in Lab 5.");
  do { credentials.wifiName = ask("Wi-Fi name:"); } while (credentials.wifiName.length() == 0);
  credentials.wifiPassword = ask("Wi-Fi password:");
  do { credentials.mqttHost = cleanHost(ask("MQTT host:")); } while (credentials.mqttHost.length() == 0);
  do { credentials.mqttUser = ask("MQTT username:"); } while (credentials.mqttUser.length() == 0);
  credentials.mqttPassword = ask("MQTT password:");
  saveCredentials();
  Serial.println("Saved. These details will load automatically next time.");
}

void forgetCredentials() {
  preferences.begin("iot-lab5", false);
  preferences.clear();
  preferences.end();
  Serial.println("Saved credentials erased.");
}

// ---------------- Live threshold tuning over Serial ----------------
// Separate NVS namespace, so FORGET (which wipes the Wi-Fi/MQTT details) keeps the tuning.
void loadTuning() {
  preferences.begin("knock-tune", true);
  micMinThr = preferences.getFloat("mic_thr", MIC_MIN_THR);
  accMinThr = preferences.getFloat("acc_thr", ACC_MIN_THR);
  preferences.end();
}

void saveTuning() {
  preferences.begin("knock-tune", false);
  preferences.putFloat("mic_thr", micMinThr);
  preferences.putFloat("acc_thr", accMinThr);
  preferences.end();
}

void configureMqtt();  // defined below; used by live PROVISION reconnect

void printTuning() {
  Serial.printf("Thresholds: MIC %.0f (now %.0f)  ACC %.3f g (now %.3f g)   [defaults MIC %.0f, ACC %.3f]\n",
                (float)micMinThr, micThr(), (float)accMinThr, accThr(), MIC_MIN_THR, ACC_MIN_THR);
  Serial.println("  Change: MIC <level>  ACC <g>  DEFAULTS   (higher = less sensitive; saved on the board)");
  Serial.println("  Network: type PROVISION or FORGET anytime (then Enter)");
}

void reconnectWifiWithSavedCreds() {
  if (mqtt.connected()) mqtt.disconnect();
  WiFi.disconnect(false, false);
  delay(100);
  WiFi.begin(credentials.wifiName.c_str(), credentials.wifiPassword.c_str());
  configureMqtt();
  Serial.printf("Reconnecting to Wi-Fi \"%s\"...\n", credentials.wifiName.c_str());
}

void handleTuningCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;
  int space = line.indexOf(' ');
  String cmd = space < 0 ? line : line.substring(0, space);
  float value = space < 0 ? NAN : line.substring(space + 1).toFloat();

  // Allow PROVISION / FORGET anytime — the 3 s boot window is easy to miss.
  if (cmd == "PROVISION") {
    provision();
    reconnectWifiWithSavedCreds();
    return;
  }
  if (cmd == "FORGET") {
    forgetCredentials();
    Serial.println("Type PROVISION to enter new Wi-Fi / MQTT details.");
    return;
  }

  if (cmd == "MIC" && value >= 20 && value <= 4095) {
    micMinThr = value;
  } else if (cmd == "ACC" && value >= 0.005f && value <= 2.0f) {
    accMinThr = value;
  } else if (cmd == "DEFAULTS") {
    micMinThr = MIC_MIN_THR;
    accMinThr = ACC_MIN_THR;
  } else if (cmd != "THR" && cmd != "HELP") {
    Serial.printf("Unknown or out-of-range command \"%s\".\n", line.c_str());
    Serial.println("  MIC <20-4095>  ACC <0.005-2.0>  DEFAULTS  PROVISION  FORGET");
    printTuning();
    return;
  }
  if (cmd != "THR" && cmd != "HELP") saveTuning();
  printTuning();
}

void pollTuningCommands() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleTuningCommand(buf); buf = ""; }
    else if (buf.length() < 32) buf += c;
  }
}

// ---------------- Network task (core 0) ----------------
const char* mqttStateText(int s) {
  switch (s) {
    case -4: return "CONNECTION_TIMEOUT (weak Wi-Fi, or network blocks port 8883)";
    case -3: return "CONNECTION_LOST";
    case -2: return "CONNECT_FAILED (wrong host, or network blocks port 8883)";
    case -1: return "DISCONNECTED";
    case  0: return "CONNECTED";
    case  1: return "BAD_PROTOCOL";
    case  2: return "BAD_CLIENT_ID";
    case  3: return "UNAVAILABLE (is the EMQX deployment running?)";
    case  4: return "BAD_CREDENTIALS (type PROVISION and re-enter)";
    case  5: return "UNAUTHORIZED (check EMQX Access Control)";
    default: return "unknown";
  }
}

void configureMqtt() {
  // Lab 6 / SkillsCheckB: encrypt AND verify the broker certificate (EMQX uses DigiCert).
  // Do not use setInsecure() — a fake hotspot could otherwise steal the MQTT password.
  secureClient.setCACert(DIGICERT_GLOBAL_ROOT_G2_PEM);
  mqtt.setServer(credentials.mqttHost.c_str(), MQTT_PORT);  // keeps the pointer: mqttHost must not change
  mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  mqtt.setSocketTimeout(5);
  mqtt.setBufferSize(512);
}

bool connectMqtt() {
  String clientId = "iot-" TEAM_ID "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.printf("MQTT: connecting to %s:%u as %s\n", credentials.mqttHost.c_str(), MQTT_PORT, clientId.c_str());
  // Last Will: if we vanish (unplugged, crashed, out of range) the broker
  // publishes a retained "offline" on our status topic for us.
  if (!mqtt.connect(clientId.c_str(), credentials.mqttUser.c_str(), credentials.mqttPassword.c_str(),
                    STATUS_TOPIC, 1, true, "offline")) {
    char err[128];
    int code = secureClient.lastError(err, sizeof err);
    if (code != 0) Serial.printf("TLS error %d: %s\n", code, err);
    Serial.printf("MQTT: failed, %s\n", mqttStateText(mqtt.state()));
    return false;
  }
  mqtt.publish(STATUS_TOPIC, "online", true);  // retained, so a dashboard that starts later sees it
  Serial.println("MQTT: connected, published \"online\" (retained)");
  return true;
}

void publishTelemetry() {
  static uint32_t seq = 0;
  portENTER_CRITICAL(&telemMux);
  Telemetry t = telem;
  telem.micLo = 4095; telem.micHi = 0; telem.vibPeak = 0;
  portEXIT_CRITICAL(&telemMux);

  int micLevel = t.micHi >= t.micLo ? t.micHi - t.micLo : 0;
  Vec3 a = t.accOk ? t.acc : Vec3{0, 0, 0};
  float magnitude = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);

  if (!mqtt.connected()) return;  // seq only counts messages we actually try to send
  char message[256];
  snprintf(message, sizeof(message),
           "{\"seq\":%lu,\"mic_level\":%d,\"accel_g\":%.2f,\"accel_x\":%.2f,\"accel_y\":%.2f,"
           "\"accel_z\":%.2f,\"vib_g\":%.3f,\"knocks\":%lu,\"rssi\":%d,\"uptime_s\":%lu}",
           (unsigned long)++seq, micLevel, magnitude, a.x, a.y, a.z, t.vibPeak,
           (unsigned long)knockTotal, WiFi.RSSI(), (unsigned long)(millis() / 1000));
  if (PRINT_TELEMETRY) Serial.printf("PUB %s  %s\n", TELEMETRY_TOPIC, message);
  mqtt.publish(TELEMETRY_TOPIC, message);
}

void publishKnock(const KnockEvent& ev) {
  uint32_t age = millis() - ev.atMs;
  if (age > KNOCK_MAX_AGE_MS) {
    Serial.printf("    dropped a knock from %lu s ago (network was down)\n", age / 1000);
    return;
  }
  char message[96];
  snprintf(message, sizeof(message), "{\"raps\":%u,\"total\":%lu,\"ago_ms\":%lu}",
           ev.raps, (unsigned long)knockTotal, (unsigned long)age);
  bool ok = mqtt.publish(KNOCK_TOPIC, message);
  Serial.printf("    knock %s MQTT: %s\n", ok ? "sent to" : "FAILED on", message);
}

const char* wifiStatusText(wl_status_t s) {
  switch (s) {
    case WL_NO_SSID_AVAIL:  return "network not found (wrong name, out of range, or 5 GHz only?)";
    case WL_CONNECT_FAILED: return "connection failed (wrong password?)";
    case WL_CONNECTION_LOST: return "connection lost";
    case WL_DISCONNECTED:   return "not connected yet";
    case WL_IDLE_STATUS:    return "idle";
    default:                return "unknown";
  }
}

void networkTask(void*) {
  uint32_t lastMqttTry = 0, backoffMs = 0, lastPublish = millis(), lastWifiReport = millis();
  bool wifiWasUp = false;
  for (;;) {
    wl_status_t status = WiFi.status();
    bool wifiUp = status == WL_CONNECTED;
    if (wifiUp != wifiWasUp) {
      if (wifiUp) Serial.printf("Wi-Fi connected, IP %s\n", WiFi.localIP().toString().c_str());
      else Serial.println("Wi-Fi disconnected");
      wifiWasUp = wifiUp;
    }
    if (!wifiUp && millis() - lastWifiReport >= 60000) {
      lastWifiReport = millis();
      Serial.printf("Wi-Fi: still trying \"%s\": %s (status %d). Type PROVISION (then Enter) to change it.\n",
                    credentials.wifiName.c_str(), wifiStatusText(status), (int)status);
    }
    // Reconnect with exponential backoff + jitter, so 40 boards coming back after
    // a router reboot don't all retry at the same instant.
    if (wifiUp && !mqtt.connected() && millis() - lastMqttTry >= backoffMs) {
      lastMqttTry = millis();
      if (connectMqtt()) {  // TLS handshake can block here for a second or two; fine on this core
        backoffMs = BACKOFF_START_MS;
      } else {
        backoffMs = min(max(backoffMs, BACKOFF_START_MS / 2) * 2, BACKOFF_MAX_MS) + millis() % 500;
        Serial.printf("MQTT: retrying in %lu ms\n", (unsigned long)backoffMs);
      }
    }
    mqtt.loop();

    if (mqtt.connected()) {
      KnockEvent ev;
      while (xQueueReceive(knockQueue, &ev, 0) == pdTRUE) publishKnock(ev);
    }
    if (millis() - lastPublish >= TELEMETRY_MS) {
      lastPublish = millis();
      publishTelemetry();
    }
    pollTuningCommands();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Door-knock detector ===");
  Serial.println("Type PROVISION or FORGET within 3 seconds, or press Enter.");

  String command = readLine(3000);
  command.toUpperCase();
  if (command == "FORGET") forgetCredentials();
  bool haveCredentials = loadCredentials();
  if (command == "PROVISION" || !haveCredentials) {
    provision();
  } else {
    Serial.println("Loaded saved Lab 5 Wi-Fi and MQTT details.");
  }

  knockQueue = xQueueCreate(8, sizeof(KnockEvent));

  pinMode(LED_1, OUTPUT);
  pinMode(LED_2, OUTPUT);
  digitalWrite(LED_1, LOW);
  digitalWrite(LED_2, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(MIC_ADC, ADC_11db);  // full 0-3.3 V range

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);  // fast I2C so a 1 kHz accel read fits in each sample
  mpuOk = mpuBegin();
  if (!mpuOk) {
    Serial.println("MPU-6050 not found at 0x68 (check SDA 21 / SCL 22, AD0->GND).");
    Serial.println("Falling back to mic-only detection: expect more false alarms.");
  }

  // Start Wi-Fi before calibrating so the noise floor includes any radio noise.
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(credentials.wifiName.c_str(), credentials.wifiPassword.c_str());
  Serial.printf("Connecting to Wi-Fi \"%s\" in the background...\n", credentials.wifiName.c_str());
  configureMqtt();
  xTaskCreatePinnedToCore(networkTask, "network", 10240, nullptr, 1, nullptr, 0);

  loadTuning();
  calibrate();
  Serial.println("Listening for knocks.");
  printTuning();
}

void loop() {
  static uint32_t nextSample = micros();
  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextSample) < 0) return;
  nextSample += SAMPLE_US;
  if ((int32_t)(nowUs - nextSample) > 10 * (int32_t)SAMPLE_US) nextSample = nowUs;  // fell behind

  uint32_t now = millis();
  float micDev, accDev;
  readDeviations(micDev, accDev);
  processSample(micDev, accDev, now);

  if (led1On && (int32_t)(now - led1OffAt) >= 0) { digitalWrite(LED_1, LOW); led1On = false; }
  if (led2On && (int32_t)(now - led2OffAt) >= 0) { digitalWrite(LED_2, LOW); led2On = false; }

  static uint32_t lastBlipReport = now;
  if (now - lastBlipReport >= BLIP_REPORT_MS) {
    if (blipCount > 0) {
      Serial.printf("(ignored %lu sound-only events in the last %lus, loudest mic %.0f/%.0f)\n",
                    blipCount, BLIP_REPORT_MS / 1000, blipPeak, micThr());
    }
    blipCount = 0;
    blipPeak = 0;
    lastBlipReport = now;
  }
}
