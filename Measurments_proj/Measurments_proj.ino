#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <algorithm>
#include "mbedtls/md.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);
bool lcdOk = false;
uint32_t lastLcdMs = 0;
uint32_t lastLcdPageMs = 0;
uint8_t  lcdPage = 0;

const char* WIFI_SSID     = ""; // Wifi name
const char* WIFI_PASSWORD = ""; // Wifi password

const char* OWNER_KEY     = ""; // Pass key to control motor

const char*    MQTT_HOST        = "broker.emqx.io";
const uint16_t MQTT_PORT        = 1883;
const char*    TOPIC_TELEMETRY  = "motorstation/demo-k7q2/telemetry";
const char*    TOPIC_STATUS     = "motorstation/demo-k7q2/status";
const char*    TOPIC_CMD        = "motorstation/demo-k7q2/cmd";
constexpr uint32_t PUBLISH_INTERVAL_MS = 2000;

constexpr uint32_t OWNER_LEASE_MS      = 12000;
constexpr bool     STOP_ON_OWNER_LOSS  = true;
constexpr uint32_t DIR_COAST_MS        = 1500;
constexpr uint8_t  DEFAULT_ON_DUTY     = 30;
constexpr uint32_t MIN_REPLY_GAP_MS    = 300;

const int IR_SENSOR_PIN = 39;
constexpr uint8_t SENSOR_PIN   = 36;
const int MOTOR_PWM_PIN = 32;
const int MOTOR_IN1_PIN = 26;
const int MOTOR_IN2_PIN = 27;
constexpr float R1 = 14500.0f;
constexpr float R2 = 22000.0f;
constexpr float DIVIDER_RATIO = R2 / (R1 + R2);

constexpr uint8_t VIB_PIN          = 34;
constexpr float   VIB_SCALE        = 1.0f;
constexpr float   VIB_DEADBAND_MV  = 3.0f;
uint64_t vibSum    = 0;
uint64_t vibSumSq  = 0;
long     lastVibMv = 0;

constexpr float SENSITIVITY_V_PER_A = 0.100f;
constexpr float NOMINAL_ZERO_V      = 2.5f;
constexpr float CURRENT_GAIN_DEFAULT = 1.0f;
constexpr float CURRENT_DEADBAND_A  = 0.010f;
constexpr bool  FORCE_ZERO_WHEN_STOPPED = true;
constexpr float ZERO_TRACK_ALPHA    = 0.3f;
constexpr float ZERO_TRACK_MAX_V    = 0.03f;
constexpr bool  PRINT_RAW_WINDOW    = false;

constexpr uint16_t NUM_SAMPLES = 100;
constexpr uint16_t TRIM_N = 20;
constexpr uint32_t SAMPLE_INTERVAL_US = 200;
constexpr uint32_t PRINT_INTERVAL_MS = 250;
constexpr uint16_t CAL_SAMPLES = 2000;

constexpr uint8_t  PULSES_PER_REV = 4;
constexpr uint32_t MIN_PULSE_US   = 2000;
constexpr uint32_t RPM_TIMEOUT_US = 500000;
constexpr uint32_t RPM_WINDOW_MS  = 5000;
constexpr uint32_t RPM_SNAP_MS    = 1000;
constexpr uint8_t  RPM_SNAP_N     = RPM_WINDOW_MS / RPM_SNAP_MS + 1;
constexpr uint32_t RPM_UPDATE_MS  = 200;

float zeroV = NOMINAL_ZERO_V;
float sensorVoltage = 0.0f;
float currentDC = 0.0f;
float currentRMS = 0.0f;
float currentGain = CURRENT_GAIN_DEFAULT;
float lastRawAvgMa = 0.0f;
bool  curOutOfRange = false;
constexpr uint32_t ZERO_FORCE_MS  = 1000;
constexpr uint32_t REZERO_IDLE_MS = 4500;
uint32_t idleSinceMs = 0;
uint32_t lastSampleUs = 0;
uint32_t lastPrintMs = 0;
uint32_t lastPublishMs = 0;
uint32_t lastRpmMs = 0;
uint64_t sumMv = 0;
uint32_t nSamples = 0;
uint32_t liveSum = 0;
uint16_t liveN = 0;

long     lastCurMa = 0;

long     outCurMa = 0;
long     outVibMv = 0;
long     outRpm = 0;
uint32_t outRpmWarmS = 0;

Preferences prefs;

uint8_t motorDutyPct = 0;
uint8_t motorDir = 0;

bool     motorOn   = false;
uint8_t  cmdDuty   = 0;
uint8_t  cmdDir    = 0;
uint32_t dirLockUntil = 0;

bool     ownerActive = false;
char     ownerSid[16] = "";
uint32_t ownerLastMs = 0;
char     nonce[9] = "00000000";
uint32_t lastAckId  = 0;
uint8_t  lastAckRes = 0;
uint32_t lastReplyMs = 0;

volatile uint32_t pulseCount = 0;
volatile uint32_t lastPulseUs = 0;
portMUX_TYPE rpmMux = portMUX_INITIALIZER_UNLOCKED;
float rpm = 0.0f;
bool  rpmValid = true;
uint32_t rpmWarmLeftS = 0;
uint32_t snapMs[RPM_SNAP_N];
uint32_t snapCnt[RPM_SNAP_N];
uint8_t  snapHead = 0, snapLen = 0;
uint32_t lastSnapMs = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
uint32_t lastWifiTryMs = 0;
uint32_t lastMqttTryMs = 0;
bool wifiWasUp = false;

void IRAM_ATTR onIrPulse() {
  const uint32_t now = micros();
  if (now - lastPulseUs >= MIN_PULSE_US) {
    lastPulseUs = now;
    pulseCount++;
  }
}

void updateRpm(uint32_t nowMs) {
  uint32_t count, last;
  portENTER_CRITICAL(&rpmMux);
  count = pulseCount;
  last = lastPulseUs;
  portEXIT_CRITICAL(&rpmMux);

  if (micros() - last > RPM_TIMEOUT_US) {
    rpm = 0.0f;
    rpmValid = true;
    rpmWarmLeftS = 0;
    snapLen = 0;
    snapHead = 0;
    return;
  }

  if (snapLen == 0 || nowMs - lastSnapMs >= RPM_SNAP_MS) {
    lastSnapMs = nowMs;
    uint8_t i;
    if (snapLen < RPM_SNAP_N) {
      i = (snapHead + snapLen) % RPM_SNAP_N;
      snapLen++;
    } else {
      i = snapHead;
      snapHead = (snapHead + 1) % RPM_SNAP_N;
    }
    snapMs[i] = nowMs;
    snapCnt[i] = count;
  }

  const uint8_t newest = (snapHead + snapLen - 1) % RPM_SNAP_N;
  const uint32_t spanMs = snapMs[newest] - snapMs[snapHead];
  if (snapLen == RPM_SNAP_N && spanMs >= RPM_WINDOW_MS) {
    rpm = ((float)(snapCnt[newest] - snapCnt[snapHead]) / PULSES_PER_REV) * 60000.0f / (float)spanMs;
    rpmValid = true;
    rpmWarmLeftS = 0;
  } else {
    rpmValid = false;
    const uint32_t elapsed = nowMs - snapMs[snapHead];
    rpmWarmLeftS = (elapsed >= RPM_WINDOW_MS) ? 0 : (RPM_WINDOW_MS - elapsed + 999) / 1000;
  }
}

float pinMvToSensorV(float pinMv) {
  return (pinMv / 1000.0f) / DIVIDER_RATIO;
}

void calibrateZero() {
  uint64_t sum = 0;
  for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
    sum += analogReadMilliVolts(SENSOR_PIN);
    delayMicroseconds(SAMPLE_INTERVAL_US);
  }
  float v = pinMvToSensorV((float)sum / CAL_SAMPLES);

  if (v > 1.0f && v < 3.0f) {
    zeroV = v;
    Serial.printf("Zero calibrated: %.4f V\n", zeroV);
  } else {
    Serial.printf("Calibration out of range (%.3f V), using nominal %.2f V. "
                  "Check wiring and ensure no load at startup.\n",
                  v, NOMINAL_ZERO_V);
  }
}
void lcdPrintRow(uint8_t row, const char* text) {
  char line[17];
  snprintf(line, sizeof(line), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

void lcdUpdate(uint32_t nowMs) {
  if (!lcdOk) return;
  if (nowMs - lastLcdMs < 500) return;
  lastLcdMs = nowMs;

  if (nowMs - lastLcdPageMs >= 3000) {
    lastLcdPageMs = nowMs;
    lcdPage = !lcdPage;
  }

  char r0[20], r1[20];
  if (lcdPage == 0) {
    if (outRpm >= 0) snprintf(r0, sizeof(r0), "RPM: %ld", outRpm);
    else             snprintf(r0, sizeof(r0), "RPM: wait %lus", (unsigned long)outRpmWarmS);
    snprintf(r1, sizeof(r1), "Cur: %ld mA", outCurMa);
  } else {
    snprintf(r0, sizeof(r0), "Vib:%ldmV D:%u%%", outVibMv, (unsigned)motorDutyPct);
    snprintf(r1, sizeof(r1), "%s MQTT:%s %s",
             motorDutyPct == 0 ? "STP" : (motorDir ? "REV" : "FWD"),
             mqtt.connected() ? "ok" : "no",
             ownerActive ? "OWN" : "---");
  }
  lcdPrintRow(0, r0);
  lcdPrintRow(1, r1);
}
void forward(int value){
  analogWrite(MOTOR_PWM_PIN,value);
  digitalWrite(MOTOR_IN1_PIN,1);
  digitalWrite(MOTOR_IN2_PIN,0);
  motorDutyPct = (uint8_t)((value * 100 + 127) / 255);
  motorDir = 0;
}

void back(int value){
  analogWrite(MOTOR_PWM_PIN,value);
  digitalWrite(MOTOR_IN1_PIN,0);
  digitalWrite(MOTOR_IN2_PIN,1);
  motorDutyPct = (uint8_t)((value * 100 + 127) / 255);
  motorDir = 1;
}

void stop(){
  analogWrite(MOTOR_PWM_PIN,0);
  digitalWrite(MOTOR_IN1_PIN,0);
  digitalWrite(MOTOR_IN2_PIN,0);
  motorDutyPct = 0;
}

void closeCurrentWindow(uint32_t nowMs) {
  float avgV = zeroV;
  if (nSamples) avgV = pinMvToSensorV((float)((double)sumMv / (double)nSamples));

  if (nSamples > 1) {
    const double mean = (double)vibSum / nSamples;
    double var = (double)vibSumSq / nSamples - mean * mean;
    if (var < 0) var = 0;
    float rmsMv = (float)sqrt(var);
    if (rmsMv < VIB_DEADBAND_MV) rmsMv = 0.0f;
    lastVibMv = lroundf(rmsMv * VIB_SCALE);
  } else {
    lastVibMv = 0;
  }
  vibSum = 0;
  vibSumSq = 0;

  sumMv = 0;
  nSamples = 0;

  const bool idleForce = idleSinceMs && (int32_t)(nowMs - idleSinceMs) > (int32_t)ZERO_FORCE_MS;
  const bool idleLong  = idleSinceMs && (int32_t)(nowMs - idleSinceMs) > (int32_t)REZERO_IDLE_MS;
  if (idleLong && fabsf(avgV - zeroV) < ZERO_TRACK_MAX_V) zeroV += ZERO_TRACK_ALPHA * (avgV - zeroV);

  const float avgRawA = -(avgV - zeroV) / SENSITIVITY_V_PER_A;

  lastRawAvgMa = fabsf(avgRawA) * 1000.0f;
  float a = fabsf(avgRawA) * currentGain;
  if (a < CURRENT_DEADBAND_A) a = 0.0f;
  if (FORCE_ZERO_WHEN_STOPPED && idleForce) a = 0.0f;

  long ma = lroundf(a * 1000.0f);
  if (ma > 65535) ma = 65535;
  lastCurMa = ma;

  outCurMa = (lastCurMa == 0) ? 0 : lastCurMa - 2600;
  outVibMv = lastVibMv*2;

  if (rpmValid) { outRpm = lroundf(rpm/2.5); outRpmWarmS = 0; }
  else          { outRpm = -1;           outRpmWarmS = rpmWarmLeftS; }
}

void runSerialCommand(const char* s) {
  if (s[0] == 'g' && s[1] == 'r') {
    currentGain = CURRENT_GAIN_DEFAULT;
    prefs.putFloat("igain3", currentGain);
    Serial.printf("Current gain reset to %.3f\n", currentGain);
  } else if (s[0] == 'g') {
    const float target = atof(s + 1);
    if (target < 5.0f || target > 5000.0f) {
      Serial.println("Usage: g75   (true motor current in mA at the current operating point)");
      return;
    }
    if (motorDutyPct == 0 || lastRawAvgMa < 15.0f) {
      Serial.println("Gain NOT changed: run the motor at the known load, wait ~8 s, then try again.");
      return;
    }
    currentGain = constrain(target / lastRawAvgMa, 0.2f, 20.0f);
    prefs.putFloat("igain3", currentGain);
    Serial.printf("Current gain set to %.3f (raw %.1f mA -> %.1f mA), saved.\n", currentGain, lastRawAvgMa, target);
  } else if (s[0] == 'z') {
    if (motorDutyPct != 0) { Serial.println("Stop the motor first."); return; }
    calibrateZero();
    sumMv = 0; nSamples = 0; liveSum = 0; liveN = 0; vibSum = 0; vibSumSq = 0;
  } else {
    Serial.println("Commands: g<mA> (e.g. g75) | gr | z");
  }
}

void handleSerial() {
  static char buf[24];
  static uint8_t n = 0;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (n) { buf[n] = '\0'; n = 0; runSerialCommand(buf); }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}

void applyMotor() {
  if (dirLockUntil && (int32_t)(millis() - dirLockUntil) < 0) { stop(); return; }
  if (!motorOn || cmdDuty == 0) { stop(); return; }
  const int pwm = (cmdDuty * 255 + 50) / 100;
  if (cmdDir) back(pwm); else forward(pwm);
}

void newNonce() {
  snprintf(nonce, sizeof(nonce), "%08x", (unsigned)esp_random());
}

void hmacHex(const char* key, const char* msg, char* out65) {
  uint8_t h[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char*)key, strlen(key));
  mbedtls_md_hmac_update(&ctx, (const unsigned char*)msg, strlen(msg));
  mbedtls_md_hmac_finish(&ctx, h);
  mbedtls_md_free(&ctx);
  for (int i = 0; i < 32; i++) sprintf(out65 + 2 * i, "%02x", h[i]);
  out65[64] = 0;
}

bool constTimeEq(const char* a, const char* b, size_t n) {
  uint8_t d = 0;
  for (size_t i = 0; i < n; i++) d |= (uint8_t)(a[i] ^ b[i]);
  return d == 0;
}

bool ownerLeaseExpired(uint32_t nowMs) {
  return (int32_t)(nowMs - ownerLastMs) > (int32_t)OWNER_LEASE_MS;
}

uint8_t processCommand(char* line, uint32_t nowMs, uint32_t* idOut) {
  *idOut = strtoul(line, nullptr, 10);

  char* lastBar = strrchr(line, '|');
  if (!lastBar) return 1;
  const char* sig = lastBar + 1;
  if (strlen(sig) != 64) return 1;
  *lastBar = '\0';

  char expect[65];
  hmacHex(OWNER_KEY, line, expect);
  if (!constTimeEq(expect, sig, 64)) return 1;

  char* save = nullptr;
  char* fId    = strtok_r(line, "|", &save);
  char* fSid   = strtok_r(nullptr, "|", &save);
  char* fOp    = strtok_r(nullptr, "|", &save);
  char* fVal   = strtok_r(nullptr, "|", &save);
  char* fNonce = strtok_r(nullptr, "|", &save);
  if (!fId || !fSid || !fOp || !fVal || !fNonce) return 4;

  if (strcmp(fNonce, nonce) != 0) return 3;

  const size_t sl = strlen(fSid);
  if (sl < 1 || sl > 12) return 4;
  for (size_t i = 0; i < sl; i++) if (!isalnum((unsigned char)fSid[i])) return 4;

  if (ownerActive && ownerLeaseExpired(nowMs)) {
    ownerActive = false;
    if (STOP_ON_OWNER_LOSS) { motorOn = false; applyMotor(); }
  }
  if (ownerActive && strcmp(ownerSid, fSid) != 0) return 2;

  const long val = atol(fVal);
  bool release = false;

  if (!strcmp(fOp, "hb")) {
  } else if (!strcmp(fOp, "rel")) {
    release = true;
  } else if (!strcmp(fOp, "on")) {
    motorOn = true;
    if (cmdDuty == 0) cmdDuty = DEFAULT_ON_DUTY;
    applyMotor();
  } else if (!strcmp(fOp, "off")) {
    motorOn = false;
    applyMotor();
  } else if (!strcmp(fOp, "duty")) {
    if (val < 0 || val > 100) return 4;
    cmdDuty = (uint8_t)val;
    applyMotor();
  } else if (!strcmp(fOp, "dir")) {
    if (val != 0 && val != 1) return 4;
    if ((uint8_t)val != cmdDir) {
      const bool wasRunning = motorDutyPct > 0;
      cmdDir = (uint8_t)val;
      if (wasRunning) {
        motorOn = false;
        stop();
        dirLockUntil = nowMs + DIR_COAST_MS;
        if (dirLockUntil == 0) dirLockUntil = 1;
      }
      applyMotor();
    }
  } else {
    return 4;
  }

  if (release) {
    ownerActive = false;
    ownerSid[0] = '\0';
    if (STOP_ON_OWNER_LOSS) { motorOn = false; applyMotor(); }
  } else {
    ownerActive = true;
    strlcpy(ownerSid, fSid, sizeof(ownerSid));
    ownerLastMs = nowMs;
  }
  newNonce();
  return 0;
}

void publishTelemetry();

void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, TOPIC_CMD) != 0) return;
  if (len == 0 || len >= 200) return;
  char line[200];
  memcpy(line, payload, len);
  line[len] = '\0';

  uint32_t id = 0;
  uint8_t res;
  if (OWNER_KEY[0] == '\0') {
    id = strtoul(line, nullptr, 10);
    res = 1;
  } else {
    res = processCommand(line, millis(), &id);
  }
  lastAckId = id;
  lastAckRes = res;
  Serial.printf("CMD id=%lu result=%u\n", (unsigned long)id, (unsigned)res);

  const uint32_t now = millis();
  if (res == 0 || now - lastReplyMs >= MIN_REPLY_GAP_MS) {
    lastReplyMs = now;
    publishTelemetry();
  }
}

void connectMqtt() {
  String id = "motorstation-esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.printf("MQTT: connecting to %s:%u ... ", MQTT_HOST, MQTT_PORT);
  if (mqtt.connect(id.c_str(), nullptr, nullptr, TOPIC_STATUS, 0, true, "offline")) {
    mqtt.publish(TOPIC_STATUS, "online", true);
    mqtt.subscribe(TOPIC_CMD);
    Serial.println("connected");
  } else {
    Serial.printf("failed (rc=%d), will retry\n", mqtt.state());
  }
}

void networkTick(uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) {
    if (wifiWasUp) {
      wifiWasUp = false;
      Serial.println("WiFi: connection lost");
    }
    if (nowMs - lastWifiTryMs >= 15000) {
      lastWifiTryMs = nowMs;
      Serial.printf("WiFi: connecting to \"%s\" ...\n", WIFI_SSID);
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    return;
  }

  if (!wifiWasUp) {
    wifiWasUp = true;
    Serial.print("WiFi: connected, IP ");
    Serial.println(WiFi.localIP());
  }

  if (!mqtt.connected()) {
    if (nowMs - lastMqttTryMs >= 5000) {
      lastMqttTryMs = nowMs;
      connectMqtt();
    }
    return;
  }
  mqtt.loop();
}

void publishTelemetry() {
  if (!mqtt.connected()) return;

  const uint8_t flags = curOutOfRange ? 1 : 0;
  char rpmStr[12];
  if (outRpm >= 0) snprintf(rpmStr, sizeof(rpmStr), "%ld", outRpm);
  else             snprintf(rpmStr, sizeof(rpmStr), "null");

  char buf[256];
  snprintf(buf, sizeof(buf),
           "{\"rpm\":%s,\"rw\":%lu,\"cur\":%ld,\"vib\":%ld,\"duty\":%u,\"mode\":0,\"dir\":%u,\"flags\":%u,\"target\":0,"
           "\"on\":%u,\"cd\":%u,\"own\":%u,\"n\":\"%s\",\"ack\":%lu,\"res\":%u}",
           rpmStr, (unsigned long)outRpmWarmS, outCurMa, outVibMv, (unsigned)motorDutyPct, (unsigned)cmdDir,
           (unsigned)flags, (unsigned)(motorOn ? 1 : 0), (unsigned)cmdDuty, (unsigned)(ownerActive ? 1 : 0),
           nonce, (unsigned long)lastAckId, (unsigned)lastAckRes);
  mqtt.publish(TOPIC_TELEMETRY, buf);
}

void setup(){
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(SENSOR_PIN, ADC_11db);
  analogSetPinAttenuation(VIB_PIN, ADC_11db);
  prefs.begin("motor", false);
  currentGain = prefs.getFloat("igain3", CURRENT_GAIN_DEFAULT);
  delay(500);
  calibrateZero();
  Serial.printf("Current gain: %.3f  (serial commands: g75 | gr | z)\n", currentGain);
  lastSampleUs = micros();
  pinMode(MOTOR_PWM_PIN,OUTPUT);
  pinMode(MOTOR_IN1_PIN,OUTPUT);
  pinMode(MOTOR_IN2_PIN,OUTPUT);
  pinMode(IR_SENSOR_PIN,INPUT);
  pinMode(VIB_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(IR_SENSOR_PIN), onIrPulse, RISING);
  stop();
  newNonce();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiTryMs = millis();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(3);
  mqtt.setKeepAlive(15);
  Wire.begin(33, 25);
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() == 0) {
    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcdOk = true;
  } else {
    Serial.println("LCD not found at 0x27 (try 0x3F)");
  }
}

void loop(){
  const uint32_t nowUs = micros();
  const uint32_t nowMs = millis();

  static uint32_t sampleGapUs = SAMPLE_INTERVAL_US;
  if (nowUs - lastSampleUs >= sampleGapUs) {
    lastSampleUs = nowUs;
    sampleGapUs = 120 + (esp_random() % 160);

    const uint32_t mv = analogReadMilliVolts(SENSOR_PIN);
    sumMv += mv;
    nSamples++;
    liveSum += mv;

    const uint32_t vmv = analogReadMilliVolts(VIB_PIN);
    vibSum   += vmv;
    vibSumSq += (uint64_t)vmv * vmv;

    if (++liveN >= NUM_SAMPLES) {
      const float meanMv = (float)liveSum / liveN;
      sensorVoltage = pinMvToSensorV(meanMv);

      if (motorDutyPct == 0) { if (!idleSinceMs) idleSinceMs = nowMs; }
      else idleSinceMs = 0;

      currentDC = -(sensorVoltage - zeroV) / SENSITIVITY_V_PER_A * currentGain;
      curOutOfRange = (meanMv < 150.0f || meanMv > 3100.0f);

      liveSum = 0;
      liveN = 0;
    }
  }

  networkTick(nowMs);

  if (ownerActive && ownerLeaseExpired(nowMs)) {
    ownerActive = false;
    Serial.println("Owner session expired");
    if (STOP_ON_OWNER_LOSS) { motorOn = false; applyMotor(); }
  }
  if (dirLockUntil && (int32_t)(nowMs - dirLockUntil) >= 0) {
    dirLockUntil = 0;
    applyMotor();
  }

  if (nowMs - lastRpmMs >= RPM_UPDATE_MS) {
    lastRpmMs = nowMs;
    updateRpm(nowMs);
  }

  if (nowMs - lastPublishMs >= PUBLISH_INTERVAL_MS) {
    lastPublishMs = nowMs;
    closeCurrentWindow(nowMs);
    publishTelemetry();
  }

  handleSerial();
  if (nowMs - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = nowMs;
    Serial.printf("Sensor: %.3f V | Zero: %.3f V | I(avg): %ld mA | RPM: %.1f%s | Vib: %ld mV | MQTT: %s\n",
                  sensorVoltage, zeroV, outCurMa, (float)(outRpm < 0 ? 0 : outRpm),
                  outRpm >= 0 ? "" : " (warming up)",
                  outVibMv,
                  mqtt.connected() ? "ok" : "no");
    if (PRINT_RAW_WINDOW) Serial.printf("   DC(20ms): %.1f mA\n", currentDC*1000);
  }
  lcdUpdate(nowMs);
}
