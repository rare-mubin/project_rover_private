/*
  uno_sensors.ino  -  Arduino UNO R4 WiFi sensor board for the rover

    4x HC-SR04 ultrasonic   - low obstacles below the LiDAR plane
    BME280                  - temperature, humidity, pressure (Qwiic port)
    MQ-135                  - smoke / air quality, relative to a clean-air baseline
    2x servo (pan-tilt)     - aims the IR camera

  Sends everything to the Jetson over USB serial. No extra libraries to
  install: Wire, Servo and EEPROM come with the Arduino IDE.

  Arduino IDE: board "Arduino UNO R4 WiFi". Serial Monitor: 115200 baud,
  line ending "Newline".

  ---------------------------------------------------------------------------
  WIRING

  HC-SR04 (5-10 cm above the floor)   Trig  Echo   power
    front                             D2    D3     LM2596 5 V + GND
    right                             D4    D5     LM2596 5 V + GND
    back                              D6    D7     LM2596 5 V + GND
    left                              D8    D12    LM2596 5 V + GND

  BME280 (GY-BME280, 3.3 V only)  -> VCC to 3.3 V (never 5 V), GND to GND, and
                                     SDA/SCL to EITHER the Qwiic connector OR the
                                     SDA/SCL header pins (= A4/A5); both are tried,
                                     address 0x76 or 0x77 found automatically
  MQ-135 module   VCC -> LM2596 5 V, GND -> GND, AO -> A0  (DO not used)
  Pan servo       signal -> D9,  red -> LM2596 5 V, brown -> GND
  Tilt servo      signal -> D10, red -> LM2596 5 V, brown -> GND

  - LM2596 set to 5.0 V; LM2596 GND -> Arduino GND (shared ground).
  - Arduino powered from the Jetson USB cable.
  - The MQ-135 heater draws ~150 mA and servos spike when moving: never
    power them from the Arduino's 5 V pin.

  ---------------------------------------------------------------------------
  OUTPUT LINES (while streaming)

    U,<ms>,<front>,<right>,<back>,<left>
        ultrasonic distances in cm, -1 = nothing in range; about 7 per second
    A,<ms>,<temp C>,<humidity %>,<pressure hPa>,<mq volts>,<air index>,<state>
        once per second; -1 = not available
        air index = how much the MQ-135 reading has risen above the clean-air
        baseline: 1.0 = same as baseline, higher = more smoke/gas
        state: W = warming up, B = measuring baseline, R = ready
    ALERT air index <x>   /   CLEAR air index <x>
        sent when the air index crosses the alarm level

  COMMANDS
    u                 ultrasonic distances in words
    env               temperature, humidity, pressure and MQ-135 in words
    stream hz         U-line rate (0 = stop all streaming, default 10)
    temp c | auto     air temperature for the ultrasonic speed of sound
                      (auto = from the BME280, default)
    max cm            longest ultrasonic distance reported (default 300)
    base              re-measure the MQ-135 clean-air baseline (20 s, clean air!)
    alarm x           air index that triggers ALERT (default 2.0)
    pan deg / tilt deg   aim the camera (0-180)
    look pan tilt     both at once
    center            pan and tilt to the middle of their limits
    plim a b / tlim a b  pan / tilt limits in degrees
    sspeed d          servo speed in deg/s (default 120)
    save              store baseline, limits and settings
    s / h             status / help
*/

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <math.h>

// ================================================================ pins
#define NS 4
struct Sonar { uint8_t trig, echo; const char *name; };
static const Sonar SONAR[NS] = {
  {2, 3,  "front"},
  {4, 5,  "right"},
  {6, 7,  "back"},
  {8, 12, "left"},
};
const uint8_t MQ_PIN   = A0;
const uint8_t PAN_PIN  = 9;
const uint8_t TILT_PIN = 10;
TwoWire *bmeBus = &Wire1;     // set by bmeBegin(): Qwiic (Wire1) or SDA/SCL = A4/A5 (Wire)

// ================================================================ saved settings
struct Settings {
  uint32_t magic;
  float r0;                    // MQ-135 clean-air resistance (in load-resistor units)
  int   panMin, panMax, tiltMin, tiltMax;
  float servoSpeed;            // deg/s
  float alarm;                 // air index for ALERT
};
const uint32_t MAGIC = 0x55A10003;      // changed: old saved settings are replaced by the defaults below
Settings cfg;

void setDefaults() {
  cfg.magic = MAGIC;
  cfg.r0 = 0;                  // 0 = measure it after warm-up
  cfg.panMin = 30;  cfg.panMax = 150;
  cfg.tiltMin = 60; cfg.tiltMax = 130;   // keeps the camera off the chassis; adjust with tlim
  cfg.servoSpeed = 120;
  cfg.alarm = 2.0f;
}

void loadCfg() {
  EEPROM.get(0, cfg);
  if (cfg.magic != MAGIC) setDefaults();
}

void saveCfg() {
  EEPROM.put(0, cfg);
  Serial.println("OK: settings saved");
}

// ================================================================ ultrasonic
const unsigned long ECHO_TIMEOUT_US = 25000;   // about 4.3 m round trip
const unsigned long GAP_MS = 10;               // quiet time between pings
const float MIN_CM = 2.0f;
const float NO_ECHO = 9999.0f;

float airTempC = 30.0f;
bool  tempAuto = true;
float maxCm = 300.0f;
float hist[NS][3];
uint8_t hpos[NS];
float dist[NS];
uint8_t nextSonar = 0;
unsigned long lastPingMs = 0;

float soundCmPerUs() { return (331.3f + 0.606f * airTempC) / 10000.0f; }

float pingCm(int i) {
  const Sonar &s = SONAR[i];
  unsigned long t0 = millis();
  while (digitalRead(s.echo) == HIGH) {          // clone stuck after a missed echo
    if (millis() - t0 > 30) return NO_ECHO;
  }
  digitalWrite(s.trig, LOW);  delayMicroseconds(2);
  digitalWrite(s.trig, HIGH); delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  unsigned long us = pulseIn(s.echo, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return NO_ECHO;
  float cm = us * soundCmPerUs() / 2.0f;
  if (cm < MIN_CM || cm > maxCm) return NO_ECHO;
  return cm;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

// one sensor per call, so the servos and serial stay responsive
void sonarUpdate() {
  if (millis() - lastPingMs < GAP_MS) return;
  int i = nextSonar;
  hist[i][hpos[i]] = pingCm(i);
  hpos[i] = (hpos[i] + 1) % 3;
  float m = median3(hist[i][0], hist[i][1], hist[i][2]);
  dist[i] = (m >= NO_ECHO) ? -1.0f : m;
  nextSonar = (nextSonar + 1) % NS;
  lastPingMs = millis();
}

// ================================================================ BME280 (raw I2C, Bosch formulas)
uint8_t bmeAddr = 0;
bool bmeOk = false, bmeHasHum = false;
uint16_t dT1, dP1; int16_t dT2, dT3, dP2, dP3, dP4, dP5, dP6, dP7, dP8, dP9;
uint8_t dH1, dH3; int16_t dH2, dH4, dH5; int8_t dH6;
float envT = -1, envH = -1, envP = -1;
unsigned long lastEnvMs = 0;

bool bmeWrite(uint8_t reg, uint8_t val) {
  bmeBus->beginTransmission(bmeAddr);
  bmeBus->write(reg); bmeBus->write(val);
  return bmeBus->endTransmission() == 0;
}

bool bmeRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  bmeBus->beginTransmission(bmeAddr);
  bmeBus->write(reg);
  if (bmeBus->endTransmission(false) != 0) return false;
  if (bmeBus->requestFrom(bmeAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = bmeBus->read();
  return true;
}

const char *bmeBusName = "";

bool bmeBegin() {
  TwoWire *buses[2] = {&Wire1, &Wire};             // Qwiic first, then SDA/SCL (A4/A5)
  const char *names[2] = {"Qwiic", "SDA/SCL (A4/A5)"};
  const uint8_t addrs[2] = {0x76, 0x77};
  for (int bi = 0; bi < 2; bi++) {
   bmeBus = buses[bi];
   bmeBus->begin();
   for (uint8_t a : addrs) {
    bmeAddr = a;
    uint8_t id = 0;
    if (!bmeRead(0xD0, &id, 1)) continue;
    if (id != 0x60 && id != 0x58) continue;   // 0x60 = BME280, 0x58 = BMP280 (no humidity)
    bmeBusName = names[bi];
    bmeHasHum = (id == 0x60);

    uint8_t c[26];
    if (!bmeRead(0x88, c, 26)) return false;
    dT1 = c[0] | (c[1] << 8);  dT2 = c[2] | (c[3] << 8);  dT3 = c[4] | (c[5] << 8);
    dP1 = c[6] | (c[7] << 8);  dP2 = c[8] | (c[9] << 8);  dP3 = c[10] | (c[11] << 8);
    dP4 = c[12] | (c[13] << 8); dP5 = c[14] | (c[15] << 8); dP6 = c[16] | (c[17] << 8);
    dP7 = c[18] | (c[19] << 8); dP8 = c[20] | (c[21] << 8); dP9 = c[22] | (c[23] << 8);
    dH1 = c[25];
    if (bmeHasHum) {
      uint8_t h[7];
      if (!bmeRead(0xE1, h, 7)) return false;
      dH2 = h[0] | (h[1] << 8);
      dH3 = h[2];
      dH4 = (int16_t)((int8_t)h[3] * 16) | (h[4] & 0x0F);
      dH5 = (int16_t)((int8_t)h[5] * 16) | (h[4] >> 4);
      dH6 = (int8_t)h[6];
      bmeWrite(0xF2, 0x01);           // humidity oversampling x1 (before ctrl_meas)
    }
    bmeWrite(0xF5, 0xA0);             // 1 s standby, no filter
    bmeWrite(0xF4, 0x27);             // temp x1, pressure x1, normal mode
    return true;
   }
  }
  bmeAddr = 0;
  return false;
}

void bmeUpdate() {
  uint8_t b[8];
  if (!bmeRead(0xF7, b, bmeHasHum ? 8 : 6)) return;
  int32_t adcP = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | (b[2] >> 4);
  int32_t adcT = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | (b[5] >> 4);

  int32_t v1 = ((((adcT >> 3) - ((int32_t)dT1 << 1))) * (int32_t)dT2) >> 11;
  int32_t v2 = (((((adcT >> 4) - (int32_t)dT1) * ((adcT >> 4) - (int32_t)dT1)) >> 12) * (int32_t)dT3) >> 14;
  int32_t tFine = v1 + v2;
  envT = ((tFine * 5 + 128) >> 8) / 100.0f;

  int64_t p1 = (int64_t)tFine - 128000;
  int64_t p2 = p1 * p1 * (int64_t)dP6;
  p2 = p2 + ((p1 * (int64_t)dP5) << 17);
  p2 = p2 + (((int64_t)dP4) << 35);
  p1 = ((p1 * p1 * (int64_t)dP3) >> 8) + ((p1 * (int64_t)dP2) << 12);
  p1 = ((((int64_t)1) << 47) + p1) * ((int64_t)dP1) >> 33;
  if (p1 != 0) {
    int64_t p = 1048576 - adcP;
    p = (((p << 31) - p2) * 3125) / p1;
    p1 = (((int64_t)dP9) * (p >> 13) * (p >> 13)) >> 25;
    p2 = (((int64_t)dP8) * p) >> 19;
    p = ((p + p1 + p2) >> 8) + (((int64_t)dP7) << 4);
    envP = (p / 256.0f) / 100.0f;                 // hPa
  }

  if (bmeHasHum) {
    int32_t adcH = ((int32_t)b[6] << 8) | b[7];
    int32_t x = tFine - 76800;
    x = (((((adcH << 14) - (((int32_t)dH4) << 20) - (((int32_t)dH5) * x)) + 16384) >> 15) *
         (((((((x * (int32_t)dH6) >> 10) * (((x * (int32_t)dH3) >> 11) + 32768)) >> 10) + 2097152) *
           (int32_t)dH2 + 8192) >> 14));
    x = x - (((((x >> 15) * (x >> 15)) >> 7) * (int32_t)dH1) >> 4);
    x = x < 0 ? 0 : x;
    x = x > 419430400 ? 419430400 : x;
    envH = (x >> 12) / 1024.0f;
  }
}

// ================================================================ MQ-135
const float VC = 5.0f;                         // module supply (LM2596)
const unsigned long WARMUP_MS = 120000;        // 2 min after power-on
const unsigned long BASELINE_MS = 20000;       // averaging time for the baseline
float mqV = -1, mqRs = -1, mqIndex = -1;
char  mqState = 'W';                           // W warming, B baseline, R ready
unsigned long lastMqMs = 0, baseStartMs = 0;
float baseSum = 0; uint32_t baseN = 0;
bool  alarmOn = false;

// temperature / humidity correction of the MQ-135 curve (approximate,
// from the datasheet's dependency curves); 1.0 at about 20 C / 33 %RH
float mqCorrection(float t, float h) {
  if (t < 20) return 0.00035f * t * t - 0.02718f * t + 1.39538f - (h - 33.0f) * 0.0018f;
  return -0.003333333f * t - 0.001923077f * h + 1.130128205f;
}

void startBaseline() { mqState = 'B'; baseStartMs = millis(); baseSum = 0; baseN = 0; }

void mqUpdate() {
  if (millis() - lastMqMs < 100) return;
  lastMqMs = millis();

  float v = analogRead(MQ_PIN) * VC / 4095.0f;
  mqV = (mqV < 0) ? v : 0.8f * mqV + 0.2f * v;            // smooth
  if (mqV < 0.02f) { mqRs = -1; mqIndex = -1; return; }   // sensor not connected

  float rs = (VC - mqV) / mqV;                             // in load-resistor units
  if (bmeOk && bmeHasHum && envT > -40) {
    float cf = mqCorrection(envT, envH);
    if (cf > 0.3f) rs /= cf;
  }
  mqRs = rs;

  if (mqState == 'W') {
    if (millis() < WARMUP_MS) return;
    if (cfg.r0 > 0) { mqState = 'R'; Serial.println("MQ-135 warmed up, using the saved baseline"); }
    else { startBaseline(); Serial.println("MQ-135 warmed up, measuring clean-air baseline (20 s)..."); }
  }
  if (mqState == 'B') {
    baseSum += rs; baseN++;
    if (millis() - baseStartMs >= BASELINE_MS && baseN > 0) {
      cfg.r0 = baseSum / baseN;
      mqState = 'R';
      Serial.println("MQ-135 baseline set. Type save to keep it.");
    }
    return;
  }

  mqIndex = cfg.r0 / rs;               // 1.0 = clean-air baseline, higher = more gas
  if (!alarmOn && mqIndex >= cfg.alarm) {
    alarmOn = true;
    Serial.print("ALERT air index "); Serial.println(mqIndex, 2);
  } else if (alarmOn && mqIndex < cfg.alarm * 0.8f) {
    alarmOn = false;
    Serial.print("CLEAR air index "); Serial.println(mqIndex, 2);
  }
}

// ================================================================ servos
Servo panServo, tiltServo;
float panPos = 90, tiltPos = 90, panTgt = 90, tiltTgt = 90;
unsigned long lastServoMs = 0;

void servoUpdate() {
  unsigned long now = millis();
  if (now - lastServoMs < 20) return;
  float dt = (now - lastServoMs) / 1000.0f;
  lastServoMs = now;
  float step = cfg.servoSpeed * dt;
  panPos  += constrain(panTgt - panPos, -step, step);
  tiltPos += constrain(tiltTgt - tiltPos, -step, step);
  panServo.write((int)(panPos + 0.5f));
  tiltServo.write((int)(tiltPos + 0.5f));
}

void aim(float p, float t) {
  panTgt  = constrain(p, (float)cfg.panMin, (float)cfg.panMax);
  tiltTgt = constrain(t, (float)cfg.tiltMin, (float)cfg.tiltMax);
}

// ================================================================ printing
int streamHz = 10;
unsigned long lastUMs = 0, lastAMs = 0;

void printNum(float v, int dec) {
  if (v < 0) Serial.print("-1");
  else Serial.print(v, dec);
}

void printHelp() {
  Serial.println("Commands: u | env | stream hz | temp c|auto | max cm | base | alarm x");
  Serial.println("          pan deg | tilt deg | look p t | center | plim a b | tlim a b | sspeed d");
  Serial.println("          save | s | h");
  Serial.println("Output:   U,ms,front,right,back,left   A,ms,temp,hum,hPa,mqV,airIndex,state");
}

void printSonar() {
  Serial.print("SONAR");
  for (int i = 0; i < NS; i++) {
    Serial.print("  "); Serial.print(SONAR[i].name); Serial.print(" ");
    if (dist[i] < 0) Serial.print("--");
    else { Serial.print(dist[i], 1); Serial.print(" cm"); }
  }
  Serial.println();
}

void printEnv() {
  Serial.print("ENV  ");
  if (!bmeOk) Serial.print("BME280 not found (check wiring: Qwiic, or SDA/SCL = A4/A5)");
  else {
    Serial.print("["); Serial.print(bmeBusName); Serial.print(" 0x");
    Serial.print(bmeAddr, HEX); Serial.print("]  ");
    Serial.print(envT, 1); Serial.print(" C  ");
    if (bmeHasHum) { Serial.print(envH, 0); Serial.print(" %RH  "); }
    else Serial.print("(BMP280: no humidity)  ");
    Serial.print(envP, 1); Serial.print(" hPa");
  }
  Serial.print("  |  MQ-135 ");
  if (mqV < 0.02f) Serial.print("not connected?");
  else {
    Serial.print(mqV, 2); Serial.print(" V  ");
    if (mqState == 'W') {
      Serial.print("warming up, ");
      Serial.print((long)(WARMUP_MS - millis()) / 1000); Serial.print(" s left");
    } else if (mqState == 'B') Serial.print("measuring baseline");
    else { Serial.print("air index "); Serial.print(mqIndex, 2); }
  }
  Serial.println();
}

void printStatus() {
  Serial.print("stream "); Serial.print(streamHz);
  Serial.print(" Hz  temp "); Serial.print(airTempC, 1); Serial.print(tempAuto ? " C (auto)" : " C (set)");
  Serial.print("  max "); Serial.print(maxCm, 0);
  Serial.print(" cm  alarm "); Serial.print(cfg.alarm, 2);
  Serial.print("  baseline "); Serial.println(cfg.r0, 3);
  Serial.print("pan "); Serial.print(panTgt, 0);
  Serial.print(" ("); Serial.print(cfg.panMin); Serial.print("-"); Serial.print(cfg.panMax);
  Serial.print(")  tilt "); Serial.print(tiltTgt, 0);
  Serial.print(" ("); Serial.print(cfg.tiltMin); Serial.print("-"); Serial.print(cfg.tiltMax);
  Serial.print(")  servo speed "); Serial.print(cfg.servoSpeed, 0); Serial.println(" deg/s");
  printSonar();
  printEnv();
}

void streamOut() {
  if (streamHz <= 0) return;
  unsigned long now = millis();
  if (now - lastUMs >= 1000UL / streamHz) {
    lastUMs = now;
    Serial.print("U,"); Serial.print(now);
    for (int i = 0; i < NS; i++) { Serial.print(","); printNum(dist[i], 1); }
    Serial.println();
  }
  if (now - lastAMs >= 1000) {
    lastAMs = now;
    Serial.print("A,"); Serial.print(now);
    Serial.print(","); if (bmeOk) Serial.print(envT, 1); else Serial.print("-1");
    Serial.print(","); printNum(bmeOk && bmeHasHum ? envH : -1, 1);
    Serial.print(","); printNum(bmeOk ? envP : -1, 1);
    Serial.print(","); printNum(mqV, 2);
    Serial.print(","); printNum(mqState == 'R' ? mqIndex : -1, 2);
    Serial.print(","); Serial.println(mqState);
  }
}

// ================================================================ commands
void handleLine(char *line) {
  for (char *p = line; *p; p++) *p = tolower(*p);
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  char *a1 = strtok(NULL, " \t");
  char *a2 = strtok(NULL, " \t");

  if (!strcmp(cmd, "u")) printSonar();
  else if (!strcmp(cmd, "env")) printEnv();
  else if (!strcmp(cmd, "stream") && a1) {
    streamHz = constrain(atoi(a1), 0, 50);
    Serial.print("OK: stream "); Serial.println(streamHz);
  }
  else if (!strcmp(cmd, "temp") && a1) {
    if (!strcmp(a1, "auto")) { tempAuto = true; Serial.println("OK: temp auto (BME280)"); }
    else {
      tempAuto = false;
      airTempC = constrain((float)atof(a1), -20.0f, 60.0f);
      Serial.print("OK: temp "); Serial.println(airTempC, 1);
    }
  }
  else if (!strcmp(cmd, "max") && a1) {
    maxCm = constrain((float)atof(a1), 20.0f, 400.0f);
    Serial.print("OK: max "); Serial.println(maxCm, 0);
  }
  else if (!strcmp(cmd, "base")) {
    if (mqState == 'W') {
      Serial.print("ERR: MQ-135 still warming up, ");
      Serial.print((long)(WARMUP_MS - millis()) / 1000); Serial.println(" s left");
    } else {
      startBaseline();
      Serial.println("OK: measuring MQ-135 baseline for 20 s - keep it in clean air");
    }
  }
  else if (!strcmp(cmd, "alarm") && a1) {
    cfg.alarm = constrain((float)atof(a1), 1.1f, 20.0f);
    Serial.print("OK: alarm "); Serial.println(cfg.alarm, 2);
  }
  else if (!strcmp(cmd, "pan") && a1)  { aim(atof(a1), tiltTgt); Serial.print("OK: pan ");  Serial.println(panTgt, 0); }
  else if (!strcmp(cmd, "tilt") && a1) { aim(panTgt, atof(a1)); Serial.print("OK: tilt "); Serial.println(tiltTgt, 0); }
  else if (!strcmp(cmd, "look") && a1 && a2) {
    aim(atof(a1), atof(a2));
    Serial.print("OK: look "); Serial.print(panTgt, 0); Serial.print(" "); Serial.println(tiltTgt, 0);
  }
  else if (!strcmp(cmd, "center")) {
    aim((cfg.panMin + cfg.panMax) / 2.0f, (cfg.tiltMin + cfg.tiltMax) / 2.0f);
    Serial.println("OK: center");
  }
  else if ((!strcmp(cmd, "plim") || !strcmp(cmd, "tlim")) && a1 && a2) {
    int lo = constrain(atoi(a1), 0, 180), hi = constrain(atoi(a2), 0, 180);
    if (lo >= hi) { Serial.println("ERR: first limit must be smaller"); return; }
    if (cmd[0] == 'p') { cfg.panMin = lo; cfg.panMax = hi; }
    else               { cfg.tiltMin = lo; cfg.tiltMax = hi; }
    aim(panTgt, tiltTgt);
    Serial.print("OK: "); Serial.print(cmd); Serial.print(" "); Serial.print(lo);
    Serial.print(" "); Serial.println(hi);
  }
  else if (!strcmp(cmd, "sspeed") && a1) {
    cfg.servoSpeed = constrain((float)atof(a1), 10.0f, 600.0f);
    Serial.print("OK: sspeed "); Serial.println(cfg.servoSpeed, 0);
  }
  else if (!strcmp(cmd, "save")) saveCfg();
  else if (!strcmp(cmd, "s") || !strcmp(cmd, "status")) printStatus();
  else if (!strcmp(cmd, "h") || !strcmp(cmd, "help")) printHelp();
  else Serial.println("ERR: unknown command, type h");
}

void readSerial() {
  static char buf[48];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; handleLine(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// ================================================================ setup / loop
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  loadCfg();
  analogReadResolution(12);

  for (int i = 0; i < NS; i++) {
    pinMode(SONAR[i].trig, OUTPUT);
    digitalWrite(SONAR[i].trig, LOW);
    pinMode(SONAR[i].echo, INPUT);
    for (int k = 0; k < 3; k++) hist[i][k] = NO_ECHO;
    hpos[i] = 0;
    dist[i] = -1.0f;
  }

  bmeOk = bmeBegin();
  if (bmeOk) { delay(50); bmeUpdate(); }

  aim((cfg.panMin + cfg.panMax) / 2.0f, (cfg.tiltMin + cfg.tiltMax) / 2.0f);
  panPos = panTgt; tiltPos = tiltTgt;
  panServo.attach(PAN_PIN);
  tiltServo.attach(TILT_PIN);
  panServo.write((int)panPos);
  tiltServo.write((int)tiltPos);
  lastServoMs = millis();

  Serial.println("Ready: UNO R4 sensors (4x HC-SR04, BME280, MQ-135, pan-tilt). Type h for help.");
  Serial.println("MQ-135 warming up for 2 minutes...");
  printStatus();
}

void loop() {
  readSerial();
  sonarUpdate();
  servoUpdate();
  mqUpdate();

  if (bmeOk && millis() - lastEnvMs >= 1000) {
    lastEnvMs = millis();
    bmeUpdate();
    if (tempAuto && envT > -40 && envT < 85) airTempC = envT;
  }

  streamOut();
}
