/*
  mecanum_pid.ino  -  ESP32-S3 + 2x Cytron MDD10A (Rev2.0) + 4x JGA25-370 encoder motors
                      + BNO055 IMU (heading hold)

  Mecanum drive with one PID speed loop per wheel, a speed ramp, stall
  protection, a command timeout, and heading hold from a BNO055 IMU.
  It keeps the same serial commands as motor_test.ino, so
  jetson_keyboard_drive.py works with it.

  Arduino IDE: board "ESP32S3 Dev Module", Tools > USB CDC On Boot > Disabled,
  cable in the UART/COM port (CH343 chip "1a86 USB Single Serial"; shows up on
  the Jetson as /dev/ttyACM*). With CDC enabled, Serial moves to the other port.
  Serial Monitor: 115200 baud, line ending "Newline". No extra libraries needed.

  ---------------------------------------------------------------------------
  WIRING  (motor numbers 1-4 = FL, FR, RL, RR)

  Wheel  MDD10A input          ESP32-S3      Encoder A / B   Encoder power
  FL     board 1 PWM1 / DIR1   GPIO 4 / 5    GPIO 1 / 2      3V3 + GND
  FR     board 1 PWM2 / DIR2   GPIO 6 / 7    GPIO 10 / 11    3V3 + GND
  RL     board 2 PWM1 / DIR1   GPIO 15 / 16  GPIO 12 / 13    3V3 + GND
  RR     board 2 PWM2 / DIR2   GPIO 17 / 18  GPIO 14 / 21    3V3 + GND

  BNO055 (GY-BNO055):  VIN -> 3V3 (NOT 5 V: its I2C pull-ups follow VIN)
                       GND -> GND,  SDA -> GPIO 8,  SCL -> GPIO 9
                       Address 0x28 or 0x29 is found automatically.

  - ESP32 GND -> GND pin on BOTH MDD10A control headers (shared signal ground).
  - MDD10A power terminals <- 6 V buck (from the 3S pack, through the fuse).
  - Encoders and IMU on 3V3, never 5 V: the ESP32-S3 pins are not 5 V tolerant.
  - ESP32 powered only from the Jetson USB cable.

  ---------------------------------------------------------------------------
  COMMANDS  (speed in %, default 40)

  f/b [pct]        forward / backward
  l/r [pct]        strafe left / right
  ccw/cw [pct]     rotate left / right
  v vx vy wz       combined move, each -100..100 (vy + = left, wz + = left turn)
  x                stop now
  m n pct          run one motor open-loop (n = 1..4, pct -100..100)
  t                test each motor forward/back and check its encoder
  enc / zero       print / clear encoder counts
  cpr value        counts per wheel turn
  cal              WHEELS OFF THE GROUND: measure top speed, sets maxcps
  pid on|off       closed loop on/off (off = open loop)
  kp/ki/kd/kff v   wheel PID gains (errors are a fraction of top speed)
  inv n / einv n   flip a motor's / an encoder's direction
  min / max pct    lowest and highest motor power used
  accel v          ramp, fraction of top speed per second (2 = 0.5 s to full)
  timeout ms       auto-stop without commands (0 = off)
  imu              print heading, turn rate and calibration status
  hold on|off      heading hold while driving straight or strafing
  kh v             heading-hold gain (turn command per degree of error)
  yinv             flip the IMU yaw sign (if heading falls when turning left)
  stream hz        print D,ms,(tgt,spd,out) x4,heading lines (0 = off)
  odom hz          print O,ms,count1..count4,yaw_deg,yaw_rate_dps lines for ROS
                   odometry (0 = off, max 50; off after every reset)
  save / reset     store settings in flash / back to defaults
  s / h            status / help
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#define N 4

struct MotorPins { uint8_t pwm, dir, ea, eb; const char *name; };
static const MotorPins PINS[N] = {
  {4, 5, 1, 2, "FL"},
  {6, 7, 10, 11, "FR"},
  {15, 16, 12, 13, "RL"},
  {17, 18, 14, 21, "RR"},
};

const uint8_t  IMU_SDA    = 8;
const uint8_t  IMU_SCL    = 9;
const uint32_t PWM_FREQ   = 20000;   // MDD10A accepts up to 20 kHz
const uint8_t  PWM_BITS   = 10;
const int      PWM_MAX    = (1 << PWM_BITS) - 1;
const uint32_t CONTROL_MS = 20;      // 50 Hz control loop
const uint32_t CFG_VERSION = 4;      // bump when Settings changes: old saves are ignored

// ---------------------------------------------------------------- settings
struct Settings {
  uint32_t version;
  bool  inv[N];
  bool  einv[N];
  float kff, kp, ki, kd;
  float maxCps;      // encoder counts/s at full power (set by 'cal')
  float cpr;         // encoder counts per wheel turn
  int   minPct, maxPct;
  uint32_t timeoutMs;
  bool  pidOn;
  float accel;
  bool  holdOn;      // heading hold
  float kh;          // heading-hold gain
  bool  yawInv;      // flip IMU yaw sign
};
Settings cfg;
Preferences prefs;

void setDefaults() {
  cfg.version = CFG_VERSION;
  for (int i = 0; i < N; i++) { cfg.inv[i] = false; cfg.einv[i] = false; }
  cfg.einv[1] = true;      // FR encoder counts backwards on this robot
  cfg.einv[3] = true;      // RR encoder counts backwards on this robot
  cfg.kff = 1.0f; cfg.kp = 0.8f; cfg.ki = 2.0f; cfg.kd = 0.0f;
  cfg.maxCps = 3158.0f;    // measured with 'cal' on 4 Dec 2026
  cfg.cpr = 1496.0f;       // 11 pulses x 1:34 gearbox x 4 edges, measured
  cfg.minPct = 12; cfg.maxPct = 100;
  cfg.timeoutMs = 3000;
  cfg.pidOn = true;
  cfg.accel = 2.0f;
  cfg.holdOn = false;      // turn on with 'hold on' once 'imu' checks out
  cfg.kh = 0.02f;          // 10 deg error -> 20 % turn command
  cfg.yawInv = false;
}

// ---------------------------------------------------------------- encoders
// The ISR reads the GPIO input register directly and only touches DRAM,
// so it is safe even while flash is busy (e.g. during 'save').
static DRAM_ATTR volatile int32_t encCount[N];
static DRAM_ATTR volatile uint8_t encState[N];
static DRAM_ATTR uint32_t maskA[N], maskB[N];
static DRAM_ATTR const int8_t QEM[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR encISR(void *arg) {
  int i = (int)(intptr_t)arg;
  uint32_t in = REG_READ(GPIO_IN_REG);          // all encoder pins are < 32
  uint8_t s = ((in & maskA[i]) ? 2 : 0) | ((in & maskB[i]) ? 1 : 0);
  encCount[i] += QEM[(encState[i] << 2) | s];
  encState[i] = s;
}

int32_t readCount(int i) {                       // signed so that forward = +
  int32_t c = encCount[i];
  return cfg.einv[i] ? -c : c;
}

// ---------------------------------------------------------------- BNO055 (raw I2C, no library)
const uint8_t BNO_CHIP_ID   = 0x00;   // reads 0xA0
const uint8_t BNO_PAGE_ID   = 0x07;
const uint8_t BNO_GYR_Z     = 0x18;   // 16 LSB per deg/s
const uint8_t BNO_EUL_HEAD  = 0x1A;   // 16 LSB per degree, 0..360
const uint8_t BNO_CALIB     = 0x35;
const uint8_t BNO_OPR_MODE  = 0x3D;
const uint8_t BNO_PWR_MODE  = 0x3E;
const uint8_t MODE_CONFIG   = 0x00;
const uint8_t MODE_IMUPLUS  = 0x08;   // accel + gyro fusion, no magnetometer
                                      // (motors upset the compass indoors)
uint8_t bnoAddr = 0;
bool  imuOk = false;
float yawDeg = 0;        // unwrapped yaw, + = counter-clockwise (after yinv)
float yawRate = 0;       // deg/s, + = counter-clockwise
float lastRawHead = 0;
bool  yawInit = false;

bool bnoWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(bnoAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool bnoRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(bnoAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(bnoAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool imuBegin() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  delay(700);                                     // BNO055 boot time
  const uint8_t addrs[2] = {0x28, 0x29};
  for (uint8_t a : addrs) {
    bnoAddr = a;
    uint8_t id = 0;
    if (bnoRead(BNO_CHIP_ID, &id, 1) && id == 0xA0) {
      bnoWrite(BNO_OPR_MODE, MODE_CONFIG); delay(25);
      bnoWrite(BNO_PWR_MODE, 0x00);       delay(10);  // normal power
      bnoWrite(BNO_PAGE_ID, 0x00);
      bnoWrite(BNO_OPR_MODE, MODE_IMUPLUS); delay(25);
      return true;
    }
  }
  bnoAddr = 0;
  return false;
}

void imuUpdate() {
  if (!imuOk) return;
  uint8_t b[2];
  if (bnoRead(BNO_EUL_HEAD, b, 2)) {
    float head = (int16_t)(b[0] | (b[1] << 8)) / 16.0f;   // 0..360, clockwise +
    if (!yawInit) { lastRawHead = head; yawInit = true; }
    float d = head - lastRawHead;
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    lastRawHead = head;
    yawDeg += cfg.yawInv ? d : -d;                         // + = counter-clockwise
  }
  if (bnoRead(BNO_GYR_Z, b, 2)) {
    float r = (int16_t)(b[0] | (b[1] << 8)) / 16.0f;
    yawRate = cfg.yawInv ? -r : r;
  }
}

uint8_t imuCalib() {
  uint8_t c = 0;
  if (imuOk) bnoRead(BNO_CALIB, &c, 1);
  return c;
}

// ---------------------------------------------------------------- motors
float outPct[N];

void pwmAttach(int i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PINS[i].pwm, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(i, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PINS[i].pwm, i);
#endif
}

void pwmWrite(int i, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINS[i].pwm, duty);
#else
  ledcWrite(i, duty);
#endif
}

// pct: -100..100, positive = wheel forward
void setMotor(int i, float pct) {
  pct = constrain(pct, -100.0f, 100.0f);
  outPct[i] = pct;
  float p = cfg.inv[i] ? -pct : pct;
  digitalWrite(PINS[i].dir, p >= 0 ? LOW : HIGH);
  pwmWrite(i, (uint32_t)(fabsf(p) / 100.0f * PWM_MAX + 0.5f));
}

// ---------------------------------------------------------------- control state
float cmdVx = 0, cmdVy = 0, cmdWz = 0;   // body command, fractions -1..1
float holdYaw = 0;                       // heading to keep
bool  holdActive = false;
float goal[N];          // goal speed, fraction of top speed (-1..1)
float tgt[N];           // ramped target
bool  manual[N];
float manualPct[N];
float speedCps[N];
int32_t prevCount[N];
float integ[N], prevErr[N];
uint32_t stallSince[N];
uint32_t lastCmdMs = 0, lastCtrlMs = 0, lastStreamMs = 0;
int streamHz = 0;
uint32_t lastOdomMs = 0;
int odomHz = 0;          // O lines for odometry; not saved, off after reset
const int DEFAULT_PCT = 40;

bool anyMoving() {
  for (int i = 0; i < N; i++)
    if (fabsf(goal[i]) > 0.001f || fabsf(tgt[i]) > 0.001f || manual[i]) return true;
  return false;
}

void stopAll() {
  cmdVx = cmdVy = cmdWz = 0;
  holdActive = false;
  for (int i = 0; i < N; i++) {
    goal[i] = 0; tgt[i] = 0; manual[i] = false; manualPct[i] = 0;
    integ[i] = 0; prevErr[i] = 0; stallSince[i] = 0;
    setMotor(i, 0);
  }
}

// set a body command: vx, vy, wz as fractions (-1..1); vy + = left, wz + = counter-clockwise
void drive(float vx, float vy, float wz) {
  cmdVx = vx; cmdVy = vy; cmdWz = wz;
  for (int i = 0; i < N; i++) manual[i] = false;
}

// mecanum mix of the body command (+ heading correction) into wheel goals
void mix() {
  float wz = cmdWz;
  bool translating = fabsf(cmdVx) > 0.01f || fabsf(cmdVy) > 0.01f;
  bool turning = fabsf(cmdWz) > 0.01f;

  if (cfg.holdOn && imuOk && translating && !turning) {
    if (!holdActive) { holdYaw = yawDeg; holdActive = true; }   // lock current heading
    float err = holdYaw - yawDeg;                                 // + = need to turn left
    wz = constrain(cfg.kh * err, -0.3f, 0.3f);
  } else {
    holdActive = false;
  }

  float w[N] = { cmdVx - cmdVy - wz,     // FL
                 cmdVx + cmdVy + wz,     // FR
                 cmdVx + cmdVy - wz,     // RL
                 cmdVx - cmdVy + wz };   // RR
  float m = 1.0f;
  for (int i = 0; i < N; i++) m = max(m, fabsf(w[i]));
  for (int i = 0; i < N; i++) goal[i] = w[i] / m;
}

void control() {
  uint32_t now = millis();
  if (now - lastCtrlMs < CONTROL_MS) return;
  float dt = (now - lastCtrlMs) / 1000.0f;
  lastCtrlMs = now;

  imuUpdate();
  mix();

  for (int i = 0; i < N; i++) {
    int32_t c = readCount(i);
    float cps = (c - prevCount[i]) / dt;
    prevCount[i] = c;
    speedCps[i] = 0.5f * speedCps[i] + 0.5f * cps;    // light filter

    float out;
    if (manual[i]) {
      out = manualPct[i];
    } else {
      float step = cfg.accel * dt;
      tgt[i] += constrain(goal[i] - tgt[i], -step, step);

      if (fabsf(goal[i]) < 0.001f && fabsf(tgt[i]) < 0.001f) {
        out = 0; tgt[i] = 0; integ[i] = 0; prevErr[i] = 0;
      } else {
        float u;
        if (cfg.pidOn) {
          float err = tgt[i] - speedCps[i] / cfg.maxCps;   // fraction of top speed
          integ[i] += err * dt;
          float iLim = 0.5f / max(cfg.ki, 0.001f);          // integral term <= 50 %
          integ[i] = constrain(integ[i], -iLim, iLim);
          float der = (err - prevErr[i]) / dt;
          prevErr[i] = err;
          u = cfg.kff * tgt[i] + cfg.kp * err + cfg.ki * integ[i] + cfg.kd * der;
        } else {
          u = tgt[i];
        }
        u = constrain(u, -1.0f, 1.0f);
        float mag = fabsf(u);
        out = (mag < 0.002f) ? 0 : cfg.minPct + mag * (cfg.maxPct - cfg.minPct);
        if (u < 0) out = -out;
      }
    }
    setMotor(i, out);

    // stall protection: high power but the wheel is not turning
    bool pushing = fabsf(outPct[i]) >= 50.0f;
    bool still = fabsf(speedCps[i]) < 0.05f * cfg.maxCps;
    if (pushing && still) {
      if (!stallSince[i]) stallSince[i] = now;
      else if (now - stallSince[i] > 600) {
        stopAll();
        Serial.printf("STALL %s: all motors stopped\n", PINS[i].name);
        return;
      }
    } else {
      stallSince[i] = 0;
    }
  }
}

// ---------------------------------------------------------------- tests
void testMotors() {
  stopAll();
  Serial.println("TEST: wheels off the ground. Each motor runs forward, then backward at 40 %.");
  for (int i = 0; i < N; i++) {
    for (int dirSign = 1; dirSign >= -1; dirSign -= 2) {
      int32_t c0 = readCount(i);
      setMotor(i, 40.0f * dirSign);
      delay(1000);
      setMotor(i, 0);
      delay(300);
      int32_t d = readCount(i) - c0;
      const char *verdict;
      if (abs(d) < 20) verdict = "no pulses: check encoder A/B wires and 3V3";
      else if ((d > 0) == (dirSign > 0)) verdict = "OK";
      else verdict = "counts the wrong way: type einv";
      Serial.printf("  %d %s %-8s %7ld counts  %s\n", i + 1, PINS[i].name,
                    dirSign > 0 ? "forward" : "backward", (long)d, verdict);
    }
  }
  Serial.println("If a wheel turned the wrong way, type inv <n>, then t again.");
  Serial.println("If only the counts are reversed, type einv <n>. Then cal, then save.");
  for (int i = 0; i < N; i++) prevCount[i] = readCount(i);
  lastCmdMs = millis();
}

void calibrate() {
  stopAll();
  Serial.println("CAL: wheels off the ground! Full power for 2 s...");
  for (int i = 0; i < N; i++) setMotor(i, cfg.maxPct);
  delay(1200);
  int32_t c0[N];
  for (int i = 0; i < N; i++) c0[i] = readCount(i);
  uint32_t t0 = millis();
  delay(800);
  float dt = (millis() - t0) / 1000.0f;
  float cps[N];
  for (int i = 0; i < N; i++) cps[i] = (readCount(i) - c0[i]) / dt;
  stopAll();

  bool ok = true;
  float mn = 1e9f;
  for (int i = 0; i < N; i++) {
    Serial.printf("  %s: %.0f counts/s", PINS[i].name, cps[i]);
    if (cfg.cpr > 0) Serial.printf("  (%.0f RPM)", cps[i] * 60.0f / cfg.cpr);
    Serial.println();
    if (fabsf(cps[i]) < 1) { Serial.printf("  -> no pulses on %s\n", PINS[i].name); ok = false; }
    else if (cps[i] < 0) { Serial.printf("  -> encoder backwards on %s: einv %d\n", PINS[i].name, i + 1); ok = false; }
    mn = min(mn, fabsf(cps[i]));
  }
  if (ok) {
    cfg.maxCps = 0.9f * mn;   // slowest wheel sets the limit, with 10 % headroom
    Serial.printf("OK: maxcps = %.0f. Type save to keep it.\n", cfg.maxCps);
  } else {
    Serial.println("ERR: fix the problems above, then cal again (maxcps unchanged).");
  }
  for (int i = 0; i < N; i++) prevCount[i] = readCount(i);
  lastCmdMs = millis();
}

// ---------------------------------------------------------------- printing
void printHelp() {
  Serial.println("Commands: f b l r cw ccw [pct] | v vx vy wz | x | m n pct | t | enc | zero");
  Serial.println("          cpr v | cal | pid on/off | kp ki kd kff v | inv n | einv n");
  Serial.println("          min/max pct | accel v | timeout ms | imu | hold on/off | kh v | yinv");
  Serial.println("          stream hz | odom hz | save | reset | s | h");
}

void printImu() {
  if (!imuOk) { Serial.println("IMU: not found (check 3V3, GND, SDA 8, SCL 9)"); return; }
  uint8_t c = imuCalib();
  Serial.printf("IMU 0x%02X  yaw %+.1f deg  rate %+.1f deg/s  calib sys %d gyro %d accel %d (3 = best)\n",
                bnoAddr, yawDeg, yawRate, (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3);
}

void printStatus() {
  Serial.printf("PID %s  kff %.2f kp %.2f ki %.2f kd %.3f  maxcps %.0f  cpr %.0f\n",
                cfg.pidOn ? "on" : "off", cfg.kff, cfg.kp, cfg.ki, cfg.kd, cfg.maxCps, cfg.cpr);
  Serial.printf("min %d%%  max %d%%  accel %.2f  timeout %lu ms  hold %s  kh %.3f  yinv %d\n",
                cfg.minPct, cfg.maxPct, cfg.accel, (unsigned long)cfg.timeoutMs,
                cfg.holdOn ? "on" : "off", cfg.kh, cfg.yawInv);
  for (int i = 0; i < N; i++)
    Serial.printf("  %d %s inv %d einv %d  target %+.2f  speed %+.2f  out %+5.1f%%  count %ld\n",
                  i + 1, PINS[i].name, cfg.inv[i], cfg.einv[i], tgt[i],
                  speedCps[i] / cfg.maxCps, outPct[i], (long)readCount(i));
  printImu();
}

void printEnc() {
  Serial.print("ENC");
  for (int i = 0; i < N; i++) {
    Serial.printf("  %s %ld", PINS[i].name, (long)readCount(i));
    if (cfg.cpr > 0) Serial.printf(" (%.0f rpm)", speedCps[i] * 60.0f / cfg.cpr);
  }
  Serial.println();
}

void streamOut() {
  if (streamHz <= 0) return;
  uint32_t now = millis();
  if (now - lastStreamMs < 1000UL / streamHz) return;
  lastStreamMs = now;
  Serial.printf("D,%lu", (unsigned long)now);
  for (int i = 0; i < N; i++)
    Serial.printf(",%.3f,%.3f,%.1f", tgt[i], speedCps[i] / cfg.maxCps, outPct[i]);
  Serial.printf(",%.1f\n", yawDeg);
}

// O,<ms>,<count1>,<count2>,<count3>,<count4>,<yaw_deg>,<yaw_rate_dps>
// Signed counts as readCount() gives them (forward = +), unwrapped yaw (+ = CCW).
void odomOut() {
  if (odomHz <= 0) return;
  uint32_t now = millis();
  if (now - lastOdomMs < 1000UL / odomHz) return;
  lastOdomMs = now;
  Serial.printf("O,%lu,%ld,%ld,%ld,%ld,%.2f,%.2f\n", (unsigned long)now,
                (long)readCount(0), (long)readCount(1), (long)readCount(2), (long)readCount(3),
                yawDeg, yawRate);
}

// ---------------------------------------------------------------- settings storage
void saveCfg() {
  stopAll();
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
  Serial.println("OK: settings saved");
}

void loadCfg() {
  setDefaults();
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) {
    Settings tmp;
    prefs.getBytes("cfg", &tmp, sizeof(tmp));
    if (tmp.version == CFG_VERSION) cfg = tmp;
  }
}

// ---------------------------------------------------------------- commands
int motorArg(const char *s) {
  int n = s ? atoi(s) : 0;
  return (n >= 1 && n <= N) ? n - 1 : -1;
}

void handleLine(char *line) {
  for (char *p = line; *p; p++) *p = tolower(*p);
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  char *a1 = strtok(NULL, " \t");
  char *a2 = strtok(NULL, " \t");
  char *a3 = strtok(NULL, " \t");
  lastCmdMs = millis();

  float pct = a1 ? constrain(atof(a1), 0.0f, 100.0f) : DEFAULT_PCT;
  float k = pct / 100.0f;

  if      (!strcmp(cmd, "f"))   { drive(k, 0, 0);  Serial.printf("OK: FORWARD %.0f\n", pct); }
  else if (!strcmp(cmd, "b"))   { drive(-k, 0, 0); Serial.printf("OK: BACKWARD %.0f\n", pct); }
  else if (!strcmp(cmd, "l"))   { drive(0, k, 0);  Serial.printf("OK: STRAFE LEFT %.0f\n", pct); }
  else if (!strcmp(cmd, "r"))   { drive(0, -k, 0); Serial.printf("OK: STRAFE RIGHT %.0f\n", pct); }
  else if (!strcmp(cmd, "ccw")) { drive(0, 0, k);  Serial.printf("OK: ROTATE LEFT %.0f\n", pct); }
  else if (!strcmp(cmd, "cw"))  { drive(0, 0, -k); Serial.printf("OK: ROTATE RIGHT %.0f\n", pct); }
  else if (!strcmp(cmd, "v")) {
    if (!a1 || !a2 || !a3) { Serial.println("ERR: v vx vy wz (each -100..100)"); return; }
    drive(constrain(atof(a1), -100.0f, 100.0f) / 100.0f,
          constrain(atof(a2), -100.0f, 100.0f) / 100.0f,
          constrain(atof(a3), -100.0f, 100.0f) / 100.0f);
    Serial.println("OK: V");
  }
  else if (!strcmp(cmd, "x") || !strcmp(cmd, "stop")) { stopAll(); Serial.println("OK: STOP"); }
  else if (!strcmp(cmd, "m")) {
    int i = motorArg(a1);
    if (i < 0 || !a2) { Serial.println("ERR: m n pct (n = 1..4)"); return; }
    manual[i] = true; manualPct[i] = constrain(atof(a2), -100.0f, 100.0f);
    Serial.printf("OK: motor %s %.0f%% (open loop)\n", PINS[i].name, manualPct[i]);
  }
  else if (!strcmp(cmd, "t"))    testMotors();
  else if (!strcmp(cmd, "cal"))  calibrate();
  else if (!strcmp(cmd, "enc"))  printEnc();
  else if (!strcmp(cmd, "imu"))  printImu();
  else if (!strcmp(cmd, "zero")) { for (int i = 0; i < N; i++) { encCount[i] = 0; prevCount[i] = 0; } Serial.println("OK: counts cleared"); }
  else if (!strcmp(cmd, "cpr") && a1)    { cfg.cpr = atof(a1); Serial.printf("OK: cpr %.0f\n", cfg.cpr); }
  else if (!strcmp(cmd, "maxcps") && a1) { cfg.maxCps = max(1.0f, (float)atof(a1)); Serial.printf("OK: maxcps %.0f\n", cfg.maxCps); }
  else if (!strcmp(cmd, "pid") && a1)    { cfg.pidOn = !strcmp(a1, "on"); stopAll(); Serial.printf("OK: PID %s\n", cfg.pidOn ? "on" : "off"); }
  else if (!strcmp(cmd, "hold") && a1)   {
    cfg.holdOn = !strcmp(a1, "on"); holdActive = false;
    Serial.printf("OK: heading hold %s%s\n", cfg.holdOn ? "on" : "off",
                  (cfg.holdOn && !imuOk) ? " (but no IMU found)" : "");
  }
  else if (!strcmp(cmd, "kh") && a1)     { cfg.kh = atof(a1);  Serial.printf("OK: kh %.3f\n", cfg.kh); }
  else if (!strcmp(cmd, "yinv"))         { cfg.yawInv = !cfg.yawInv; holdActive = false; Serial.printf("OK: yinv %d\n", cfg.yawInv); }
  else if (!strcmp(cmd, "kp") && a1)     { cfg.kp = atof(a1);  Serial.printf("OK: kp %.2f\n", cfg.kp); }
  else if (!strcmp(cmd, "ki") && a1)     { cfg.ki = atof(a1);  Serial.printf("OK: ki %.2f\n", cfg.ki); }
  else if (!strcmp(cmd, "kd") && a1)     { cfg.kd = atof(a1);  Serial.printf("OK: kd %.3f\n", cfg.kd); }
  else if (!strcmp(cmd, "kff") && a1)    { cfg.kff = atof(a1); Serial.printf("OK: kff %.2f\n", cfg.kff); }
  else if (!strcmp(cmd, "inv") || !strcmp(cmd, "einv")) {
    int i = motorArg(a1);
    if (i < 0) { Serial.println("ERR: inv n / einv n (n = 1..4)"); return; }
    stopAll();
    bool *flag = !strcmp(cmd, "inv") ? &cfg.inv[i] : &cfg.einv[i];
    *flag = !*flag;
    for (int j = 0; j < N; j++) prevCount[j] = readCount(j);
    Serial.printf("OK: %s %s = %d\n", cmd, PINS[i].name, *flag);
  }
  else if (!strcmp(cmd, "min") && a1)     { cfg.minPct = constrain(atoi(a1), 0, 60);  Serial.printf("OK: min %d%%\n", cfg.minPct); }
  else if (!strcmp(cmd, "max") && a1)     { cfg.maxPct = constrain(atoi(a1), 10, 100); Serial.printf("OK: max %d%%\n", cfg.maxPct); }
  else if (!strcmp(cmd, "accel") && a1)   { cfg.accel = max(0.1f, (float)atof(a1)); Serial.printf("OK: accel %.2f\n", cfg.accel); }  else if (!strcmp(cmd, "timeout") && a1) { cfg.timeoutMs = atol(a1); Serial.printf("OK: timeout %lu ms\n", (unsigned long)cfg.timeoutMs); }
  else if (!strcmp(cmd, "stream") && a1)  { streamHz = constrain(atoi(a1), 0, 50);
                                            if (streamHz) Serial.println("D,ms,tgt1,spd1,out1,tgt2,spd2,out2,tgt3,spd3,out3,tgt4,spd4,out4,yaw");
                                            else Serial.println("OK: stream off"); }
  else if (!strcmp(cmd, "odom") && a1)    { odomHz = constrain(atoi(a1), 0, 50);
                                            if (odomHz) Serial.printf("OK: odom %d Hz  O,ms,c1,c2,c3,c4,yaw,rate\n", odomHz);
                                            else Serial.println("OK: odom off"); }
  else if (!strcmp(cmd, "save"))  saveCfg();
  else if (!strcmp(cmd, "reset")) { stopAll(); setDefaults(); Serial.println("OK: defaults (type save to keep)"); }
  else if (!strcmp(cmd, "s") || !strcmp(cmd, "status")) printStatus();
  else if (!strcmp(cmd, "h") || !strcmp(cmd, "help"))   printHelp();
  else Serial.println("ERR: unknown command, type h");
}

void readSerial() {
  static char buf[64];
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

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  prefs.begin("mecanum", false);
  loadCfg();

  for (int i = 0; i < N; i++) {
    pinMode(PINS[i].dir, OUTPUT);
    digitalWrite(PINS[i].dir, LOW);
    pwmAttach(i);
    setMotor(i, 0);

    pinMode(PINS[i].ea, INPUT_PULLUP);
    pinMode(PINS[i].eb, INPUT_PULLUP);
    maskA[i] = 1UL << PINS[i].ea;
    maskB[i] = 1UL << PINS[i].eb;
    encState[i] = (digitalRead(PINS[i].ea) ? 2 : 0) | (digitalRead(PINS[i].eb) ? 1 : 0);
    attachInterruptArg(PINS[i].ea, encISR, (void *)(intptr_t)i, CHANGE);
    attachInterruptArg(PINS[i].eb, encISR, (void *)(intptr_t)i, CHANGE);
  }

  imuOk = imuBegin();

  for (int i = 0; i < N; i++) prevCount[i] = readCount(i);
  lastCtrlMs = lastCmdMs = millis();

  Serial.println("Ready: mecanum PID (2x MDD10A) + BNO055. Type h for help.");
  printStatus();
}

void loop() {
  readSerial();
  control();

  if (cfg.timeoutMs > 0 && anyMoving() && millis() - lastCmdMs > cfg.timeoutMs) {
    stopAll();
    Serial.println("Timeout: stopped (send a command again, or 'timeout 0')");
  }
  streamOut();
  odomOut();
}
