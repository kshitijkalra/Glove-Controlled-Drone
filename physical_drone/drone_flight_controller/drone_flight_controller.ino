// PROTOTYPE DRONE FLIGHT CONTROLLER for the ESP32-C3 SuperMini.
// Consolidated from the original drone_receiver.ino; duplicate controller omitted.
// - Receives pitch / roll / pressCount from the glove (ESP-NOW)
// - Reads its own MPU6050 (SDA = GPIO 8, SCL = GPIO 9)
// - Runs a simple angle PD controller and mixes 4 motor values
// - Takeoff button: arm, climb for TAKEOFF_MS (glove ignored), then glove steers.
//   Press again: land. Link lost: land. Tipped over: motors off.
// FIXES: motor pins are driven LOW at the very top of setup(); landing ramp is gentler;
//        motors cut off if the drone tilts past TIP_OVER_DEG.
// Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled. Works on core 2.x and 3.x.

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <math.h>

// ================= SETTINGS =================
#define SDA_PIN 8
#define SCL_PIN 9
#define MPU_ADDR 0x68

// true  = physical motor outputs enabled (REMOVE PROPELLERS for all bench tests).
// false = dry run: motor outputs stay off; computed motor values are printed.
// Before flashing/testing with propellers fitted, set false AND disconnect motor power.
// This experimental controller has not been independently validated for free flight.
#define ENABLE_MOTORS false

// Motor order: 0 = front-right, 1 = front-left, 2 = rear-left, 3 = rear-right
// Each pin goes to the IN1 or IN4 of a DRV8833 channel (IN2 and IN3 tied to GND)
const int MOTOR_PIN[4] = {0, 1, 5, 6};

const float HOVER_THROTTLE = 0.4;      // 0..1. Raise in steps (0.55, 0.65, 0.75) until it just lifts
const unsigned long TAKEOFF_MS = 1500;  // climb time; glove tilt is IGNORED during the climb
const float RAMP_UP = HOVER_THROTTLE / (TAKEOFF_MS / 1000.0);
const float RAMP_DOWN = 0.3;            // throttle per second when landing (about 2 s)
const float MAX_TARGET_DEG = 8.0;       // glove at its max tilt asks the drone for this angle
const float GLOVE_MAX = 75.0;           // same as MAX_TILT in the glove code
const float TIP_OVER_DEG = 60.0;        // tilted more than this: motors off

const float KP = 0.008;                 // throttle per degree of error (start low!)
const float KD = 0.0006;                // throttle per degree/second of rotation

// MPU mounted turned 90 degrees (pitch and roll were swapped): true fixes that
#define ROTATE_MPU true

// Flip a sign to -1.0 if the direction check shows the wrong response
const float PITCH_SIGN = 1.0;
const float ROLL_SIGN = 1.0;
const float CMD_PITCH_SIGN = 1.0;
const float CMD_ROLL_SIGN = 1.0;

const unsigned long LINK_TIMEOUT_MS = 500;
const unsigned long LOOP_US = 2000;  // 500 Hz
// ============================================

// Must be identical in the glove sketch
typedef struct __attribute__((packed)) {
  float pitch;
  float roll;
  uint16_t pressCount;
} Packet;

Packet rx = {0, 0, 0};
volatile unsigned long lastRxMs = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len == sizeof(Packet)) {
    memcpy(&rx, data, sizeof(Packet));
    lastRxMs = millis();
  }
}

// ---------- PWM (works on core 2.x and 3.x) ----------
#define PWM_FREQ 20000
#define PWM_BITS 8

void pwmBegin() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PIN[i], PWM_FREQ, PWM_BITS);
    ledcWrite(MOTOR_PIN[i], 0);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(MOTOR_PIN[i], i);
    ledcWrite(i, 0);
#endif
  }
}

float clamp01(float v) {
  if (v < 0) return 0;
  if (v > 1) return 1;
  return v;
}

void pwmWrite(int i, float v) {
  int duty = (int)(clamp01(v) * 255.0);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

// ---------- MPU6050 ----------
void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t readInt16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  ax = readInt16() / 16384.0;
  ay = readInt16() / 16384.0;
  az = readInt16() / 16384.0;
  readInt16();
  gx = readInt16() / 131.0;
  gy = readInt16() / 131.0;
  gz = readInt16() / 131.0;
  if (ROTATE_MPU) {   // MPU is turned 90 degrees: rotate the axes (accel + gyro together)
    float t;
    t = ax; ax = ay; ay = -t;
    t = gx; gx = gy; gy = -t;
  }
  return true;
}

// ---------- state ----------
enum State { DISARMED, TAKEOFF, FLYING, LANDING };
State state = DISARMED;

float pitch = 0, roll = 0;
float pitchOff = 0, rollOff = 0, gxBias = 0, gyBias = 0;
float thr = 0;
unsigned long lastLoopUs = 0;
unsigned long takeoffStartMs = 0;

void setup() {
  pwmBegin();   // FIRST THING: drive every motor pin low (before any delay)

  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x00);
  mpuWrite(0x1A, 0x03);
  mpuWrite(0x1B, 0x00);
  mpuWrite(0x1C, 0x00);

  Serial.println("Keep the drone flat and still for 2 seconds...");
  float sp = 0, sr = 0, sgx = 0, sgy = 0;
  int n = 0;
  for (int i = 0; i < 400; i++) {
    float ax, ay, az, gx, gy, gz;
    if (mpuRead(ax, ay, az, gx, gy, gz)) {
      sr += atan2(ay, az) * 180.0 / PI;
      sp += atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
      sgx += gx;
      sgy += gy;
      n++;
    }
    delay(5);
  }
  if (n == 0) { Serial.println("MPU not found! Check wires."); while (1) delay(1000); }
  rollOff = sr / n;
  pitchOff = sp / n;
  gxBias = sgx / n;
  gyBias = sgy / n;

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (1) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  lastLoopUs = micros();
  Serial.println(ENABLE_MOTORS ? "MOTORS ENABLED." : "Motors disabled (print only).");
  Serial.println("Ready. Press the takeoff button on the glove to arm.");
}

void loop() {
  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_US) return;
  float dt = (nowUs - lastLoopUs) / 1e6;
  lastLoopUs = nowUs;
  if (dt > 0.05) dt = 0.05;

  float ax, ay, az, gx, gy, gz;
  if (!mpuRead(ax, ay, az, gx, gy, gz)) return;

  float gyroP = gy - gyBias;   // deg/s
  float gyroR = gx - gxBias;
  float accRoll = atan2(ay, az) * 180.0 / PI - rollOff;
  float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI - pitchOff;
  roll = 0.98 * (roll + gyroR * dt) + 0.02 * accRoll;
  pitch = 0.98 * (pitch + gyroP * dt) + 0.02 * accPitch;

  // ----- tip-over cutoff -----
  if (state != DISARMED && (fabs(pitch) > TIP_OVER_DEG || fabs(roll) > TIP_OVER_DEG)) {
    state = DISARMED;
    thr = 0;
    Serial.println("TIPPED OVER -> motors off");
  }

  // ----- glove link -----
  Packet c;
  memcpy(&c, &rx, sizeof(Packet));
  bool link = (lastRxMs != 0) && (millis() - lastRxMs < LINK_TIMEOUT_MS);

  static bool synced = false;
  static uint16_t lastPress = 0;
  if (!link) {
    synced = false;                      // resync when the link comes back
    if (state == FLYING || state == TAKEOFF) {
      state = LANDING;
      Serial.println("LINK LOST -> landing");
    }
  } else if (!synced) {
    lastPress = c.pressCount;            // ignore old presses
    synced = true;
  } else if (c.pressCount != lastPress) {
    lastPress = c.pressCount;
    if (state == DISARMED) {
      if (fabs(pitch) < 20 && fabs(roll) < 20) {
        state = TAKEOFF;
        takeoffStartMs = millis();
        Serial.println("ARMED -> climbing (glove ignored)");
      } else {
        Serial.println("Not level, refusing to arm");
      }
    } else if (state == FLYING || state == TAKEOFF) {
      state = LANDING;
      Serial.println("Landing");
    }
  }

  if (state == TAKEOFF && millis() - takeoffStartMs >= TAKEOFF_MS) {
    state = FLYING;
    Serial.println("At hover height: glove control ON");
  }

  // ----- throttle ramp -----
  float target = (state == FLYING || state == TAKEOFF) ? HOVER_THROTTLE : 0.0;
  if (thr < target) thr = fminf(target, thr + RAMP_UP * dt);
  else if (thr > target) thr = fmaxf(target, thr - RAMP_DOWN * dt);
  if (state == LANDING && thr <= 0.0) {
    state = DISARMED;
    Serial.println("Disarmed");
  }

  // ----- controller + mixer -----
  float m[4] = {0, 0, 0, 0};
  float tp = 0, tr = 0;
  if (thr > 0.01) {
    if (link && state == FLYING) {   // glove only steers after the climb
      tp = CMD_PITCH_SIGN * c.pitch / GLOVE_MAX * MAX_TARGET_DEG;
      tr = CMD_ROLL_SIGN * c.roll / GLOVE_MAX * MAX_TARGET_DEG;
    }
    float up = PITCH_SIGN * (KP * (tp - pitch) - KD * gyroP);
    float ur = ROLL_SIGN * (KP * (tr - roll) - KD * gyroR);
    m[0] = thr + up - ur;   // front-right
    m[1] = thr + up + ur;   // front-left
    m[2] = thr - up + ur;   // rear-left
    m[3] = thr - up - ur;   // rear-right
    for (int i = 0; i < 4; i++) m[i] = clamp01(m[i]);
  }

  if (ENABLE_MOTORS) {
    for (int i = 0; i < 4; i++) pwmWrite(i, m[i]);
  }

  // ----- print 10 times a second -----
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    const char *names[] = {"DISARMED", "TAKEOFF", "FLYING", "LANDING"};
    Serial.print(names[state]);
    Serial.print(link ? " link ok" : " LINK LOST");
    Serial.print(" | glove P:"); Serial.print(c.pitch, 0);
    Serial.print(" R:"); Serial.print(c.roll, 0);
    Serial.print(" | drone P:"); Serial.print(pitch, 1);
    Serial.print(" R:"); Serial.print(roll, 1);
    Serial.print(" | FR FL RL RR %: ");
    for (int i = 0; i < 4; i++) {
      Serial.print((int)(m[i] * 100));
      Serial.print(" ");
    }
    Serial.println();
  }
}
