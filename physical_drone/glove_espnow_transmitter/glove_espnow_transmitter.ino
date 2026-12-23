// GLOVE sketch: your old code, with WiFi/UDP replaced by ESP-NOW to the drone.
// Board: ESP32 Dev Module. Works on Arduino ESP32 core 2.x and 3.x.
// Do NOT connect the glove to a WiFi router any more: ESP-NOW needs the default channel.

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <math.h>

// Drone ESP32-C3 MAC address
uint8_t droneMac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; 

#define MPU_ADDR 0x68
#define CALIB_PIN 4     // calibration button
#define TAKEOFF_PIN 18  // takeoff / land button
#define DEADZONE 15.0
#define MAX_TILT 75.0

// Must be identical in the drone's receiver sketch
typedef struct __attribute__((packed)) {
  float pitch;
  float roll;
  uint16_t pressCount;  // goes up by 1 every time the takeoff/land button is pressed
} Packet;

int16_t AcX, AcY, AcZ, GyX, GyY, GyZ;

float filteredPitch = 0, filteredRoll = 0;
float pitchOffset = 0, rollOffset = 0;
float gyroXoff = 0, gyroYoff = 0;
unsigned long previousTime = 0;

bool lastCalib = HIGH, lastTakeoff = HIGH;
unsigned long lastCalibPress = 0, lastTakeoffPress = 0;
uint16_t pressCount = 0;

int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  if (Wire.available() < 14) return false;
  AcX = read16();
  AcY = read16();
  AcZ = read16();
  read16();  // skip temperature
  GyX = read16();
  GyY = read16();
  GyZ = read16();
  return true;
}

void accelAngles(float& pitch, float& roll) {
  roll = atan2((float)AcY, sqrt((float)AcX * AcX + (float)AcZ * AcZ)) * 180.0 / PI;
  pitch = atan2((float)-AcX, sqrt((float)AcY * AcY + (float)AcZ * AcZ)) * 180.0 / PI;
}

void calibrate() {
  Serial.println("Calibrating... keep the glove flat and still");
  float sumP = 0, sumR = 0, sumGx = 0, sumGy = 0;
  int n = 0;
  for (int i = 0; i < 100; i++) {
    if (readMPU()) {
      float p, r;
      accelAngles(p, r);
      sumP += p;
      sumR += r;
      sumGx += GyX;
      sumGy += GyY;
      n++;
    }
    delay(20);
  }
  if (n > 0) {
    pitchOffset = sumP / n;
    rollOffset = sumR / n;
    gyroXoff = sumGx / n;
    gyroYoff = sumGy / n;
  }
  filteredPitch = 0;
  filteredRoll = 0;
  previousTime = micros();
  Serial.println("Calibration done");
}

void setup() {
  Serial.begin(115200);
  pinMode(CALIB_PIN, INPUT_PULLUP);
  pinMode(TAKEOFF_PIN, INPUT_PULLUP);
  lastCalib = digitalRead(CALIB_PIN);
  lastTakeoff = digitalRead(TAKEOFF_PIN);

  // ESP-NOW instead of WiFi + UDP
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (1) delay(1000);
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, droneMac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add drone as peer");
    while (1) delay(1000);
  }
  Serial.println("ESP-NOW ready");

  Wire.begin(21, 22);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);  // wake up MPU6050
  Wire.endTransmission(true);

  delay(1000);
  calibrate();
}

void loop() {
  bool calib = digitalRead(CALIB_PIN);
  if (calib == LOW && lastCalib == HIGH && millis() - lastCalibPress > 300) {
    lastCalibPress = millis();
    calibrate();
  }
  lastCalib = calib;

  bool tk = digitalRead(TAKEOFF_PIN);
  if (tk == LOW && lastTakeoff == HIGH && millis() - lastTakeoffPress > 400) {
    lastTakeoffPress = millis();
    pressCount++;  // the drone reacts to every change of this number
    Serial.println("Takeoff/land button pressed");
  }
  lastTakeoff = tk;

  if (!readMPU()) return;

  float pitch, roll;
  accelAngles(pitch, roll);
  pitch -= pitchOffset;
  roll -= rollOffset;

  unsigned long now = micros();
  float dt = (now - previousTime) / 1000000.0;
  previousTime = now;

  if (dt > 0 && dt < 0.5) {
    float gyroPitchRate = (GyY - gyroYoff) / 131.0;
    float gyroRollRate = (GyX - gyroXoff) / 131.0;
    float tau = 0.5;
    float alpha = tau / (tau + dt);
    filteredPitch = alpha * (filteredPitch + gyroPitchRate * dt) + (1 - alpha) * pitch;
    filteredRoll = alpha * (filteredRoll + gyroRollRate * dt) + (1 - alpha) * roll;
  } else {
    filteredPitch = pitch;
    filteredRoll = roll;
  }

  float pitchCommand = (fabs(filteredPitch) <= DEADZONE) ? 0 : filteredPitch;
  float rollCommand = (fabs(filteredRoll) <= DEADZONE) ? 0 : filteredRoll;
  pitchCommand = constrain(pitchCommand, -MAX_TILT, MAX_TILT);
  rollCommand = constrain(rollCommand, -MAX_TILT, MAX_TILT);

  Serial.print("Sent pitch: ");
  Serial.print(pitchCommand, 1);
  Serial.print(" | roll: ");
  Serial.print(rollCommand, 1);
  Serial.print(" | presses: ");
  Serial.println(pressCount);

  Packet p;
  p.pitch = pitchCommand;
  p.roll = rollCommand;
  p.pressCount = pressCount;
  esp_now_send(droneMac, (uint8_t *)&p, sizeof(p));

  delay(50);  // 20 packets per second, same as before
}
