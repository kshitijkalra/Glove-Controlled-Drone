// AUTOMATIC MOTOR TEST for the drone's ESP32-C3. REMOVE ALL PROPELLERS.
// Motor outputs are enabled by default. For a dry run set ENABLE_MOTORS false.
// If propellers are fitted, disconnect motor power and do not run a powered test.
// Spins each motor alone at the configured test power for 1.5 s, in this order:
//   1 front-right (GPIO 0), 2 front-left (GPIO 1), 3 rear-left (GPIO 5), 4 rear-right (GPIO 6)
// How to run: flash over USB, UNPLUG USB, then connect the battery.
// After 5 seconds the motors spin one at a time, and the whole round repeats.
// Watch which motor spins and which way (mark the shaft). Works on core 2.x and 3.x.

const int MOTOR_PIN[4] = {0, 1, 5, 6};
const char *NAMES[4] = {"front-right", "front-left", "rear-left", "rear-right"};

#define ENABLE_MOTORS true  // false = serial-only dry run with PWM held at zero
#define PWM_FREQ 10000
#define PWM_BITS 8
#define TEST_POWER 1  // 100 percent duty; original tested setting. PROPS MUST BE OFF.

void pwmWrite(int i, float v) {
  int duty = ENABLE_MOTORS ? (int)(v * 255) : 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PIN[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(MOTOR_PIN[i], i);
#endif
    pwmWrite(i, 0);
  }
  delay(5000);   // time to unplug USB and connect the battery
}

void loop() {
  for (int i = 0; i < 4; i++) {
    Serial.print("Motor ");
    Serial.print(i + 1);
    Serial.print(" (");
    Serial.print(NAMES[i]);
    Serial.println(ENABLE_MOTORS ? ") spinning" : ") output disabled");
    pwmWrite(i, TEST_POWER);
    delay(1500);
    pwmWrite(i, 0);
    delay(1500);
  }
  Serial.println("Round done");
  delay(3000);
}