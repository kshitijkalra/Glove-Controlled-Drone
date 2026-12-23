// STEP 1: upload this to the DRONE's ESP32-C3 SuperMini.
// Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled.
// Open Serial Monitor at 115200 and copy the MAC address it prints.

#include <WiFi.h>

void setup() {
  Serial.begin(115200);
  delay(2000);
  WiFi.mode(WIFI_STA);
  delay(500);
}

void loop() {
  Serial.print("Drone MAC: ");
  Serial.println(WiFi.macAddress());
  delay(2000);
}
