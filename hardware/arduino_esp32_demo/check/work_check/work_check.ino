#include <Wire.h>

#define BUTTON_PIN 4

void scanI2C() {
  Serial.println("\nI2C Scanner - Testing GY-87 Module (ESP32)\n");
  byte count = 0;

  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("Device found at address: 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      count++;
    }
  }

  if (count == 0)
    Serial.println("No I2C devices found!");
  else
    Serial.println("Scan complete!");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(200); // let GPIO2 strapping settle after boot

  // ESP32 I2C pins: SDA=21, SCL=22 (default)
  Wire.begin(21, 22);

  Serial.print("Button pin initial state: ");
  Serial.println(digitalRead(BUTTON_PIN) ? "HIGH" : "LOW");

  scanI2C();
}

void loop() {
  static bool lastState = digitalRead(BUTTON_PIN);
  bool currentState = digitalRead(BUTTON_PIN);

  if (currentState != lastState) {
    Serial.print("Button pin state: ");
    Serial.println(currentState ? "HIGH" : "LOW");
  }

  if (lastState == HIGH && currentState == LOW) {
    delay(50); // debounce
    if (digitalRead(BUTTON_PIN) == LOW) {
      scanI2C();
    }
  }

  lastState = currentState;
}
