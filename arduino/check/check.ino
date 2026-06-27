#include <Wire.h>

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  // ESP32 I2C pins: SDA=21, SCL=22 (default)
  Wire.begin(21, 22);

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

void loop() {}
