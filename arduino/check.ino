#include <Wire.h>

void setup() {
  Serial.begin(115200);
  Wire.begin(); // SDA=2

  Serial.println("\nI2C
  byte count = 0;

  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmissi
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("Devi
      if (addr < 16) Serial.print("0");
      Serial.println(add
      count++;
    }
  }

  if (count == 0)
    Serial.println("No I
  else
    Serial.println("Done
}

void loop() {}
