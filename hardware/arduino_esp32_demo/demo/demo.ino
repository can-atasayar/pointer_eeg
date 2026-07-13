#include <Wire.h>

#define MPU_ADDR 0x68
#define BUTTON_PIN 4

// default full-scale ranges: accel ±2g, gyro ±250°/s
#define ACCEL_SCALE 16384.0
#define GYRO_SCALE  131.0

#define SAMPLE_INTERVAL_US 10000 // 100 Hz

void initMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // wake up
  Wire.endTransmission();
}

void readMPU(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // start of accel registers
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true); // accel + temp + gyro = 14 bytes

  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // skip temperature
  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();

  ax = rawAx / ACCEL_SCALE;
  ay = rawAy / ACCEL_SCALE;
  az = rawAz / ACCEL_SCALE;
  gx = rawGx / GYRO_SCALE;
  gy = rawGy / GYRO_SCALE;
  gz = rawGz / GYRO_SCALE;
}

unsigned long lastSampleAt = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(200); // let GPIO2 strapping settle after boot

  Wire.begin(21, 22);
  initMPU();

  Serial.println("t_us,ax,ay,az,gx,gy,gz,button");
  lastSampleAt = micros();
}

void loop() {
  unsigned long now = micros();
  if (now - lastSampleAt < SAMPLE_INTERVAL_US) return;
  lastSampleAt = now;

  float ax, ay, az, gx, gy, gz;
  readMPU(ax, ay, az, gx, gy, gz);
  int button = digitalRead(BUTTON_PIN);

  Serial.print(now); Serial.print(",");
  Serial.print(ax, 4); Serial.print(",");
  Serial.print(ay, 4); Serial.print(",");
  Serial.print(az, 4); Serial.print(",");
  Serial.print(gx, 3); Serial.print(",");
  Serial.print(gy, 3); Serial.print(",");
  Serial.print(gz, 3); Serial.print(",");
  Serial.println(button);
}
