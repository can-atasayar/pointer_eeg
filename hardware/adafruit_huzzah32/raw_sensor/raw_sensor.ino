#include <Wire.h>

#define LSM6DSOX_ADDR 0x6A
#define LIS3MDL_ADDR  0x1C

#define BUTTON_PIN      4   // A5 - button signal, INPUT_PULLUP
#define BUTTON_GND_PIN  27  // A10 - driven LOW, acts as button's ground leg

// LSM6DSOX: default full-scale ranges configu

red below: accel +/-2g, gyro +/-250 dps
#define ACCEL_SCALE 16393.0  // LSB/g  (0.061 mg/LSB @ +/-2g)
#define GYRO_SCALE  114.2857 // LSB/(deg/s) (8.75 mdps/LSB @ +/-250dps)


// LIS3MDL: configured below for +/-4 gauss
#define MAG_SCALE 6842.0 // LSB/gauss

#define SAMPLE_INTERVAL_US 10000 // 100 Hz

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1, (uint8_t)true);
  return Wire.read();
}

void initLSM6DSOX() {
  writeReg(LSM6DSOX_ADDR, 0x10, 0x60); // CTRL1_XL: 416Hz, +/-2g
  writeReg(LSM6DSOX_ADDR, 0x11, 0x60); // CTRL2_G:  416Hz, +/-250dps
}

void initLIS3MDL() {
  writeReg(LIS3MDL_ADDR, 0x20, 0x7C); // CTRL_REG1: UHP XY, 80Hz
  writeReg(LIS3MDL_ADDR, 0x21, 0x00); // CTRL_REG2: +/-4 gauss
  writeReg(LIS3MDL_ADDR, 0x22, 0x00); // CTRL_REG3: continuous-conversion mode
  writeReg(LIS3MDL_ADDR, 0x23, 0x0C); // CTRL_REG4: UHP Z
}

void readLSM6DSOX(float &ax, float &ay, float &az,
                   float &gx, float &gy, float &gz) {
  Wire.beginTransmission(LSM6DSOX_ADDR);
  Wire.write(0x22); // OUTX_L_G - gyro then accel, auto-increments
  Wire.endTransmission(false);
  Wire.requestFrom(LSM6DSOX_ADDR, (uint8_t)12, (uint8_t)true);

  int16_t rawGx = Wire.read() | (Wire.read() << 8);
  int16_t rawGy = Wire.read() | (Wire.read() << 8);
  int16_t rawGz = Wire.read() | (Wire.read() << 8);
  int16_t rawAx = Wire.read() | (Wire.read() << 8);
  int16_t rawAy = Wire.read() | (Wire.read() << 8);
  int16_t rawAz = Wire.read() | (Wire.read() << 8);

  ax = rawAx / ACCEL_SCALE;
  ay = rawAy / ACCEL_SCALE;
  az = rawAz / ACCEL_SCALE;
  gx = rawGx / GYRO_SCALE;
  gy = rawGy / GYRO_SCALE;
  gz = rawGz / GYRO_SCALE;
}

void readLIS3MDL(float &mx, float &my, float &mz) {
  Wire.beginTransmission(LIS3MDL_ADDR);
  Wire.write(0x28 | 0x80); // OUT_X_L with auto-increment bit set
  Wire.endTransmission(false);
  Wire.requestFrom(LIS3MDL_ADDR, (uint8_t)6, (uint8_t)true);

  int16_t rawMx = Wire.read() | (Wire.read() << 8);
  int16_t rawMy = Wire.read() | (Wire.read() << 8);
  int16_t rawMz = Wire.read() | (Wire.read() << 8);

  mx = rawMx / MAG_SCALE;
  my = rawMy / MAG_SCALE;
  mz = rawMz / MAG_SCALE;
}

unsigned long lastSampleAt = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(BUTTON_GND_PIN, OUTPUT);
  digitalWrite(BUTTON_GND_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(23, 22); // HUZZAH32 default SDA/SCL

  initLSM6DSOX();
  initLIS3MDL();

  uint8_t whoAmIXL = readReg(LSM6DSOX_ADDR, 0x0F);
  uint8_t whoAmIMag = readReg(LIS3MDL_ADDR, 0x0F);
  Serial.print("# LSM6DSOX WHO_AM_I=0x"); Serial.print(whoAmIXL, HEX);
  Serial.print(" (expect 0x6C)  LIS3MDL WHO_AM_I=0x"); Serial.print(whoAmIMag, HEX);
  Serial.println(" (expect 0x3D)");

  Serial.println("t_us,ax,ay,az,gx,gy,gz,mx,my,mz,button");
  lastSampleAt = micros();
}

void loop() {
  unsigned long now = micros();
  if (now - lastSampleAt < SAMPLE_INTERVAL_US) return;
  lastSampleAt = now;

  float ax, ay, az, gx, gy, gz, mx, my, mz;
  readLSM6DSOX(ax, ay, az, gx, gy, gz);
  readLIS3MDL(mx, my, mz);
  int button = digitalRead(BUTTON_PIN);

  Serial.print(now); Serial.print(",");
  Serial.print(ax, 4); Serial.print(",");
  Serial.print(ay, 4); Serial.print(",");
  Serial.print(az, 4); Serial.print(",");
  Serial.print(gx, 3); Serial.print(",");
  Serial.print(gy, 3); Serial.print(",");
  Serial.print(gz, 3); Serial.print(",");
  Serial.print(mx, 4); Serial.print(",");
  Serial.print(my, 4); Serial.print(",");
  Serial.print(mz, 4); Serial.print(",");
  Serial.println(button);
}
