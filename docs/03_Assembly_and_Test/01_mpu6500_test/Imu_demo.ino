#include <Wire.h>
#include <math.h>

#define BOARD_C3_TEST 1
// #define BOARD_S3_FINAL 1

#if BOARD_C3_TEST
  #define SDA_PIN 4
  #define SCL_PIN 5
  #define INT_PIN 6
#endif

#if BOARD_S3_FINAL
  #define SDA_PIN 8
  #define SCL_PIN 9
  #define INT_PIN 10
#endif

#define MPU_ADDR 0x68

#define REG_PWR_MGMT_1 0x6B
#define REG_ACCEL_XOUT_H 0x3B
#define REG_WHO_AM_I 0x75

int16_t axRaw, ayRaw, azRaw;
int16_t gxRaw, gyRaw, gzRaw;

float ax, ay, az;
float gx, gy, gz;

float rollAcc, pitchAcc;

void writeMPU(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t readMPU8(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.read();
}

void readMPUData() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 14);

  axRaw = (Wire.read() << 8) | Wire.read();
  ayRaw = (Wire.read() << 8) | Wire.read();
  azRaw = (Wire.read() << 8) | Wire.read();

  Wire.read(); Wire.read(); // temperature, пока пропускаем

  gxRaw = (Wire.read() << 8) | Wire.read();
  gyRaw = (Wire.read() << 8) | Wire.read();
  gzRaw = (Wire.read() << 8) | Wire.read();
}

void setupMPU() {
  writeMPU(REG_PWR_MGMT_1, 0x00);
  delay(100);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("MPU direct register test");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  uint8_t who = readMPU8(REG_WHO_AM_I);

  Serial.print("WHO_AM_I: 0x");
  Serial.println(who, HEX);

  setupMPU();
}

void loop() {
  readMPUData();

  ax = axRaw / 16384.0;
  ay = ayRaw / 16384.0;
  az = azRaw / 16384.0;

  gx = gxRaw / 131.0;
  gy = gyRaw / 131.0;
  gz = gzRaw / 131.0;

  rollAcc  = atan2(ay, az) * 180.0 / PI;
  pitchAcc = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

  Serial.print("AX:");
  Serial.print(ax, 3);
  Serial.print("\tAY:");
  Serial.print(ay, 3);
  Serial.print("\tAZ:");
  Serial.print(az, 3);

  Serial.print("\tROLL:");
  Serial.print(rollAcc, 1);

  Serial.print("\tPITCH:");
  Serial.print(pitchAcc, 1);

  Serial.print("\tGX:");
  Serial.print(gx, 1);
  Serial.print("\tGY:");
  Serial.print(gy, 1);
  Serial.print("\tGZ:");
  Serial.println(gz, 1);

  delay(50);
}
