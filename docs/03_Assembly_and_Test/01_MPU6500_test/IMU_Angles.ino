#include <Wire.h>
#include <math.h>

// ===================== BOARD CONFIG =====================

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

// ===================== MPU CONFIG =====================

#define MPU_ADDR 0x68

#define REG_WHO_AM_I     0x75
#define REG_PWR_MGMT_1   0x6B
#define REG_ACCEL_CONFIG 0x1C
#define REG_GYRO_CONFIG  0x1B
#define REG_CONFIG       0x1A
#define REG_ACCEL_XOUT_H 0x3B

// ===================== DATA STRUCTURES =====================

struct ImuRaw {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

struct ImuData {
  float ax;
  float ay;
  float az;

  float gx;
  float gy;
  float gz;

  float roll;
  float pitch;
};

struct ImuOffset {
  float gx;
  float gy;
  float gz;

  float roll;
  float pitch;
};

ImuRaw raw;
ImuData imu;
ImuOffset offset;

// ===================== LOW LEVEL I2C =====================

void mpuWrite8(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.read();
}

// ===================== MPU DRIVER =====================

bool mpuBegin() {
  uint8_t who = mpuRead8(REG_WHO_AM_I);

  Serial.print("WHO_AM_I: 0x");
  Serial.println(who, HEX);

  if (who != 0x68 && who != 0x70) {
    return false;
  }

  mpuWrite8(REG_PWR_MGMT_1, 0x00);
  delay(100);

  // Gyro ±250 deg/s
  mpuWrite8(REG_GYRO_CONFIG, 0x00);

  // Accel ±2g
  mpuWrite8(REG_ACCEL_CONFIG, 0x00);

  // DLPF примерно 44 Hz для MPU6050
  mpuWrite8(REG_CONFIG, 0x03);

  return true;
}

void mpuReadRaw(ImuRaw &r) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 14);

  r.ax = (Wire.read() << 8) | Wire.read();
  r.ay = (Wire.read() << 8) | Wire.read();
  r.az = (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read(); // temperature skip

  r.gx = (Wire.read() << 8) | Wire.read();
  r.gy = (Wire.read() << 8) | Wire.read();
  r.gz = (Wire.read() << 8) | Wire.read();
}

void imuConvertRaw(const ImuRaw &r, ImuData &d) {
  d.ax = r.ax / 16384.0;
  d.ay = r.ay / 16384.0;
  d.az = r.az / 16384.0;

  d.gx = r.gx / 131.0 - offset.gx;
  d.gy = r.gy / 131.0 - offset.gy;
  d.gz = r.gz / 131.0 - offset.gz;

  float rollAcc  = atan2(d.ay, d.az) * 180.0 / PI;
  float pitchAcc = atan2(-d.ax, sqrt(d.ay * d.ay + d.az * d.az)) * 180.0 / PI;

  d.roll  = rollAcc  - offset.roll;
  d.pitch = pitchAcc - offset.pitch;
}

// ===================== CALIBRATION =====================

void imuCalibrate(uint16_t samples = 500) {
  Serial.println("Calibration start. Keep board still.");

  float sumGx = 0;
  float sumGy = 0;
  float sumGz = 0;
  float sumRoll = 0;
  float sumPitch = 0;

  ImuRaw r;

  for (uint16_t i = 0; i < samples; i++) {
    mpuReadRaw(r);

    float ax = r.ax / 16384.0;
    float ay = r.ay / 16384.0;
    float az = r.az / 16384.0;

    float gx = r.gx / 131.0;
    float gy = r.gy / 131.0;
    float gz = r.gz / 131.0;

    float roll  = atan2(ay, az) * 180.0 / PI;
    float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

    sumGx += gx;
    sumGy += gy;
    sumGz += gz;
    sumRoll += roll;
    sumPitch += pitch;

    delay(3);
  }

  offset.gx = sumGx / samples;
  offset.gy = sumGy / samples;
  offset.gz = sumGz / samples;

  offset.roll  = sumRoll / samples;
  offset.pitch = sumPitch / samples;

  Serial.println("Calibration done.");

  Serial.print("gyroOffset X/Y/Z: ");
  Serial.print(offset.gx, 3);
  Serial.print(" / ");
  Serial.print(offset.gy, 3);
  Serial.print(" / ");
  Serial.println(offset.gz, 3);

  Serial.print("angleOffset roll/pitch: ");
  Serial.print(offset.roll, 3);
  Serial.print(" / ");
  Serial.println(offset.pitch, 3);
}

// ===================== OUTPUT =====================

void imuPrint(const ImuData &d) {
  Serial.print("AX:");
  Serial.print(d.ax, 3);

  Serial.print("\tAY:");
  Serial.print(d.ay, 3);

  Serial.print("\tAZ:");
  Serial.print(d.az, 3);

  Serial.print("\tROLL:");
  Serial.print(d.roll, 2);

  Serial.print("\tPITCH:");
  Serial.print(d.pitch, 2);

  Serial.print("\tGX:");
  Serial.print(d.gx, 2);

  Serial.print("\tGY:");
  Serial.print(d.gy, 2);

  Serial.print("\tGZ:");
  Serial.println(d.gz, 2);
}

// ===================== ARDUINO MAIN =====================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("MPU direct angle test");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (!mpuBegin()) {
    Serial.println("MPU not found!");
    while (1) {
      delay(500);
    }
  }

  imuCalibrate(500);
}

void loop() {
  mpuReadRaw(raw);
  imuConvertRaw(raw, imu);
  imuPrint(imu);

  delay(20); // 50 Hz вывод
}