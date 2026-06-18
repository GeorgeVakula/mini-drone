#include <Wire.h>
#include <math.h>

// ===================== BOARD CONFIG =====================

#define BOARD_C3_TEST 1
// #define BOARD_S3_FINAL 1

#if BOARD_C3_TEST
  #define SDA_PIN 4
  #define SCL_PIN 5
#endif

#if BOARD_S3_FINAL
  #define SDA_PIN 8
  #define SCL_PIN 9
#endif

// ===================== PERIODS =====================

#define IMU_PERIOD_US        2500   // 400 Гц
#define BARO_PERIOD_MS       20     // 50 Гц
#define DEBUG_PERIOD_MS      100    // 10 Гц
#define BARO_WINDOW_SAMPLES  3      // 3 баро-замера = окно ~60 мс

// ===================== ADDRESSES =====================

#define MPU_ADDR 0x68
#define BMP_ADDR 0x76

// ===================== MPU REGISTERS =====================

#define MPU_REG_WHO_AM_I     0x75
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_ACCEL_XOUT_H 0x3B

// ===================== BMP280 REGISTERS =====================

#define BMP_REG_ID        0xD0
#define BMP_REG_CTRL_MEAS 0xF4
#define BMP_REG_CONFIG    0xF5
#define BMP_REG_PRESS_MSB 0xF7
#define BMP_REG_CALIB     0x88

// ===================== STATES =====================

enum SensorState {
  SENSOR_INVALID,
  SENSOR_STILL,
  SENSOR_MOVE_UP,
  SENSOR_MOVE_DOWN,
  SENSOR_NOISE
};

enum AltDecision {
  DECISION_NONE,
  DECISION_REAL_UP,
  DECISION_REAL_DOWN,
  DECISION_BARO_DRIFT,
  DECISION_FULL_STILL,
  DECISION_IMU_ONLY,
  DECISION_NOISE
};

// ===================== STRUCTURES =====================

struct ImuRaw {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

struct ImuData {
  float ax, ay, az;          // g
  float gx, gy, gz;          // deg/s
  float roll, pitch;         // degrees
  float verticalAccelG;      // g, примерно вертикальное ускорение без 1g
};

struct ImuOffset {
  float gx, gy, gz;
  float roll, pitch;
};

struct BmpCalib {
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
};

struct BmpRaw {
  int32_t adc_T;
  int32_t adc_P;
};

struct BmpData {
  float temperature;
  float pressure;
  float rawAltitude;
  float relativeAltitude;
};

struct AltitudeWindow {
  float baroDeltaSum;
  float imuVerticalSum;
  float imuVerticalAbsSum;

  uint16_t imuSamples;
  uint8_t baroSamples;
};

ImuRaw imuRaw;
ImuData imu;
ImuOffset imuOffset;

BmpCalib bmpCalib;
BmpRaw bmpRaw;
BmpData bmp;

AltitudeWindow altWindow;

int32_t bmp_t_fine = 0;

float seaLevelPressure = 101325.0;
float baroZero = 0.0;
float lastBaroRelativeAltitude = 0.0;
float altitudeEstimate = 0.0;

AltDecision lastDecision = DECISION_NONE;

unsigned long lastImuTime = 0;
unsigned long lastBaroTime = 0;
unsigned long lastDebugTime = 0;

// ===================== LOW LEVEL I2C =====================

void write8(uint8_t addr, uint8_t reg, uint8_t data) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t read8(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

uint16_t read16LE(uint8_t addr, uint8_t reg) {
  uint8_t lsb = read8(addr, reg);
  uint8_t msb = read8(addr, reg + 1);
  return ((uint16_t)msb << 8) | lsb;
}

int16_t readS16LE(uint8_t addr, uint8_t reg) {
  return (int16_t)read16LE(addr, reg);
}

// ===================== MPU =====================

bool mpuBegin() {
  uint8_t who = read8(MPU_ADDR, MPU_REG_WHO_AM_I);

  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  if (who != 0x68 && who != 0x70) {
    return false;
  }

  write8(MPU_ADDR, MPU_REG_PWR_MGMT_1, 0x00);
  delay(100);

  write8(MPU_ADDR, MPU_REG_GYRO_CONFIG, 0x00);   // ±250 deg/s
  write8(MPU_ADDR, MPU_REG_ACCEL_CONFIG, 0x00);  // ±2g
  write8(MPU_ADDR, MPU_REG_CONFIG, 0x03);        // DLPF

  return true;
}

void mpuReadRaw(ImuRaw &r) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, (uint8_t)14);

  r.ax = (Wire.read() << 8) | Wire.read();
  r.ay = (Wire.read() << 8) | Wire.read();
  r.az = (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read(); // temperature skip

  r.gx = (Wire.read() << 8) | Wire.read();
  r.gy = (Wire.read() << 8) | Wire.read();
  r.gz = (Wire.read() << 8) | Wire.read();
}

void imuConvert(const ImuRaw &r, ImuData &d) {
  d.ax = r.ax / 16384.0;
  d.ay = r.ay / 16384.0;
  d.az = r.az / 16384.0;

  d.gx = r.gx / 131.0 - imuOffset.gx;
  d.gy = r.gy / 131.0 - imuOffset.gy;
  d.gz = r.gz / 131.0 - imuOffset.gz;

  float rollAcc  = atan2(d.ay, d.az) * 180.0 / PI;
  float pitchAcc = atan2(-d.ax, sqrt(d.ay * d.ay + d.az * d.az)) * 180.0 / PI;

  d.roll  = rollAcc  - imuOffset.roll;
  d.pitch = pitchAcc - imuOffset.pitch;

  float rollRad  = d.roll * PI / 180.0;
  float pitchRad = d.pitch * PI / 180.0;

  float verticalG =
      d.ax * (-sin(pitchRad)) +
      d.ay * (sin(rollRad) * cos(pitchRad)) +
      d.az * (cos(rollRad) * cos(pitchRad));

  d.verticalAccelG = verticalG - 1.0;
}

void imuCalibrate(uint16_t samples = 500) {
  Serial.println("IMU calibration. Keep board still.");

  float sumGx = 0, sumGy = 0, sumGz = 0;
  float sumRoll = 0, sumPitch = 0;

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

  imuOffset.gx = sumGx / samples;
  imuOffset.gy = sumGy / samples;
  imuOffset.gz = sumGz / samples;
  imuOffset.roll = sumRoll / samples;
  imuOffset.pitch = sumPitch / samples;

  Serial.println("IMU calibration done.");
}

// ===================== BMP280 =====================

bool bmpBegin() {
  uint8_t id = read8(BMP_ADDR, BMP_REG_ID);

  Serial.print("BMP280 ID: 0x");
  Serial.println(id, HEX);

  if (id != 0x58) {
    return false;
  }

  bmpCalib.dig_T1 = read16LE(BMP_ADDR, BMP_REG_CALIB + 0);
  bmpCalib.dig_T2 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 2);
  bmpCalib.dig_T3 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 4);

  bmpCalib.dig_P1 = read16LE(BMP_ADDR, BMP_REG_CALIB + 6);
  bmpCalib.dig_P2 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 8);
  bmpCalib.dig_P3 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 10);
  bmpCalib.dig_P4 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 12);
  bmpCalib.dig_P5 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 14);
  bmpCalib.dig_P6 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 16);
  bmpCalib.dig_P7 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 18);
  bmpCalib.dig_P8 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 20);
  bmpCalib.dig_P9 = readS16LE(BMP_ADDR, BMP_REG_CALIB + 22);

  // standby 62.5 ms, filter x4
  write8(BMP_ADDR, BMP_REG_CONFIG, 0b00101100);

  // temp oversampling x2, pressure oversampling x4, normal mode
  write8(BMP_ADDR, BMP_REG_CTRL_MEAS, 0b01010111);

  delay(100);
  return true;
}

void bmpReadRaw(BmpRaw &r) {
  Wire.beginTransmission(BMP_ADDR);
  Wire.write(BMP_REG_PRESS_MSB);
  Wire.endTransmission(false);

  Wire.requestFrom(BMP_ADDR, (uint8_t)6);

  uint8_t p_msb = Wire.read();
  uint8_t p_lsb = Wire.read();
  uint8_t p_xlsb = Wire.read();

  uint8_t t_msb = Wire.read();
  uint8_t t_lsb = Wire.read();
  uint8_t t_xlsb = Wire.read();

  r.adc_P = ((int32_t)p_msb << 12) | ((int32_t)p_lsb << 4) | (p_xlsb >> 4);
  r.adc_T = ((int32_t)t_msb << 12) | ((int32_t)t_lsb << 4) | (t_xlsb >> 4);
}

float bmpCompensateTemperature(int32_t adc_T) {
  int32_t var1, var2;

  var1 = ((((adc_T >> 3) - ((int32_t)bmpCalib.dig_T1 << 1))) *
          ((int32_t)bmpCalib.dig_T2)) >> 11;

  var2 = (((((adc_T >> 4) - ((int32_t)bmpCalib.dig_T1)) *
            ((adc_T >> 4) - ((int32_t)bmpCalib.dig_T1))) >> 12) *
          ((int32_t)bmpCalib.dig_T3)) >> 14;

  bmp_t_fine = var1 + var2;

  float T = (bmp_t_fine * 5 + 128) >> 8;
  return T / 100.0;
}

float bmpCompensatePressure(int32_t adc_P) {
  int64_t var1, var2, p;

  var1 = ((int64_t)bmp_t_fine) - 128000;
  var2 = var1 * var1 * (int64_t)bmpCalib.dig_P6;
  var2 = var2 + ((var1 * (int64_t)bmpCalib.dig_P5) << 17);
  var2 = var2 + (((int64_t)bmpCalib.dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)bmpCalib.dig_P3) >> 8) +
         ((var1 * (int64_t)bmpCalib.dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) *
         ((int64_t)bmpCalib.dig_P1) >> 33;

  if (var1 == 0) return 0;

  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)bmpCalib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)bmpCalib.dig_P8) * p) >> 19;

  p = ((p + var1 + var2) >> 8) + (((int64_t)bmpCalib.dig_P7) << 4);

  return (float)p / 256.0;
}

float pressureToAltitude(float pressurePa) {
  return 44330.0 * (1.0 - pow(pressurePa / seaLevelPressure, 0.1903));
}

void bmpUpdate(BmpData &d) {
  bmpReadRaw(bmpRaw);

  d.temperature = bmpCompensateTemperature(bmpRaw.adc_T);
  d.pressure = bmpCompensatePressure(bmpRaw.adc_P);
  d.rawAltitude = pressureToAltitude(d.pressure);
  d.relativeAltitude = d.rawAltitude - baroZero;
}

void bmpCalibrateZero(uint16_t samples = 100) {
  Serial.println("BMP zero calibration.");

  float sumAlt = 0;

  for (uint16_t i = 0; i < samples; i++) {
    bmpUpdate(bmp);
    sumAlt += bmp.rawAltitude;
    delay(20);
  }

  baroZero = sumAlt / samples;
  bmpUpdate(bmp);

  lastBaroRelativeAltitude = bmp.relativeAltitude;
  altitudeEstimate = 0.0;

  Serial.print("Baro zero: ");
  Serial.println(baroZero, 3);
}

// ===================== ALTITUDE WINDOW =====================

void resetAltitudeWindow() {
  altWindow.baroDeltaSum = 0.0;
  altWindow.imuVerticalSum = 0.0;
  altWindow.imuVerticalAbsSum = 0.0;
  altWindow.imuSamples = 0;
  altWindow.baroSamples = 0;
}

void accumulateImuEvidence() {
  altWindow.imuVerticalSum += imu.verticalAccelG;
  altWindow.imuVerticalAbsSum += abs(imu.verticalAccelG);
  altWindow.imuSamples++;
}

SensorState classifyImuWindow() {
  if (altWindow.imuSamples == 0) return SENSOR_INVALID;

  float mean = altWindow.imuVerticalSum / altWindow.imuSamples;
  float absMean = altWindow.imuVerticalAbsSum / altWindow.imuSamples;

  const float imuStillThreshold = 0.020; // g
  const float imuMoveThreshold  = 0.045; // g

  if (absMean < imuStillThreshold) {
    return SENSOR_STILL;
  }

  if (mean > imuMoveThreshold) {
    return SENSOR_MOVE_UP;
  }

  if (mean < -imuMoveThreshold) {
    return SENSOR_MOVE_DOWN;
  }

  return SENSOR_NOISE;
}

SensorState classifyBaroWindow() {
  const float baroStillThreshold = 0.015; // м
  const float baroMoveThreshold  = 0.035; // м

  if (abs(altWindow.baroDeltaSum) < baroStillThreshold) {
    return SENSOR_STILL;
  }

  if (altWindow.baroDeltaSum > baroMoveThreshold) {
    return SENSOR_MOVE_UP;
  }

  if (altWindow.baroDeltaSum < -baroMoveThreshold) {
    return SENSOR_MOVE_DOWN;
  }

  return SENSOR_NOISE;
}

void processAltitudeWindow() {
  SensorState imuState = classifyImuWindow();
  SensorState baroState = classifyBaroWindow();

  lastDecision = DECISION_NONE;

  if (imuState == SENSOR_MOVE_UP && baroState == SENSOR_MOVE_UP) {
    altitudeEstimate += altWindow.baroDeltaSum;
    lastDecision = DECISION_REAL_UP;
  }
  else if (imuState == SENSOR_MOVE_DOWN && baroState == SENSOR_MOVE_DOWN) {
    altitudeEstimate += altWindow.baroDeltaSum;
    lastDecision = DECISION_REAL_DOWN;
  }
  else if (imuState == SENSOR_STILL && baroState == SENSOR_STILL) {
    lastDecision = DECISION_FULL_STILL;
  }
  else if (imuState == SENSOR_STILL &&
          (baroState == SENSOR_MOVE_UP || baroState == SENSOR_MOVE_DOWN)) {
    // Барометр изменился, IMU говорит что движения не было.
    // Значит переносим этот сдвиг в барометрический ноль.
    baroZero += altWindow.baroDeltaSum;
    lastDecision = DECISION_BARO_DRIFT;
  }
  else if ((imuState == SENSOR_MOVE_UP || imuState == SENSOR_MOVE_DOWN) &&
           baroState == SENSOR_STILL) {
    // IMU видел короткий всплеск, барометр не подтвердил.
    // Пока ничего не меняем.
    lastDecision = DECISION_IMU_ONLY;
  }
  else {
    lastDecision = DECISION_NOISE;
  }

  resetAltitudeWindow();
}

void updateBaroWindow() {
  bmpUpdate(bmp);

  float baroDelta = bmp.relativeAltitude - lastBaroRelativeAltitude;

  altWindow.baroDeltaSum += baroDelta;
  altWindow.baroSamples++;

  lastBaroRelativeAltitude = bmp.relativeAltitude;

  if (altWindow.baroSamples >= BARO_WINDOW_SAMPLES) {
    processAltitudeWindow();
  }
}

// ===================== DEBUG =====================

const char* stateName(SensorState s) {
  switch (s) {
    case SENSOR_INVALID: return "INVALID";
    case SENSOR_STILL: return "STILL";
    case SENSOR_MOVE_UP: return "UP";
    case SENSOR_MOVE_DOWN: return "DOWN";
    case SENSOR_NOISE: return "NOISE";
    default: return "?";
  }
}

const char* decisionName(AltDecision d) {
  switch (d) {
    case DECISION_NONE: return "NONE";
    case DECISION_REAL_UP: return "REAL_UP";
    case DECISION_REAL_DOWN: return "REAL_DOWN";
    case DECISION_BARO_DRIFT: return "BARO_DRIFT";
    case DECISION_FULL_STILL: return "FULL_STILL";
    case DECISION_IMU_ONLY: return "IMU_ONLY";
    case DECISION_NOISE: return "NOISE";
    default: return "?";
  }
}

void printDebug() {
  SensorState imuState = classifyImuWindow();
  SensorState baroState = classifyBaroWindow();

  Serial.print("ROLL:");
  Serial.print(imu.roll, 2);

  Serial.print("\tPITCH:");
  Serial.print(imu.pitch, 2);

  Serial.print("\tVAccG:");
  Serial.print(imu.verticalAccelG, 4);

  Serial.print("\tALT_RAW:");
  Serial.print(bmp.relativeAltitude, 3);

  Serial.print("\tALT_EST:");
  Serial.print(altitudeEstimate, 3);

  Serial.print("\tBARO_DSUM:");
  Serial.print(altWindow.baroDeltaSum, 3);

  Serial.print("\tIMU_MEAN:");
  if (altWindow.imuSamples > 0) {
    Serial.print(altWindow.imuVerticalSum / altWindow.imuSamples, 4);
  } else {
    Serial.print(0.0, 4);
  }

  Serial.print("\tIMU:");
  Serial.print(stateName(imuState));

  Serial.print("\tBARO:");
  Serial.print(stateName(baroState));

  Serial.print("\tDEC:");
  Serial.println(decisionName(lastDecision));
}

// ===================== SETUP / LOOP =====================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("IMU + BMP280 altitude evidence test");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (!mpuBegin()) {
    Serial.println("MPU not found!");
    while (1) delay(500);
  }

  if (!bmpBegin()) {
    Serial.println("BMP280 not found!");
    while (1) delay(500);
  }

  imuCalibrate(500);
  bmpCalibrateZero(100);
  resetAltitudeWindow();

  lastImuTime = micros();
  lastBaroTime = millis();
  lastDebugTime = millis();

  Serial.println("System ready.");
}

void loop() {
  unsigned long nowUs = micros();
  unsigned long nowMs = millis();

  if (nowUs - lastImuTime >= IMU_PERIOD_US) {
    lastImuTime += IMU_PERIOD_US;

    mpuReadRaw(imuRaw);
    imuConvert(imuRaw, imu);
    accumulateImuEvidence();
  }

  if (nowMs - lastBaroTime >= BARO_PERIOD_MS) {
    lastBaroTime += BARO_PERIOD_MS;
    updateBaroWindow();
  }

  if (nowMs - lastDebugTime >= DEBUG_PERIOD_MS) {
    lastDebugTime += DEBUG_PERIOD_MS;
    printDebug();
  }
}
