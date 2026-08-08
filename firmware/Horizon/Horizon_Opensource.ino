#include <Arduino.h>
#include "driver/rmt.h" // Legacy RMT for motor control
#include <Wire.h>       // I2C protocol

/*
=====================================================
 ВАЖЛИВО:
 - Логіка роботи не переписується без створення дубліката поточної версії.
 - Імена змінних та функцій мають зберігатися без перекручень.
 - Коментарі мають бути збережені та актуалізовані.
 - Підтримується структура розділювачів та пояснень для майбутнього переносу в .h/.cpp.

 Пропоноване майбутнє розбиття (коригується по ходу роботи):
 - RadioInput     : CRSF / ELRS прийом та нормалізація каналів
 - FlightState    : ARM / DISARMED / майбутні режими поведінки
 - MotorMixer     : QuadMixer та структура MixerResult
 - DshotRmt       : низькорівнева відправка DShot через RMT
 - MotorCore      : плавний перехід поточних команд до цільових
 - DroneCore.ino  : setup(), loop(), загальна зв'язка модулів
=====================================================
*/

// =====================================================
// 1. COMMON PROJECT CONFIG
// =====================================================

// loop period timing
#define LOOP_PERIOD_US 2000
uint32_t lastLoopMicros = 0;

// ================= Dshot CONFIG =================
#define MOTOR_COUNT 4 // total motor quantity
#define DSHOT_BITS 16

// ================= I2C / IMU CONFIG =================
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

#define MPU_ADDR 0x68

#define IMU_CALIBRATION_SAMPLES 500
#define IMU_ZERO_SAMPLES 200

// outter Angle-PID coefs
#define STAB_ROLL_P  1.5f   // horizon P stabilization
#define STAB_PITCH_P 1.5f
#define STAB_YAW_P   1.0f

#define STAB_ROLL_D  0.08f   // horizon D stabilization
#define STAB_PITCH_D 0.08f
#define STAB_YAW_D   0.0f

#define STAB_ROLL_I  0.0f
#define STAB_PITCH_I 0.0f
#define STAB_YAW_I   0.0f

// Inner Rate-PID coefs
#define RATE_ROLL_P  1.0f
#define RATE_PITCH_P 1.0f
#define RATE_YAW_P   1.0f
#define RATE_ROLL_I  0.0f
#define RATE_PITCH_I 0.0f
#define RATE_YAW_I   0.0f
#define RATE_ROLL_D  0.22f
#define RATE_PITCH_D 0.22f
#define RATE_YAW_D   0.0f

// slider-ajustable coef limits. for tuning
#define TUNE_P_MIN  0.5f
#define TUNE_P_MAX  10.0f
#define TUNE_D_MIN  0.0f
#define TUNE_D_MAX  1.0f

#define PID_TUNE_ANGLE_LOOP 1
#define PID_TUNE_RATE_LOOP  2

#define ACTIVE_PID_TUNE_TARGET PID_TUNE_RATE_LOOP

#define STAB_OUTPUT_LIMIT 300
#define SELF_ARM_THROTTLE 160 // мінімальні оберти автоматичної активації: рознести за значенням із радіоармінгом

// =====================================================
// 2. HARDWARE PINS
// =====================================================

// ========== ESP32 S3 pins ==========
// UART PINS for ELRS receiver
#define CRSF_RX_PIN 44
#define CRSF_TX_PIN 43

// motors GPIO
// num. order ajusted to the true  positioning on the frame
// MOTOR ORDER IS VERIFIED !!!!!
const gpio_num_t motor_pins[MOTOR_COUNT] = {
    GPIO_NUM_7, // logical M1 -> physical M1
    GPIO_NUM_6, // logical M2 -> physical M2
    GPIO_NUM_5, // logical M3 -> physical M3
    GPIO_NUM_4  // logical M4 -> physical M4
};

const rmt_channel_t motor_channels[MOTOR_COUNT] = {
    RMT_CHANNEL_0, // logical M1
    RMT_CHANNEL_1, // logical M2
    RMT_CHANNEL_2, // logical M3
    RMT_CHANNEL_3  // logical M4
};

enum ArmState {
    INITED,     // primal state of system initiaition
    SELFARMED,   // auto arming with no radio
    DISARMED,   // radio active, full motor stop
    ARMED       // radio active, motors minimal rotation 
    //STABLEARMED   // арминг с вспомогательными функциями стабилизации аппарата
};

ArmState armState = INITED; // фіксується попереднє оголошення стану апарату

struct ImuRaw { // сирі дані MPU6500
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
};

struct ImuOffset { // результати начальної калібровки для фіксації стартового нуля
    float gx, gy, gz;
};

struct SensorState { // структура стану датчика ІМУ
    float roll;
    float pitch;
    float yaw;

    float gyroX;
    float gyroY;
    float gyroZ;

    float accelMagnitude; // basic movement indicator based on acceleration deviation
};

struct ImuFilterState  // структура стану фильтру показників ІМУ
{
    float roll;
    float pitch;

    float accelRoll;
    float accelPitch;

    bool initialized;
};

ImuFilterState imuFilter = {};

// структура виходу стабілізатора 
// керуючі впливи з боку стабілізатора
struct StabilizerOutput {
    int32_t rollCmd;
    int32_t pitchCmd;
    int32_t yawCmd;
};

struct PIDConfig { // структура ПІД-регулятора
    float kp;
    float ki;
    float kd;
};

struct PIDState {  // структура поточного стану ПІД
    float prevError;
    float integral;
    bool firstRun;
};

float imuDt = 0.0f;

// створення екземплярів конфігурацій Кутового ПІД за осями
PIDConfig rollPidConfig  = {STAB_ROLL_P,  STAB_ROLL_I,  STAB_ROLL_D};
PIDConfig pitchPidConfig = {STAB_PITCH_P, STAB_PITCH_I, STAB_PITCH_D};
PIDConfig yawPidConfig   = {STAB_YAW_P,   STAB_YAW_I,   STAB_YAW_D};

// створення екземплярів конфігурацій Швидкісного ПІД за Гіро
PIDConfig rollRatePidConfig  = {RATE_ROLL_P,  RATE_ROLL_I,  RATE_ROLL_D};
PIDConfig pitchRatePidConfig = {RATE_PITCH_P, RATE_PITCH_I, RATE_PITCH_D};
PIDConfig yawRatePidConfig   = {RATE_YAW_P,   RATE_YAW_I,   RATE_YAW_D};

// створення екземплярів станів Кутового ПІД за осями
PIDState rollPidState  = {0.0f, 0.0f, true};
PIDState pitchPidState = {0.0f, 0.0f, true};
PIDState yawPidState   = {0.0f, 0.0f, true};

// створення екземплярів станів Швидкісного ПІД за Гіро
PIDState rollRatePidState  = {0.0f, 0.0f, true};
PIDState pitchRatePidState = {0.0f, 0.0f, true};
PIDState yawRatePidState   = {0.0f, 0.0f, true};

// створення екземплярів структур
ImuOffset imuOffset = {0, 0, 0};
SensorState sensorState = {0, 0, 0, 0, 0, 0, 0};
StabilizerOutput stabOutput = {0, 0, 0};

// змінні цільових значень за осями
float targetRoll = 0.0f;
float targetPitch = 0.0f;
float targetYaw = 0.0f;

// Current state of stabilization
bool horizonMode = false;

// монтажна поправка IMU відносно рами
// наразі функція перерахунку при кожному запуску calibrateMountingZero - ВИМКНЕНА
// зсув задано константою
float imuRollZero = 1.04f; // інверсія знака помилки відносно програми-калібрувальника з -1.04 на +1.04 через різницю в розрахунках
float imuPitchZero = 1.93f;  // знак збережено (+1.93)
float imuRollZeroStd = 0.0f;
float imuPitchZeroStd = 0.0f;
float imuGyroStdX = 0.0f;
float imuGyroStdY = 0.0f;
float imuGyroStdZ = 0.0f;

// =====================================================
// 3. RADIO INPUT / CRSF / ELRS
//
// Цей блок відповідає тільки за протокол і вхідні команди:
// приймач -> CRSF-пакет -> rcChannels[] -> нормалізовані команди.
// ARM тут свідомо не розміщується: це вже поведінковий стан дрона.
// =====================================================

// -------------------
// ==== ELRS CONFIG ====
// -------------------
#define CRSF_BAUD 420000

// CRSF constants
#define CRSF_SYNC_BYTE 0xC8
#define MAX_PACKET_LEN 64
#define FAILSAFE_TIMEOUT_MS 100 // надалі може застосовуватися для поведінкових алгоритмів при втраті зв'язку

// CRSF normalize
#define CRSF_MIN 172
#define CRSF_MID 992
#define CRSF_MAX 1811

#define THROTTLE_MIN 0
#define THROTTLE_MAX 2047 // safe test limitation max 2047

#define AXIS_LIMIT 600          // max stick value limitation // safe test limitation
#define AXIS_DEADZONE 20        // min stick value limitation // safe test limitation
#define HORIZON_MAX_ANGLE 60.0f // Max target angle° for Horizon mode
#define YAW_STICK_RATE_DPS 180.0f

// Channels definition
#define SLIDER_TUNE_P_CHANNEL 10  // 11th channel S1 slider - tuning of the Koefs
#define SLIDER_TUNE_D_CHANNEL 11  // 12th channel S2 slider - tuning of the Koefs
// add arming ch here later and maybe others

HardwareSerial CRSFSerial(1);

uint16_t rcChannels[16];            // канали радіокерування
uint32_t lastCrsfPacketTime = 0;    // глобальна змінна для перевірки часу з моменту отримання останнього пакета
bool radioValid = false;            // наявність радіосигналу

// ========= Normalized control signals ==========
int32_t throttleCmd = 0;
int32_t rollCmd = 0;
int32_t pitchCmd = 0;
int32_t yawCmd = 0;
int32_t targetThrottle = 0; // цільове значення тяги для мікшера

// RX buffer
uint8_t buffer[MAX_PACKET_LEN];
int bufIndex = 0;
int packetLength = 0;

void decodeChannels(uint8_t *p) {
    rcChannels[0]  = ((p[0]       | p[1]  << 8)                         & 0x07FF);
    rcChannels[1]  = ((p[1]  >> 3 | p[2]  << 5)                         & 0x07FF);
    rcChannels[2]  = ((p[2]  >> 6 | p[3]  << 2 | p[4]  << 10)           & 0x07FF);
    rcChannels[3]  = ((p[4]  >> 1 | p[5]  << 7)                         & 0x07FF);
    rcChannels[4]  = ((p[5]  >> 4 | p[6]  << 4)                         & 0x07FF);
    rcChannels[5]  = ((p[6]  >> 7 | p[7]  << 1 | p[8]  << 9)            & 0x07FF);
    rcChannels[6]  = ((p[8]  >> 2 | p[9]  << 6)                         & 0x07FF);
    rcChannels[7]  = ((p[9]  >> 5 | p[10] << 3)                         & 0x07FF);
    rcChannels[8]  = ((p[11]      | p[12] << 8)                         & 0x07FF);
    rcChannels[9]  = ((p[12] >> 3 | p[13] << 5)                         & 0x07FF);
    rcChannels[10] = ((p[13] >> 6 | p[14] << 2 | p[15] << 10)           & 0x07FF);
    rcChannels[11] = ((p[15] >> 1 | p[16] << 7)                         & 0x07FF);
    rcChannels[12] = ((p[16] >> 4 | p[17] << 4)                         & 0x07FF);
    rcChannels[13] = ((p[17] >> 7 | p[18] << 1 | p[19] << 9)            & 0x07FF);
    rcChannels[14] = ((p[19] >> 2 | p[20] << 6)                         & 0x07FF);
    rcChannels[15] = ((p[20] >> 5 | p[21] << 3)                         & 0x07FF);
}

// READ UART STREAM
void readCRSF(){
    while (CRSFSerial.available()) {
        uint8_t b = CRSFSerial.read();

        // ---------------------------
        // SYNC: wait for CRSF frame start
        // ---------------------------
        if (bufIndex == 0 && b != CRSF_SYNC_BYTE) {
        continue;
        }

        // store byte
        buffer[bufIndex++] = b;

        // ---------------------------
        // packet length is second byte
        // ---------------------------
        if (bufIndex == 2) {
            packetLength = buffer[1];

            // safety check: защита от некорректной длины пакета
            // TODO: добавить CRC CRSF для настоящей проверки целостности кадра
            if (packetLength > MAX_PACKET_LEN - 2) {
                bufIndex = 0;
                continue;
            }
        }
    
        // ---------------------------
        // full packet received
        // ---------------------------
        if (bufIndex == packetLength + 2) {
        uint8_t type = buffer[2];

        // RC channels packet
        if (type == 0x16) {
            decodeChannels(&buffer[3]);
            lastCrsfPacketTime = millis();
        }

        // reset buffer for next frame
        bufIndex = 0;
        }
    }
}

//=============================================
//----------- MINIMAL NORMALIZER---------------
//=============================================

int32_t normalizeThrottle(uint16_t ch) {
    return map(ch, CRSF_MIN, CRSF_MAX, THROTTLE_MIN, THROTTLE_MAX); // одразу проводить нормализацію відповідно до дроселю
}

// нормалізація положення стіків у формат моторних одиниць керування
int32_t normalizeAxis(uint16_t ch) {
    int32_t v = (int32_t)ch - CRSF_MID;

    if (abs(v) < AXIS_DEADZONE) { // придушення шуму від випадкових мінімальних зрушень навколо нуля
        return 0;
    }

    if (v > 0) {
        return map(v, AXIS_DEADZONE, CRSF_MAX - CRSF_MID, 0, AXIS_LIMIT);
    } else {
        return map(v, -AXIS_DEADZONE, CRSF_MIN - CRSF_MID, 0, -AXIS_LIMIT);
    }
}

// Нормалізація положення стіків у цільовий кут нахилу корпусу до горизонту.
// Стік задає напрямок відносно корпусу апарата:
//   позитивна команда Roll  — праворуч;
//   позитивна команда Pitch — уперед.
// Кути в поточній системі IMU мають протилежний напрямок знака через +Z донизу.
float normalizeAngle(uint16_t ch)
{
    int32_t v = (int32_t)ch - CRSF_MID;

    if (abs(v) < AXIS_DEADZONE)
        return 0.0f;

    if (v > 0)
    {
        return map(
            v,
            AXIS_DEADZONE,
            CRSF_MAX - CRSF_MID,
            0,
            -(int32_t)(HORIZON_MAX_ANGLE * 100)
        ) / 100.0f;
    }

    return map(
        v,
        -AXIS_DEADZONE,
        CRSF_MIN - CRSF_MID,
        0,
        (int32_t)(HORIZON_MAX_ANGLE * 100)
    ) / 100.0f;
}

// функція коригування коефіціенту слайдером
float readSliderValue(
    uint8_t channel,
    float minValue,
    float maxValue
) {
    float normalizedValue =
        (float)(rcChannels[channel] - CRSF_MIN) /
        (float)(CRSF_MAX - CRSF_MIN);

    normalizedValue = constrain(
        normalizedValue,
        0.0f,
        1.0f
    );

    return
        minValue +
        normalizedValue *
        (maxValue - minValue);
}

void updatePidTuningFromSliders() {
    float tunedP = readSliderValue(
        SLIDER_TUNE_P_CHANNEL,
        TUNE_P_MIN,
        TUNE_P_MAX
    );

    float tunedD = readSliderValue(
        SLIDER_TUNE_D_CHANNEL,
        TUNE_D_MIN,
        TUNE_D_MAX
    );

#if ACTIVE_PID_TUNE_TARGET == PID_TUNE_ANGLE_LOOP

    rollPidConfig.kp = tunedP;
    pitchPidConfig.kp = tunedP;

    rollPidConfig.kd = tunedD;
    pitchPidConfig.kd = tunedD;

#elif ACTIVE_PID_TUNE_TARGET == PID_TUNE_RATE_LOOP

    rollRatePidConfig.kp = tunedP;
    pitchRatePidConfig.kp = tunedP;

    rollRatePidConfig.kd = tunedD;
    pitchRatePidConfig.kd = tunedD;

#endif
}

// =====================================================
// 4. SENSORS / IMU
//
// Майбутній модуль Sensors.h / Sensors.cpp.
// Читає MPU6500 та формує SensorState.
// Не керує моторами.
// =====================================================

void mpuWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

int16_t mpuRead16(uint8_t reg) { // читання сирих даних MPU
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 2);

    int16_t value = ((int16_t)Wire.read() << 8) | Wire.read();
    return value;
}

void mpuBegin() { // MPU initialization
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    mpuWrite(0x6B, 0x00); // PWR_MGMT_1: wake up
    delay(100);

    mpuWrite(0x1B, 0x00); // gyro ±250 dps
    mpuWrite(0x1C, 0x00); // accel ±2g

    mpuWrite(0x1A, 0x04);   // DLPF ≈20 Hz
}

// reading MPU6500 raw data
ImuRaw mpuReadRaw() {
    ImuRaw raw;

    raw.ax = mpuRead16(0x3B);
    raw.ay = mpuRead16(0x3D);
    raw.az = mpuRead16(0x3F);

    raw.gx = mpuRead16(0x43);
    raw.gy = mpuRead16(0x45);
    raw.gz = mpuRead16(0x47);

    return raw;
}

void imuCalibrate() {
    float sumGx = 0;
    float sumGy = 0;
    float sumGz = 0;
    double sumSqGx = 0;
    double sumSqGy = 0;
    double sumSqGz = 0;

    for (int i = 0; i < IMU_CALIBRATION_SAMPLES; i++) {
        ImuRaw raw = mpuReadRaw();

        sumGx += raw.gx;
        sumGy += raw.gy;
        sumGz += raw.gz;
        sumSqGx += (double)raw.gx * (double)raw.gx;
        sumSqGy += (double)raw.gy * (double)raw.gy;
        sumSqGz += (double)raw.gz * (double)raw.gz;

        delay(2); // used only during SETUP run. doesn't affect main loop
    }

    imuOffset.gx = sumGx / IMU_CALIBRATION_SAMPLES;
    imuOffset.gy = sumGy / IMU_CALIBRATION_SAMPLES;
    imuOffset.gz = sumGz / IMU_CALIBRATION_SAMPLES;

    double varianceGx = (sumSqGx / IMU_CALIBRATION_SAMPLES) - ((double)imuOffset.gx * (double)imuOffset.gx);
    double varianceGy = (sumSqGy / IMU_CALIBRATION_SAMPLES) - ((double)imuOffset.gy * (double)imuOffset.gy);
    double varianceGz = (sumSqGz / IMU_CALIBRATION_SAMPLES) - ((double)imuOffset.gz * (double)imuOffset.gz);

    if (varianceGx < 0.0) varianceGx = 0.0;
    if (varianceGy < 0.0) varianceGy = 0.0;
    if (varianceGz < 0.0) varianceGz = 0.0;

    imuGyroStdX = sqrt(varianceGx) / 131.0f;
    imuGyroStdY = sqrt(varianceGy) / 131.0f;
    imuGyroStdZ = sqrt(varianceGz) / 131.0f;
}

// компенсація похибки кута осі при переході 0-360
float angleErrorDeg(float target, float current) {
    float error = target - current;

    while (error > 180.0f) {
        error -= 360.0f;
    }

    while (error < -180.0f) {
        error += 360.0f;
    }

    return error;
}

float normalizeAngleDeg(float angle) {
    while (angle > 180.0f) {
        angle -= 360.0f;
    }

    while (angle < -180.0f) {
        angle += 360.0f;
    }

    return angle;
}

// ---- функції конвеєра обробки показань ІМУ ----
// зчитує стан датчика та конвертує показання гіроскопа в градуси-за-секунду
void convertGyroDps(const ImuRaw &raw) {
    sensorState.gyroX = -(((float)raw.gx - imuOffset.gx) / 131.0f);
    sensorState.gyroY = +(((float)raw.gy - imuOffset.gy) / 131.0f);
    sensorState.gyroZ = +(((float)raw.gz - imuOffset.gz) / 131.0f);
}


void calculateAccelAngles(const ImuRaw &raw) {
    float ax = (float)raw.ax / 16384.0f;
    float ay = (float)raw.ay / 16384.0f;
    float az = (float)raw.az / 16384.0f;

    sensorState.accelMagnitude = sqrtf(ax * ax + ay * ay + az * az); // magnitude calculation

    imuFilter.accelRoll = atan2(ay, -az) * 57.2958f; // RAD_TO_DEG conversion
    imuFilter.accelPitch = atan2(-ax, -az) * 57.2958f; // RAD_TO_DEG conversion

}

void updateComplementaryFilter(float dt) {
    const float BASE_GYRO_WEIGHT = 0.98f;

    const float ACCEL_FULL_TRUST_DEVIATION = 0.05f;
    const float ACCEL_ZERO_TRUST_DEVIATION = 0.30f;

    const float MAX_FILTERED_ANGLE_RATE_DPS = 300.0f;

    if (!imuFilter.initialized) {
        imuFilter.roll = imuFilter.accelRoll;
        imuFilter.pitch = imuFilter.accelPitch;

        sensorState.roll = imuFilter.roll;
        sensorState.pitch = imuFilter.pitch;

        imuFilter.initialized = true;
        return;
    }

    if (dt <= 0.0f || dt > 0.05f) {
        sensorState.roll = imuFilter.roll;
        sensorState.pitch = imuFilter.pitch;
        return;
    }

    float accelDeviation =
        fabsf(sensorState.accelMagnitude - 1.0f);

    float accelConfidence;

    if (accelDeviation <= ACCEL_FULL_TRUST_DEVIATION) {
        accelConfidence = 1.0f;
    }
    else if (accelDeviation >= ACCEL_ZERO_TRUST_DEVIATION) {
        accelConfidence = 0.0f;
    }
    else {
        accelConfidence =
            1.0f -
            (
                (accelDeviation - ACCEL_FULL_TRUST_DEVIATION) /
                (ACCEL_ZERO_TRUST_DEVIATION -
                 ACCEL_FULL_TRUST_DEVIATION)
            );
    }

    float accelWeight =
        (1.0f - BASE_GYRO_WEIGHT) * accelConfidence;

    float predictedRoll =
        normalizeAngleDeg(
            imuFilter.roll +
            sensorState.gyroX * dt
        );

    float predictedPitch =
        normalizeAngleDeg(
            imuFilter.pitch +
            sensorState.gyroY * dt
        );

    float rollAccelError =
        angleErrorDeg(
            imuFilter.accelRoll,
            predictedRoll
        );

    float pitchAccelError =
        angleErrorDeg(
            imuFilter.accelPitch,
            predictedPitch
        );

    float candidateRoll =
        normalizeAngleDeg(
            predictedRoll +
            rollAccelError * accelWeight
        );

    float candidatePitch =
        normalizeAngleDeg(
            predictedPitch +
            pitchAccelError * accelWeight
        );

    float maxAngleStep =
        MAX_FILTERED_ANGLE_RATE_DPS * dt;

    float rollStep =
        angleErrorDeg(
            candidateRoll,
            imuFilter.roll
        );

    float pitchStep =
        angleErrorDeg(
            candidatePitch,
            imuFilter.pitch
        );

    rollStep =
        constrain(
            rollStep,
            -maxAngleStep,
            maxAngleStep
        );

    pitchStep =
        constrain(
            pitchStep,
            -maxAngleStep,
            maxAngleStep
        );

    imuFilter.roll =
        normalizeAngleDeg(
            imuFilter.roll + rollStep
        );

    imuFilter.pitch =
        normalizeAngleDeg(
            imuFilter.pitch + pitchStep
        );

    sensorState.roll = imuFilter.roll;
    sensorState.pitch = imuFilter.pitch;
}

// вимкнена у виклику в setup
// при вмиканні виконує початкову калібровку монтажного зміщення MPU
// вимагає розташування на суворо горизонтальній поверхні при ввімкненні апарату
/*
void calibrateMountingZero() {
    double sumRoll = 0.0;
    double sumPitch = 0.0;
    double sumSqRoll = 0.0;
    double sumSqPitch = 0.0;

    for (int i = 0; i < IMU_ZERO_SAMPLES; i++) {
        ImuRaw raw = mpuReadRaw();

        float ax = (float)raw.ax / 16384.0f;
        float ay = (float)raw.ay / 16384.0f;
        float az = (float)raw.az / 16384.0f;

        float roll = atan2(-ay, az) * 57.2958f;
        float pitch = atan2(-ax, az) * 57.2958f;

        sumRoll += roll;
        sumPitch += pitch;
        sumSqRoll += (double)roll * (double)roll;
        sumSqPitch += (double)pitch * (double)pitch;

        delay(2);
    }

    imuRollZero = sumRoll / IMU_ZERO_SAMPLES;
    imuPitchZero = sumPitch / IMU_ZERO_SAMPLES;

    double varianceRoll = (sumSqRoll / IMU_ZERO_SAMPLES) - ((double)imuRollZero * (double)imuRollZero);
    double variancePitch = (sumSqPitch / IMU_ZERO_SAMPLES) - ((double)imuPitchZero * (double)imuPitchZero);

    if (varianceRoll < 0.0) varianceRoll = 0.0;
    if (variancePitch < 0.0) variancePitch = 0.0;

    imuRollZeroStd = sqrt(varianceRoll);
    imuPitchZeroStd = sqrt(variancePitch);
}
*/

void updateYawByGyro(float dt) {
    sensorState.yaw += sensorState.gyroZ * dt;

    if (sensorState.yaw >= 360.0f) {
        sensorState.yaw -= 360.0f;
    }

    if (sensorState.yaw < 0.0f) {
        sensorState.yaw += 360.0f;
    }
}

// оновлення стану датчика Конвеєр
void updateSensorState() {
    static uint32_t lastMicros = micros();

    uint32_t nowMicros = micros();
    imuDt = (nowMicros - lastMicros) / 1000000.0f;
    lastMicros = nowMicros;

    ImuRaw raw = mpuReadRaw(); // получение сырых данных ИМУ

    convertGyroDps(raw);
    calculateAccelAngles(raw);
    updateComplementaryFilter(imuDt);
    updateYawByGyro(imuDt);

}

//======================================================
// 5. PID
// приналежність до модуля визначиться пізніше
// можливо, увійде до стабілізатора
//======================================================

// функція сбросу ПІД для занулення накопичених похибок
void resetPID(PIDState &state) {
    state.prevError = 0.0f;
    state.integral = 0.0f;
    state.firstRun = true;
}

// Total stabilization PID reset
void resetStabilizationPID() {
    resetPID(rollPidState);
    resetPID(pitchPidState);
    resetPID(yawPidState);

    resetPID(rollRatePidState);
    resetPID(pitchRatePidState);
    resetPID(yawRatePidState);
    
    // imuFilter.initialized = false;
}

// функція оновлення поточного стану ПІД
float updatePID(
    float error,
    float dt,
    PIDState &state,
    const PIDConfig &config
) {
    float derivative = 0.0f;

    if (!state.firstRun && dt > 0.0f) {
        derivative = (error - state.prevError) / dt;
    } else {
        state.firstRun = false;
    }

    state.integral += error * dt;
    state.prevError = error;

    float output =
        error * config.kp +
        state.integral * config.ki +
        derivative * config.kd;

    return output;
}

// =====================================================
// 6. STABILIZATION
//
// Майбутній модуль Stabilization.h / Stabilization.cpp.
// Отримує SensorState.
// Формує нормалізовані команди roll/pitch/yaw для мікшера.
// =====================================================

// функція коригування поточних даних з урахуванням монтажної похибки ІМУ
void applyHorizonZero(
    const SensorState &state,
    float &trueRoll,
    float &truePitch
) {
    trueRoll  = state.roll  - imuRollZero;
    truePitch = state.pitch - imuPitchZero;
}

// ==================================================
// ЗОВНІШНІЙ ANGLE-КОНТУР
// Призначення: Формує помилку просторового положення апарата.
// Вхід: targetRoll, targetPitch, targetYaw     [°]
//       trueRoll, truePitch, currentYaw        [°]
// Вихід: rollError, pitchError, yawError        [°]
// Ці помилки є вхідними величинами
// зовнішнього кутового PID-регулятора.
// ==================================================
void calculateHorizonError(
    const SensorState &state,
    float &rollError,
    float &pitchError,
    float &yawError
) {
    float trueRoll  = 0.0f;
    float truePitch = 0.0f;

    // поточне значення скориговано з урахуванням встановлення плати MPU
    applyHorizonZero(
        state,
        trueRoll,
        truePitch
    );

    rollError  = angleErrorDeg(targetRoll, trueRoll);
    pitchError = angleErrorDeg(targetPitch, truePitch);
    yawError   = angleErrorDeg(targetYaw, state.yaw);
}

// ==================================================
// КАСКАДНА СТАБІЛІЗАЦІЯ
// Послідовність фізичних величин:
// rollError        [°]
// targetRollRate   [°/с]
// rollRateError    [°/с]
// rollCorrection   [одиниці QuadMixer]
// Аналогічно для Pitch.
// ==================================================
StabilizerOutput calculateStabilization(const SensorState &state) {
    StabilizerOutput out;

    float rollError  = 0.0f;
    float pitchError = 0.0f;
    float yawError   = 0.0f;

    calculateHorizonError(
        state,
        rollError,
        pitchError,
        yawError
    );

    // ==================================================
    // ЗОВНІШНІЙ ANGLE PID
    // Вхід:   rollError, pitchError, yawError               [°]
    // Вихід:  targetRollRate, targetPitchRate, targetYawRate [°/с]
    // Коефіцієнт Kp має розмірність [1/с] і визначає коефіцієнт передачі:
    // targetRate = Kp × angleError
    // При зміні Kp фізична розмірність не змінюється.
    // ==================================================
    float targetRollRate = updatePID(
        rollError,
        imuDt,
        rollPidState,
        rollPidConfig
    );

    float targetPitchRate = updatePID(
        pitchError,
        imuDt,
        pitchPidState,
        pitchPidConfig
    );

    // похибка курсу [°] -> необхідна кутова швидкість [°/с]
    float targetYawRate = updatePID(
        yawError,
        imuDt,
        yawPidState,
        yawPidConfig
    );

    // ==================================================
    // ПЕРЕДАЧА МІЖ КОНТУРАМИ
    // targetRollRate, targetPitchRate, targetYawRate         [°/с]
    // gyroX, gyroY, gyroZ                                    [°/с]
    // Обчислюється похибка швидкісного контуру:
    // rollRateError
    // pitchRateError                                         [°/с]
    // Тут зустрічаються два фізичні процеси:
    // зовнішній контур задає необхідну швидкість,
    // гіроскоп вимірює фактичну швидкість.
    // ==================================================
    float rollRateError  = targetRollRate - state.gyroX;
    float pitchRateError = targetPitchRate - state.gyroY;
    float yawRateError = targetYawRate - state.gyroZ;

    // ==================================================
    // ВНУТРІШНІЙ RATE PID
    // Вхід:   rollRateError, pitchRateError, yawRateError         [°/с]
    // Вихід:  rollCorrection, pitchCorrection, yawCorrection
    // Розмірність виходу: одиниці корекції QuadMixer.
    // Коефіцієнти Rate PID визначають,
    // наскільки інтенсивно необхідно змінити
    // тягу моторів для досягнення необхідної
    // кутової швидкості.
    // ==================================================
    float rollCorrection = updatePID(
        rollRateError,
        imuDt,
        rollRatePidState,
        rollRatePidConfig
    );

    float pitchCorrection = updatePID(
        pitchRateError,
        imuDt,
        pitchRatePidState,
        pitchRatePidConfig
    );

    float yawCorrection = updatePID(
        yawRateError,
        imuDt,
        yawRatePidState,
        yawRatePidConfig
    );

    int32_t stabOutputLimit = STAB_OUTPUT_LIMIT;

    // ==================================================
    // ПЕРЕДАЧА В МІКШЕР
    // rollCorrection; pitchCorrection; yawCorrection
    // Після цієї ділянки величини більше
    // не є фізичними параметрами положення або швидкості.
    // Це виконавчі команди, що надходять до QuadMixer.
    // ==================================================
    out.rollCmd = constrain(
        (int32_t)(-rollCorrection),
        -stabOutputLimit,
        stabOutputLimit
    );

    out.pitchCmd = constrain(
        (int32_t)(-pitchCorrection),
        -stabOutputLimit,
        stabOutputLimit
    );

    out.yawCmd = constrain(
        (int32_t)yawCorrection,
        -stabOutputLimit,
        stabOutputLimit
    );

    return out;
}

// =====================================================
// 7. FLIGHT STATE / ARMING
//
// ARM використовує значення каналу з rcChannels[], але сам по собі
// не є частиною CRSF-протоколу. Це вже рішення рівня поведінки:
// чи можна зараз дозволяти вмикати мотори.
// =====================================================

// ================= ARMING =================

#define INITED_MS 5000  // stay idle before arming
#define ARM_CHANNEL 4
#define ARM_ON_THRESHOLD 1200  // Arming knob value

#define HORIZON_CHANNEL 5   // basic stabilization on horizon
#define HORIZON_ON_THRESHOLD 1200   // Horizon knob value

uint32_t initedTimer = 0;

// ----- SELFARM MODE -----
#define MOTOR_IDLE_THROTTLE 120
#define STABILIZATION_ENABLE_THROTTLE 600
#define SELF_ARM_BEEP_THROTTLE 80
#define SELF_ARM_BEEP_TIME_MS 80
#define SELF_ARM_BEEP_PERIOD_MS 1500

// умови армингу
ArmState Arming(
    bool radioValid,
    uint32_t now,
    uint32_t initedTimer,
    uint16_t armChannelValue) {

    // Initiation state timer
    if (now - initedTimer < INITED_MS) {
        return INITED;
    }

    // after timer is elapsed — radio is main criterium
    if (!radioValid) {
        return SELFARMED;
    }

    if (armChannelValue > ARM_ON_THRESHOLD) {
        return ARMED;
    }

    return DISARMED;
}

// Умови ввімкнення режиму Horizon. Інкапсулює всі умови активації стабілізації.
// Надалі перелік умов може розширюватися відповідно до режимів польоту та станів апарата
bool isHorizonAllowed()
{
    if (
        rcChannels[HORIZON_CHANNEL] > HORIZON_ON_THRESHOLD &&
        targetThrottle >= STABILIZATION_ENABLE_THROTTLE
    ) {
        // Однократна підготовка при фактичному вході в Horizon.
        if (!horizonMode) {
            resetStabilizationPID();

            // Поточний напрям приймається за ціль курсу.
            targetYaw = sensorState.yaw;
        }

        return true;
    }

    return false;
}

// =====================================================
// 8. MOTOR MIXER
//
// Мікшер не повинен знати про DShot, RMT та фізичну відправку сигналу.
// Його завдання: throttle + roll + pitch + yaw -> цільові значення моторів.
// =====================================================

// ================= MIXER =================

struct MixerResult {
    int32_t targetMotor[MOTOR_COUNT];
};

MixerResult mixer;

void QuadMixer(
    int32_t throttle,
    int32_t roll,
    int32_t pitch,
    int32_t yaw,
    int32_t minThrottle,
    int32_t maxThrottle
) {
    
    mixer.targetMotor[0] = throttle + pitch - roll - yaw; // M1 right rear
    mixer.targetMotor[1] = throttle - pitch - roll + yaw; // M2 right front
    mixer.targetMotor[2] = throttle + pitch + roll + yaw; // M3 left rear
    mixer.targetMotor[3] = throttle - pitch + roll - yaw; // M4 left front

    for (int i = 0; i < MOTOR_COUNT; i++) {
        mixer.targetMotor[i] = constrain(
            mixer.targetMotor[i],
            minThrottle,
            maxThrottle
        );
    }
}

// ================= MOTOR ARRAY =================

// Поточний вихідний стан моторного ядра.
int32_t motorCommand[MOTOR_COUNT] = {0, 0, 0, 0};

// =====================================================
// 10. DSHOT / RMT LOW LEVEL
//
// Цей блок фізично відправляє вже готові motorCommand[] в ESC.
// Він не повинен знати про радіо, ARM, мікшер або режими польоту.
// =====================================================

// ================= DSHOT LOW LEVEL =================

rmt_item32_t items[DSHOT_BITS];

uint16_t create_dshot_packet(uint16_t value) {
    value &= 0x07FF;
    uint16_t packet = value << 1;   // telemetry bit = 0

    uint16_t csum = 0;
    uint16_t temp = packet;

    for (int i = 0; i < 3; i++) {
        csum ^= temp;
        temp >>= 4;
    }

    return (packet << 4) | (csum & 0x0F);
}

void build_items(uint16_t packet) {
    for (int i = 0; i < DSHOT_BITS; i++) {
        bool bit = packet & (1 << (15 - i));

        items[i].level0 = 1;
        items[i].duration0 = bit ? 100 : 50;
        items[i].level1 = 0;
        items[i].duration1 = 133 - items[i].duration0;
    }
}

void send_dshot(int motor, uint16_t value) {
    uint16_t packet = create_dshot_packet(value);
    build_items(packet);

    rmt_write_items(motor_channels[motor], items, DSHOT_BITS, true);
}

void setup_rmt() {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        rmt_config_t cfg = {};

        cfg.rmt_mode = RMT_MODE_TX;
        cfg.channel = motor_channels[i];
        cfg.gpio_num = motor_pins[i];
        cfg.clk_div = 2;
        cfg.mem_block_num = 1;

        cfg.tx_config.loop_en = false;
        cfg.tx_config.carrier_en = false;
        cfg.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
        cfg.tx_config.idle_output_en = true;

        rmt_config(&cfg);
        rmt_driver_install(cfg.channel, 0, 0);
    }
}

// відправка керуючих значень на всі мотори
void writeMotors() {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        send_dshot(i, motorCommand[i]);
    }
}

// =====================================================
// 11. MOTOR CORE
//
// Ядро не знає, звідки прийшла ціль: з тесту, радіо, стабілізатора чи мікшера.
// =====================================================

// ================= MOTOR CORE =================
void MotorCore(
    int32_t outputCommand[MOTOR_COUNT],
    const int32_t targetCommand[MOTOR_COUNT]
) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        outputCommand[i] = targetCommand[i];
    }
}

void forceMotorStop() {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motorCommand[i] = 0;
        mixer.targetMotor[i] = 0;
    }
}

// =====================================================
// 12. ARDUINO ENTRY POINTS
//
// Тут повинна залишитися тільки зв'язка модулів:
// readCRSF -> Arming -> QuadMixer -> MotorCore -> writeMotors.
// =====================================================

// ================= ARDUINO =================

void setup() {
    setup_rmt();        // ініціаліизація RMT каналів

    mpuBegin(); // ініціаліизація МПУ
    imuCalibrate();
    
    // calibrateMountingZero(); // // початкове калібрування вимкнено: використовується фіксоване монтажне зміщення
    
    updateSensorState();

    // початкове коригування нуля з урахуванням офсету
    // imuRollZero = sensorState.roll;
    // imuPitchZero = sensorState.pitch;

    targetRoll = 0.0f;
    targetPitch = 0.0f;
    targetYaw = sensorState.yaw;

    forceMotorStop();   // Початковий стан: всі мотори в нуль.
    CRSFSerial.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);    // CRSF baud rate

    initedTimer = millis();
}

void loop() {

    readCRSF();             // запит пакету CRSF
    
    // тайминг минимальной задержки
    uint32_t loopNowMicros = micros();
    if (loopNowMicros - lastLoopMicros < LOOP_PERIOD_US) {
        return;
    }
    lastLoopMicros = loopNowMicros;

    uint32_t now = millis();

    radioValid = (now - lastCrsfPacketTime) < FAILSAFE_TIMEOUT_MS; // оновлення часу з моменту отримання останнього пакета
    
    armState = Arming(
        radioValid,
        now,
        initedTimer,
        rcChannels[ARM_CHANNEL]
    );

    // IMU оновлюється безперервно незалежно від стану армінгу.
    // Завдяки цьому imuDt не накопичує час, проведений у DISARMED.
    updateSensorState();

    if (armState == INITED) {

        // На поточному етапі каскадна стабілізація ще не активована
        horizonMode = false;
        
        // тримаємо ESC в активному idle-стані
        for (int i = 0; i < MOTOR_COUNT; i++) {
            mixer.targetMotor[i] = 0; // зменшено з 48
        }

        MotorCore(
            motorCommand,
            mixer.targetMotor
        );

        } else if (armState == ARMED) {
            
            // read sticks
            throttleCmd = normalizeThrottle(rcChannels[2]);

            if (throttleCmd < MOTOR_IDLE_THROTTLE) { 
                throttleCmd = MOTOR_IDLE_THROTTLE;
            }

            targetThrottle = throttleCmd;

            updatePidTuningFromSliders();

            // Визначення режиму керування.
            // false - пряме ручне керування (Manual).
            // true  - Horizon: стік задає необхідний кут нахилу, який далі відпрацьовується каскадним PID.
            // Рішення приймається функцією isHorizonAllowed(), яка об'єднує всі умови дозволу режиму.
            horizonMode = isHorizonAllowed();

            // Базове ручне керування. У звичайному режимі значення 
            // стіків напряму стають командами мікшера.
            rollCmd     = normalizeAxis(rcChannels[0]);
            pitchCmd    = normalizeAxis(rcChannels[1]);
            yawCmd      = normalizeAxis(rcChannels[3]);

            if (horizonMode) {

                // У режимі Horizon стіки більше не керують моторами напряму.
                // Вони задають необхідний кут нахилу апарата,
                // який стає завданням для зовнішнього Angle PID-регулятора.
                targetRoll  = normalizeAngle(rcChannels[0]);
                targetPitch = normalizeAngle(rcChannels[1]);

                // Стік Yaw задає швидкість зміни цільового курсу.
                // При відпущеному стіку yawCmd == 0, тому targetYaw
                // залишається рівним останньому заданому напрямку.
                targetYaw +=
                    ((float)yawCmd / (float)AXIS_LIMIT) *
                    YAW_STICK_RATE_DPS *
                    imuDt;

                if (targetYaw >= 360.0f) {
                    targetYaw -= 360.0f;
                }

                if (targetYaw < 0.0f) {
                    targetYaw += 360.0f;
                }

                stabOutput = calculateStabilization(sensorState);

                // Вихід каскадного стабілізатора замінює ручні команди Roll/Pitch/Yaw
                // Після цього в QuadMixer надходять уже готові виконавчі корекції.
                rollCmd = stabOutput.rollCmd;
                pitchCmd = stabOutput.pitchCmd;
                yawCmd = stabOutput.yawCmd;
            }

            // виклик мікшера розрахунок цільових значень для моторного ядра
            QuadMixer(
                targetThrottle,
                rollCmd,
                pitchCmd,
                yawCmd,
                48,
                THROTTLE_MAX
            );
            
            MotorCore(
                motorCommand,   // вихідний масив DShot
                mixer.targetMotor    // цільовий масив моторів від мікшера
            );
        }

        else if (armState == SELFARMED) {

            // Активація стабілізації горизонту
            if (!horizonMode) {
                resetStabilizationPID();
                targetYaw = sensorState.yaw;
                horizonMode = true;
            }

            stabOutput = calculateStabilization(sensorState);

            targetThrottle = SELF_ARM_THROTTLE;
            throttleCmd = targetThrottle;

            rollCmd     = stabOutput.rollCmd;
            pitchCmd    = stabOutput.pitchCmd; 
            yawCmd      = stabOutput.yawCmd;

            QuadMixer(
                targetThrottle,
                rollCmd,
                pitchCmd,
                yawCmd,
                48,
                THROTTLE_MAX
            );

            MotorCore(
             motorCommand,
                mixer.targetMotor
            ); 
        }

        else if (armState == DISARMED) {

            // Стабілізація вимкнена. IMU продовжує оновлюватися в загальній частині loop().
            horizonMode = false;

            forceMotorStop();   
        }

        else {
            horizonMode = false;
            forceMotorStop();   
        }

    // DShot-потік не зупиняється.
    writeMotors();
}
