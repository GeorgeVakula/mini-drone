#include <Arduino.h>
#include "driver/rmt.h" // Legacy RMT for motor control
#include <Wire.h>       // I2C protocol
#include <WiFi.h>
#include <WebServer.h>

/*
=====================================================
 ВАЖНО:
 - Логика работы не переписывается без создания дубликата текущей версии.
 - Имена переменных и функций должны сохраняться без искажений.
 - Комментарии должны быть сохранены и актуализированы.
 - Поддерживается структура разделителей и пояснений для будущего переноса в .h/.cpp.

 Предлагаемое будущее разбиение (корректируется по ходу работы):
 - RadioInput      : CRSF / ELRS приём и нормализация каналов
 - FlightState     : ARM / DISARMED / будущие режимы поведения
 - MotorMixer      : QuadMixer и структура MixerResult
 - DshotRmt        : низкоуровневая отправка DShot через RMT
 - MotorCore       : плавный переход текущих команд к целевым
 - DroneCore.ino   : setup(), loop(), общая связка модулей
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

// периодичность вызова ядра в виде константы.
// в настоящее время не используется
// #define d_Core 5 //мс
// ограничение максимального изменения для моторов за один проход моторного ядра
// может пересматриваться
// одпускается возможность использования вместе с периодом вызова ядра  d_Core
// #define MOTOR_CORE_MAX_STEP 5

// ================= I2C / IMU CONFIG =================
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

#define MPU_ADDR 0x68

#define IMU_CALIBRATION_SAMPLES 500
#define IMU_ZERO_SAMPLES 200

// outter Angle-PID coefs
#define STAB_ROLL_P  1.0f   // horizon P stabilization
#define STAB_PITCH_P 1.0f
#define STAB_YAW_P   1.0f

#define STAB_ROLL_D  0.0f   // horizon D stabilization
#define STAB_PITCH_D 0.0f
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
#define RATE_ROLL_D  0.0f
#define RATE_PITCH_D 0.0f
#define RATE_YAW_D   0.0f

// slider-ajustable coef limits. for tuning
#define TUNE_P_MIN  0.5f
#define TUNE_P_MAX  10.0f
#define TUNE_D_MIN  0.0f
#define TUNE_D_MAX  0.8f

#define PID_TUNE_ANGLE_LOOP 1
#define PID_TUNE_RATE_LOOP  2

#define ACTIVE_PID_TUNE_TARGET PID_TUNE_RATE_LOOP

#define STAB_OUTPUT_LIMIT 300
#define SELF_ARM_THROTTLE 160 // минимальные обороты автоматической активации: разнести по значению с радиоармингом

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

ArmState armState = INITED; // фиксируется предварительное объявление состояния аппарата

struct ImuRaw { // сырые данные MPU6500
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
};

struct ImuOffset { // результаты начальной калибровки для установки стартового нуля
    float gx, gy, gz;
};

struct SensorState { // структура состояния датчика
    float roll;
    float pitch;
    float yaw;

    float gyroX;
    float gyroY;
    float gyroZ;
};

// структура выхода стабилизатора 
// управляющие воздействия со стороны стабилизатора
struct StabilizerOutput {
    int32_t rollCmd;
    int32_t pitchCmd;
    int32_t yawCmd;
};

struct PIDConfig { // структура ПИД-регулятора
    float kp;
    float ki;
    float kd;
};

struct PIDState {  // структура текущего состояния ПИД
    float prevError;
    float integral;
    bool firstRun;
};

float imuDt = 0.0f;

// создание экземпляров конфигураций Углового ПИД по осям
PIDConfig rollPidConfig  = {STAB_ROLL_P,  STAB_ROLL_I,  STAB_ROLL_D};
PIDConfig pitchPidConfig = {STAB_PITCH_P, STAB_PITCH_I, STAB_PITCH_D};
PIDConfig yawPidConfig   = {STAB_YAW_P,   STAB_YAW_I,   STAB_YAW_D};

// создание экземпляров конфигураций Скоростного ПИД по Гиро
PIDConfig rollRatePidConfig  = {RATE_ROLL_P,  RATE_ROLL_I,  RATE_ROLL_D};
PIDConfig pitchRatePidConfig = {RATE_PITCH_P, RATE_PITCH_I, RATE_PITCH_D};
PIDConfig yawRatePidConfig   = {RATE_YAW_P,   RATE_YAW_I,   RATE_YAW_D};

// создание экземпляров состояний Углового ПИД по осям
PIDState rollPidState  = {0.0f, 0.0f, true};
PIDState pitchPidState = {0.0f, 0.0f, true};
PIDState yawPidState   = {0.0f, 0.0f, true};

// создание экземпляров состояний Скоростного ПИД по Гиро
PIDState rollRatePidState  = {0.0f, 0.0f, true};
PIDState pitchRatePidState = {0.0f, 0.0f, true};
PIDState yawRatePidState   = {0.0f, 0.0f, true};

// создание экземпляров структур
ImuOffset imuOffset = {0, 0, 0};
SensorState sensorState = {0, 0, 0, 0, 0, 0};
StabilizerOutput stabOutput = {0, 0, 0};

// переменные целевых значений по осям
float targetRoll = 0.0f;
float targetPitch = 0.0f;
float targetYaw = 0.0f;

// временная монтажная поправка IMU относительно рамы
// сейчас пересчитывается при каждом запуске
// в дальнейшем, должно быть задано константой
float imuRollZero = 0.0f;
float imuPitchZero = 0.0f;
float imuRollZeroStd = 0.0f;
float imuPitchZeroStd = 0.0f;
float imuGyroStdX = 0.0f;
float imuGyroStdY = 0.0f;
float imuGyroStdZ = 0.0f;

// =====================================================
// 3. RADIO INPUT / CRSF / ELRS
//
// Этот блок отвечает только за протокол и входные команды:
// приёмник -> CRSF-пакет -> rcChannels[] -> нормализованные команды.
// ARM здесь сознательно не размещается: это уже поведенческое состояние дрона.
// =====================================================

// -------------------
// ==== ELRS CONFIG ====
// -------------------
#define CRSF_BAUD 420000

// CRSF constants
#define CRSF_SYNC_BYTE 0xC8
#define MAX_PACKET_LEN 64
#define FAILSAFE_TIMEOUT_MS 100 // в дальнейшем может применяться для поведенческих алгоритмов при потере связи

// CRSF normalize
#define CRSF_MIN 172
#define CRSF_MID 992
#define CRSF_MAX 1811

#define THROTTLE_MIN 0
#define THROTTLE_MAX 1800 // safe test limitation max 2047

#define AXIS_LIMIT 600          // max stick value limitation // safe test limitation
#define AXIS_DEADZONE 20        // min stick value limitation // safe test limitation
#define HORIZON_MAX_ANGLE 60.0f // Max target angle° for Horizon mode
#define YAW_STICK_RATE_DPS 180.0f

// Channels definition
#define SLIDER_TUNE_P_CHANNEL 10  // 11th channel S1 slider - tuning of the Koefs
#define SLIDER_TUNE_D_CHANNEL     11 // 12th channel S2 slider - tuning of the Koefs
// add arming ch here later and maybe others

HardwareSerial CRSFSerial(1);

uint16_t rcChannels[16];            // каналы радиоуправления
uint32_t lastCrsfPacketTime = 0;    // глобальная переменная для проверки времени с момента получения последнего пакета
bool radioValid = false;            // наличие радиосигнала
bool failsafe = false;              // резерв, пока не используется // возможно вынесение в поведенческий слой, аналогично армингу

// ========= Normalized control signals ==========
int32_t throttleCmd = 0;
int32_t rollCmd = 0;
int32_t pitchCmd = 0;
int32_t yawCmd = 0;
int32_t targetThrottle = 0; // целевое значение тяги для микшера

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
    return map(ch, CRSF_MIN, CRSF_MAX, THROTTLE_MIN, THROTTLE_MAX); // и сразу проводить нормализацию по дросселю
}

// нормализация положения стиков в формат моторных единиц управления
int32_t normalizeAxis(uint16_t ch) {
    int32_t v = (int32_t)ch - CRSF_MID;

    if (abs(v) < AXIS_DEADZONE) { // подавление шума от случайных минимальных смещений около нуля
        return 0;
    }

    if (v > 0) {
        return map(v, AXIS_DEADZONE, CRSF_MAX - CRSF_MID, 0, AXIS_LIMIT);
    } else {
        return map(v, -AXIS_DEADZONE, CRSF_MIN - CRSF_MID, 0, -AXIS_LIMIT);
    }
}

// Нормализация положения стиков в целевой угол наклона корпуса к горизонту.
// Стик задаёт направление относительно корпуса аппарата:
//   положительная команда Roll  — вправо;
//   положительная команда Pitch — вперёд.
// Углы в текущей системе IMU имеют противоположное направление знака из-за +Z вниз.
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

// функция корректировки коефициента слайдером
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
// Будущий модуль Sensors.h / Sensors.cpp.
// Читает MPU6500 и формирует SensorState.
// Не управляет моторами.
// =====================================================

void mpuWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

int16_t mpuRead16(uint8_t reg) { // чтение сырых данных МПУ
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

// компенсация ошибки угла оси при переходе 0-360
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
// ---- функции конвеера обработки показаний ИМУ ----
// считывает состояние датчика и конвертирует показания гироскопа в градусы-за-секунду
void convertGyroDps(const ImuRaw &raw) {
    sensorState.gyroX = -(((float)raw.gx - imuOffset.gx) / 131.0f);
    sensorState.gyroY = +(((float)raw.gy - imuOffset.gy) / 131.0f);
    sensorState.gyroZ = +(((float)raw.gz - imuOffset.gz) / 131.0f);
}


void calculateAccelAngles(const ImuRaw &raw) {
    float ax = (float)raw.ax / 16384.0f;
    float ay = (float)raw.ay / 16384.0f;
    float az = (float)raw.az / 16384.0f;

    sensorState.roll  = atan2(-ay, az) * 57.2958f;
    sensorState.pitch = atan2(-ax, az) * 57.2958f;
}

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

void updateYawByGyro(float dt) {
    sensorState.yaw += sensorState.gyroZ * dt;

    if (sensorState.yaw >= 360.0f) {
        sensorState.yaw -= 360.0f;
    }

    if (sensorState.yaw < 0.0f) {
        sensorState.yaw += 360.0f;
    }
}

// обновление состояния датчика Конвеер
void updateSensorState() {
    static uint32_t lastMicros = micros();

    uint32_t nowMicros = micros();
    imuDt = (nowMicros - lastMicros) / 1000000.0f;
    lastMicros = nowMicros;

    ImuRaw raw = mpuReadRaw(); // получение сырых данных ИМУ

    convertGyroDps(raw);
    calculateAccelAngles(raw);
    updateYawByGyro(imuDt);

}

//======================================================
// 5. PID
// проинадлежность к модулю определится позже
// возможно, войдет в стабилизатор
//======================================================

// функция сброса ПИД для обнуления накопленных ошибок
void resetPID(PIDState &state) {
    state.prevError = 0.0f;
    state.integral = 0.0f;
    state.firstRun = true;
}

// функция обновления текущего состояния ПИД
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
// Будущий модуль Stabilization.h / Stabilization.cpp.
// Получает SensorState.
// Формирует нормализованные команды roll/pitch/yaw для микшера.
// =====================================================

// функция корректировки текущих данных с учетом монтажной ошибки ИМУ
void applyHorizonZero(
    const SensorState &state,
    float &trueRoll,
    float &truePitch
) {
    trueRoll  = state.roll  - imuRollZero;
    truePitch = state.pitch - imuPitchZero;
}

// ==================================================
// ВНЕШНИЙ ANGLE-КОНТУР
// Назначение:
// Формирует ошибку пространственного положения аппарата.
// Вход:
//   targetRoll, targetPitch, targetYaw     [°]
//   trueRoll, truePitch, currentYaw        [°]
// Выход:
//   rollError, pitchError, yawError        [°]
// Эти ошибки являются входными величинами
// внешнего углового PID-регулятора.
// ==================================================
void calculateHorizonError(
    const SensorState &state,
    float &rollError,
    float &pitchError,
    float &yawError
) {
    float trueRoll  = 0.0f;
    float truePitch = 0.0f;

    // текущее значение скорректировано с учетом положения платы ИМУ
    applyHorizonZero(
        state,
        trueRoll,
        truePitch
    );

    rollError  = angleErrorDeg(targetRoll, trueRoll);
    pitchError = angleErrorDeg(targetPitch, truePitch);
    yawError   = angleErrorDeg(targetYaw, state.yaw);
}

// packet for PID-koefs tuning
// used for data output, not part of PID-calculation
// ==================================================
// Телеметрия каскадного PID.
// Поля структуры расположены в том же порядке,
// в котором величины проходят оба контура:
// rollError
// targetRollRate
// rollRateError
// rollCorrection
// Это позволяет анализировать работу каждого физического этапа независимо.
// ==================================================
struct PIDDebugData
{
    // ---------- Ошибки внешнего контура Angle error ----------

    float rollError;
    float pitchError;
    float yawError;

    // ---------- Выход внешнего контура Angle target ----------

    float targetRollRate;
    float targetPitchRate;
    float targetYawRate;

    // ---------- Ошибки внутреннего контура Rate error ----------

    float rollRateError;
    float pitchRateError;
    float yawRateError;

    // ---------- Выход внутреннего контура Rate target ----------

    float rollCorrection;
    float pitchCorrection;
    float yawCorrection;
};

PIDDebugData pidDebug;

// ==================================================
// КАСКАДНАЯ СТАБИЛИЗАЦИЯ
// Последовательность физических величин:
// rollError        [°]
// targetRollRate   [°/с]
// rollRateError    [°/с]
// rollCorrection   [единицы QuadMixer]
// Аналогично для Pitch.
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

    // telemetry data for transfer
    pidDebug.rollError  = rollError;
    pidDebug.pitchError = pitchError;
    pidDebug.yawError   = yawError;

    // ==================================================
    // ВНЕШНИЙ ANGLE PID
    // Вход:   rollError, pitchError                 [°]
    // Выход:  targetRollRate, targetPitchRate       [°/с]
    // Коэффициент Kp имеет размерность [1/с] и определяет коэффициент передачи:
    // targetRate = Kp × angleError
    // При изменении Kp физическая размерность не изменяется.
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

    // ошибка курса [°] -> требуемая угловая скорость [°/с]
    float targetYawRate = updatePID(
        yawError,
        imuDt,
        yawPidState,
        yawPidConfig
    );

    // telemetry data for transfer
    pidDebug.targetRollRate  = targetRollRate;
    pidDebug.targetPitchRate = targetPitchRate;
    pidDebug.targetYawRate = targetYawRate;

    // ==================================================
    // ПЕРЕДАЧА МЕЖДУ КОНТУРАМИ
    // targetRollRate, targetPitchRate         [°/с]
    // gyroX, gyroY                            [°/с]
    // Вычисляется ошибка скоростного контура:
    // rollRateError
    // pitchRateError                          [°/с]
    // Здесь встречаются два физических процесса:
    // внешний контур задаёт требуемую скорость,
    // гироскоп измеряет фактическую скорость.
    // ==================================================
    float rollRateError  = targetRollRate - state.gyroX;
    float pitchRateError = targetPitchRate - state.gyroY;
    float yawRateError = targetYawRate - state.gyroZ;

    // telemetry data for transfer
    pidDebug.rollRateError  = rollRateError;
    pidDebug.pitchRateError = pitchRateError;
    pidDebug.yawRateError = yawRateError;

    // ==================================================
    // ВНУТРЕННИЙ RATE PID
    // Вход:  rollRateError, pitchRateError         [°/с]
    // Выход: rollCorrection, pitchCorrection
    // Размерность выхода: единицы коррекции QuadMixer.
    // Коэффициенты Rate PID определяют,
    // насколько интенсивно необходимо изменить
    // тягу моторов для достижения требуемой
    // угловой скорости.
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

    // telemetry data for transfer
    pidDebug.rollCorrection  = rollCorrection;
    pidDebug.pitchCorrection = pitchCorrection;
    pidDebug.yawCorrection = yawCorrection;

    int32_t stabOutputLimit = STAB_OUTPUT_LIMIT;

    // ==================================================
    // ПЕРЕДАЧА В МИКШЕР
    // rollCorrection; pitchCorrection; yawCorrection
    // После данного участка величины больше
    // не являются физическими параметрами положения или скорости.
    // Это исполнительные команды, поступающие в QuadMixer.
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
// ARM использует значение канала из rcChannels[], но сам по себе
// не является частью CRSF-протокола. Это уже решение уровня поведения:
// можно ли сейчас разрешать включать моторы.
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
#define SELF_ARM_BEEP_THROTTLE 80
#define SELF_ARM_BEEP_TIME_MS 80
#define SELF_ARM_BEEP_PERIOD_MS 1500

// условия арминга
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

// =====================================================
// 8. MOTOR MIXER
//
// Микшер не должен знать про DShot, RMT и физическую отправку сигнала.
// Его задача: throttle + roll + pitch + yaw -> целевые значения моторов.
// =====================================================

/*
=====================================================
 MOTOR CORE
 форма функции ядра:

 MotorCore(
     int32_t outputCommand[MOTOR_COUNT],
     const int32_t targetCommand[MOTOR_COUNT],
 );

 Основная логика:
 - outputCommand[] — текущее выходное состояние ядра.
 - targetCommand[] — целевое состояние, входной параметр.
=====================================================
*/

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
    int32_t minThrottle,    // может быть вынесено позже в роутер-нормализатор команд (управляющих значений) но не факт!
    int32_t maxThrottle    // может быть вынесено позже в роутер-нормализатор команд (управляющих значений) но не факт
) {
    
    mixer.targetMotor[0] = throttle + pitch - roll - yaw; // M1 right rear
    mixer.targetMotor[1] = throttle - pitch - roll + yaw; // M2 right front
    mixer.targetMotor[2] = throttle + pitch + roll + yaw; // M3 left rear
    mixer.targetMotor[3] = throttle - pitch + roll - yaw; // M4 left front

    for (int i = 0; i < MOTOR_COUNT; i++) { // под сомнением, проверить можно ли перенести в нормализатор
        mixer.targetMotor[i] = constrain(
            mixer.targetMotor[i],
            minThrottle,
            maxThrottle
        );
    }
}

// версия TO-DO
// планируется максимально упростить работу цепочки,
// избавившись от расчета времени и ограничив максимально допустимое изменение за один шаг рабочего цикла loop

/*
RadioInput ───────────────┐
                          │
Stabilization / Sensors ──┤
                          ↓
CommandRouter / Normalizer
  принимает:
    - команды от радио
    - команды стабилизации

  формирует:
    - throttle / roll / pitch / yaw
                          ↓
Mixer
  принимает:
    - throttle / roll / pitch / yaw

  формирует:
    - targetMotor[]
                          ↓
MotorCore
  формирует:
    - motorCommand[]
*/

// ================= MOTOR ARRAY =================

// Текущее выходное состояние моторного ядра.
int32_t motorCommand[MOTOR_COUNT] = {0, 0, 0, 0};

/*
// =====================================================
// 9. COMMS / WIFI
// in current version removed of the execution loop
// wi-fi function is damaged for current chip
// moved to wi-wf bridge arcitecture
// =====================================================

#define COMMS_WIFI_ENABLED 1

const char* COMMS_SSID = "MiniDrone_Horizon";
const char* COMMS_PASS = "12345678";

WebServer commsServer(80);

String armStateToString(ArmState state) {
    switch (state) {
        case INITED:    return "INITED";
        case SELFARMED: return "SELFARMED";
        case DISARMED:  return "DISARMED";
        case ARMED:     return "ARMED";
        default:        return "UNKNOWN";
    }
}

void handleCommsRoot() {
    commsServer.send(
        200,
        "text/plain",
        "MiniDrone Horizon WiFi node\nUse /telemetry\n"
    );
}

void handleTelemetry() {
    String response = "";

    response += "timestamp_ms=" + String(millis()) + "\n";

    response += "roll=" + String(sensorState.roll, 2) + "\n";
    response += "pitch=" + String(sensorState.pitch, 2) + "\n";
    response += "yaw=" + String(sensorState.yaw, 2) + "\n";

    response += "gyroX=" + String(sensorState.gyroX, 2) + "\n";
    response += "gyroY=" + String(sensorState.gyroY, 2) + "\n";
    response += "gyroZ=" + String(sensorState.gyroZ, 2) + "\n";

    response += "throttleCmd=" + String(throttleCmd) + "\n";
    response += "rollCmd=" + String(rollCmd) + "\n";
    response += "pitchCmd=" + String(pitchCmd) + "\n";
    response += "yawCmd=" + String(yawCmd) + "\n";

    response += "motor1=" + String(motorCommand[0]) + "\n";
    response += "motor2=" + String(motorCommand[1]) + "\n";
    response += "motor3=" + String(motorCommand[2]) + "\n";
    response += "motor4=" + String(motorCommand[3]) + "\n";

    response += "armState=" + armStateToString(armState) + "\n";
    response += "imuDt=" + String(imuDt, 6) + "\n";

    commsServer.send(200, "text/plain", response);
}

void setupComms() {
#if COMMS_WIFI_ENABLED
    WiFi.softAP(COMMS_SSID, COMMS_PASS);

    commsServer.on("/", handleCommsRoot);
    commsServer.on("/telemetry", handleTelemetry);

    commsServer.begin();
#endif
}

void updateComms() {
#if COMMS_WIFI_ENABLED
    commsServer.handleClient();
#endif
}
*/

// =====================================================
// 10. DSHOT / RMT LOW LEVEL
//
// Этот блок физически отправляет уже готовые motorCommand[] в ESC.
// Он не должен знать про радио, ARM, микшер или режимы полёта.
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

// отправка управляющих значений на все моторы
void writeMotors() {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        send_dshot(i, motorCommand[i]);
    }
}

// =====================================================
// 11. MOTOR CORE
//
// Ядро не знает, откуда пришла цель: из теста, радио, стабилизатора или микшера.
// =====================================================

// ================= MOTOR CORE =================

/*Единственная рабочая функция моторного ядра.
 задает текущее состояние всех моторов
 Она НЕ знает про стартовый тест, режимы, крен, тангаж, yaw, arm/DISARMED.
 Она только приводит outputCommand[] к targetCommand[]. (приямой транзит)
 ограничение максимума разового изменения удалено.
*/
void MotorCore(
    int32_t outputCommand[MOTOR_COUNT],
    const int32_t targetCommand[MOTOR_COUNT]
) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        outputCommand[i] = targetCommand[i];
    }
}

/* total zero command
 Полный аварийный/служебный сброс моторной цепочки.
 Обнуляет:
 - текущий выход моторного ядра motorCommand[]
 - целевое задание микшера mixer.targetMotor[]
*/
void forceMotorStop() {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motorCommand[i] = 0;
        mixer.targetMotor[i] = 0;
    }
}

// ============================================================================
// 11.a  UART BRIDGE S3 -> C3
// Минимальный мост UART2.
// Передаёт реальное состояние IMU + команды + текущие motorCommand[].
// Без armState, без команд с C3, без RGB, без будущей логики.
// 
// Подключение:
// S3 GPIO1 (TX2) -> C3 GPIO5 (RX)
// S3 GPIO2 (RX2) <- C3 GPIO6 (TX)   // пока не используется
// GND <-> GND
// 5V  <-> 5V от общего источника
// ============================================================================

HardwareSerial BridgeSerial(2);

#define BRIDGE_UART_TX_PIN 1
#define BRIDGE_UART_RX_PIN 2
#define BRIDGE_UART_BAUD 921600

//#define BRIDGE_PACKET_HEADER 0x55AA // контроль. возможно уже не используется
#define BRIDGE_SEND_PERIOD_MS 20   // 50 Hz

#pragma pack(push, 1)

struct TelemetryPacketV2
{
    uint8_t  sync1;
    uint8_t  sync2;

    uint8_t  version;
    uint8_t  type;                  // Telemetry

    uint16_t payloadSize;

    uint32_t timestampMs;

    float roll;
    float pitch;
    float yaw;

    float gyroX;
    float gyroY;
    float gyroZ;

    int16_t throttleCmd;
    int16_t rollCmd;
    int16_t pitchCmd;
    int16_t yawCmd;

    uint16_t motor1;
    uint16_t motor2;
    uint16_t motor3;
    uint16_t motor4;

    uint8_t armState;
    uint8_t flags;

    float imuRollZero;
    float imuPitchZero;
    float imuRollZeroStd;
    float imuPitchZeroStd;
    float imuGyroStdX;
    float imuGyroStdY;
    float imuGyroStdZ;

    int16_t sliderP; // Sliders values used for tuning PID
    int16_t sliderD;

    PIDDebugData pid; // Packet for pid-tuning

    uint16_t crc16;
};

#pragma pack(pop)

TelemetryPacketV2 bridgePacket;
uint32_t lastBridgeSendMs = 0;

// ----------------------------------------------------------------------------

uint16_t bridgeCRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;

    while (length--)
    {
        crc ^= (uint16_t)(*data++) << 8;

        for (uint8_t i = 0; i < 8; i++)
        {
            if (crc & 0x8000)
            {
                crc = (crc << 1) ^ 0x1021;
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

// ----------------------------------------------------------------------------

void bridgeInit() {
    BridgeSerial.begin(
        BRIDGE_UART_BAUD,
        SERIAL_8N1,
        BRIDGE_UART_RX_PIN,
        BRIDGE_UART_TX_PIN
    );
}

// ----------------------------------------------------------------------------

void bridgeFillPacket() {
    bridgePacket.sync1 = 0xAA;
    bridgePacket.sync2 = 0x55;

    bridgePacket.version = 2;
    bridgePacket.type = 1;
    bridgePacket.payloadSize =
        sizeof(TelemetryPacketV2)
        - 2    // sync
        - 1    // version
        - 1    // type
        - 2    // payloadSize
        - 2;   // crc16

    bridgePacket.timestampMs = millis();

    bridgePacket.roll  = sensorState.roll;
    bridgePacket.pitch = sensorState.pitch;
    bridgePacket.yaw   = sensorState.yaw;

    bridgePacket.gyroX = sensorState.gyroX;
    bridgePacket.gyroY = sensorState.gyroY;
    bridgePacket.gyroZ = sensorState.gyroZ;

    bridgePacket.throttleCmd    = targetThrottle; // уточнить не меняется ли команда
    bridgePacket.rollCmd        = rollCmd;
    bridgePacket.pitchCmd       = pitchCmd;
    bridgePacket.yawCmd         = yawCmd;

    bridgePacket.motor1 = motorCommand[0];
    bridgePacket.motor2 = motorCommand[1];
    bridgePacket.motor3 = motorCommand[2];
    bridgePacket.motor4 = motorCommand[3];

    bridgePacket.armState = armState;
    bridgePacket.flags = 0;

    bridgePacket.imuRollZero = imuRollZero;
    bridgePacket.imuPitchZero = imuPitchZero;
    bridgePacket.imuRollZeroStd = imuRollZeroStd;
    bridgePacket.imuPitchZeroStd = imuPitchZeroStd;
    bridgePacket.imuGyroStdX = imuGyroStdX;
    bridgePacket.imuGyroStdY = imuGyroStdY;
    bridgePacket.imuGyroStdZ = imuGyroStdZ;

    bridgePacket.sliderP = rcChannels[SLIDER_TUNE_P_CHANNEL]; // sliders values
    bridgePacket.sliderD = rcChannels[SLIDER_TUNE_D_CHANNEL];

    bridgePacket.pid = pidDebug; // PID-debug data packet

    bridgePacket.crc16 = 0;
    bridgePacket.crc16 = bridgeCRC16(
        (const uint8_t *)&bridgePacket,
        sizeof(TelemetryPacketV2) - sizeof(uint16_t)
    );
}

// ----------------------------------------------------------------------------

void bridgeSendPacket() {
    bridgeFillPacket();

    BridgeSerial.write(
        (const uint8_t *)&bridgePacket,
        sizeof(TelemetryPacketV2)
    );
}

// ----------------------------------------------------------------------------

void bridgeUpdate() {
    uint32_t now = millis();

    if (now - lastBridgeSendMs < BRIDGE_SEND_PERIOD_MS) {
        return;
    }

    lastBridgeSendMs = now;
    bridgeSendPacket();
}

// =====================================================
// 12. ARDUINO ENTRY POINTS
//
// Здесь должна остаться только связка модулей:
// readCRSF -> Arming -> QuadMixer -> MotorCore -> writeMotors.
// =====================================================

// ================= ARDUINO =================

void setup() {
    //setupComms(); // wifi init
    setup_rmt();        // инициализация RMT каналов

    bridgeInit();       // UART2 init

    mpuBegin(); // инициализация МПУ
    imuCalibrate();
    calibrateMountingZero();
    updateSensorState();
    // targetYaw = sensorState.yaw; (дубликат ниже)

    // начальная коректировка нуля с учетом оффсет
    //imuRollZero = sensorState.roll;
    //imuPitchZero = sensorState.pitch;

    targetRoll = 0.0f;
    targetPitch = 0.0f;
    targetYaw = sensorState.yaw;

    forceMotorStop();   // Начальное состояние: все моторы в ноль.
    CRSFSerial.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);    // CRSF baud rate

    
    initedTimer = millis();
}

void loop() {

    //updateComms();

    readCRSF();             // запрос пакета CRSF
    
    // тайминг минимальной задержки
    uint32_t loopNowMicros = micros();
    if (loopNowMicros - lastLoopMicros < LOOP_PERIOD_US) {
        return;
    }
    lastLoopMicros = loopNowMicros;

    uint32_t now = millis();

    radioValid = (now - lastCrsfPacketTime) < FAILSAFE_TIMEOUT_MS; //обновление времени с момента получения последнего пакета
    
    armState = Arming(
        radioValid,
        now,
        initedTimer,
        rcChannels[ARM_CHANNEL]
    );

    if (armState == INITED) {

        // Сброс состояния пид регуляторов
        resetPID(rollPidState);
        resetPID(pitchPidState);
        resetPID(yawPidState);
        resetPID(rollRatePidState);
        resetPID(pitchRatePidState);
        resetPID(yawRatePidState);
        
        // держим ESC в активном idle-состоянии
        for (int i = 0; i < MOTOR_COUNT; i++) {
            mixer.targetMotor[i] = 0; // уменьшен с 48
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
            //targetThrottle = normalizeThrottle(rcChannels[SLIDER_TUNE_CHANNEL]); // испытания слайдера

            // Update ajustable PID-koefs from sloders
            updatePidTuningFromSliders();

            // Определение режима управления.
            // false - прямое ручное управление (Manual).
            // true  - Horizon: стик задаёт требуемый угол наклона, который далее отрабатывается каскадным PID.
            bool horizonMode = rcChannels[HORIZON_CHANNEL] > HORIZON_ON_THRESHOLD;
            static bool prevHorizonMode = false;

            // При смене режима необходимо очистить накопленное состояние обоих PID-контуров
            if (horizonMode != prevHorizonMode) {
                resetPID(rollPidState);
                resetPID(pitchPidState);
                resetPID(yawPidState);
                resetPID(rollRatePidState);
                resetPID(pitchRatePidState);
                resetPID(yawRatePidState);

                prevHorizonMode = horizonMode;
            }

            // Базовое ручное управление. В обычном режиме значения 
            // стиков напрямую становятся командами микшера.
            rollCmd     = normalizeAxis(rcChannels[0]);
            pitchCmd    = normalizeAxis(rcChannels[1]);
            yawCmd      = normalizeAxis(rcChannels[3]);

            if (horizonMode) {

                // В режиме Horizon стики больше не управляют моторами напрямую.
                // Они задают требуемый угол наклона аппарата,
                // который становится заданием для внешнего Angle PID-регулятора.
                targetRoll  = normalizeAngle(rcChannels[0]);
                targetPitch = normalizeAngle(rcChannels[1]);

                // Расчёт каскадной стабилизации: targetAngle; Angle PID; targetRate; Rate PID; rollCorrection / pitchCorrection
                updateSensorState();

                // Стик Yaw задаёт скорость изменения целевого курса.
                // При отпущенном стике yawCmd == 0, поэтому targetYaw
                // остаётся равным последнему заданному направлению.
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

                // Выход каскадного стабилизатора заменяет ручные команды Roll/Pitch.
                // После этого в QuadMixer поступают уже готовые исполнительные коррекции.
                    rollCmd = stabOutput.rollCmd;
                    pitchCmd = stabOutput.pitchCmd;
                    yawCmd = stabOutput.yawCmd;
            }

            // вызов микшера расчет целевых значений для моторного ядра
            QuadMixer(
                targetThrottle,
                rollCmd,
                pitchCmd,
                yawCmd,
                48,
                THROTTLE_MAX
            );
            
            MotorCore(
                motorCommand,   // выходной массив DShot
                mixer.targetMotor    // целевой массив моторов от микшера
            );

        } else if (armState == SELFARMED) {

            updateSensorState();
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
        
        } else if (armState == DISARMED) {

            // Сброс состояния ПИД-регуляторов
            resetPID(rollPidState);
            resetPID(pitchPidState);
            resetPID(yawPidState);
            resetPID(rollRatePidState);
            resetPID(pitchRatePidState);
            resetPID(yawRatePidState);

            forceMotorStop();   
        } else {
        forceMotorStop();   
    }

    // DShot-поток не останавливается.
    writeMotors();

    bridgeUpdate();

}
