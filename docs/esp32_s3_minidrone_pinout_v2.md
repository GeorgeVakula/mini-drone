# ESP32-S3 Mini Drone — Pinout and Connection Stages

## Current Base Pinout

| GPIO | Purpose |
|---|---|
| 4 | Motor 1 |
| 5 | Motor 2 |
| 6 | Motor 3 |
| 7 | Motor 4 |
| 8 | BMP280 SDA |
| 9 | BMP280 SCL |
| 10 | MPU6500 INT |
| 11 | MPU6500 SCL/SCLK |
| 12 | MPU6500 SDA/SDI |
| 13 | MPU6500 AD0/SD0 |
| 3 | MPU6500 NCS |
| GPIO44 (RX) | ELRS / ESP32-C3 input |
| GPIO43 (TX) | Telemetry / ESP32-C3 output |

---

# Sensor Connection Logic

## BMP280

BMP280 is connected only through I2C.

```text
GPIO8  → SDA
GPIO9  → SCL
```

---

## MPU6500

The MPU6500 is routed in a hybrid way to support:

- initial operation over I2C
- later migration to SPI
- no PCB rewiring required

### Shared Routing

```text
GPIO11 → SCL/SCLK
GPIO12 → SDA/SDI
GPIO13 → AD0/SD0
GPIO3  → NCS
GPIO10 → INT
```

---

# Stage 1 — Initial Build (I2C MPU6500)

MPU6500 works over I2C.

```text
GPIO11 → SCL/SCLK
GPIO12 → SDA/SDI

NCS → HIGH
AD0/SD0 → LOW or HIGH
```

Notes:

- BMP280 uses a separate I2C bus
- MPU6500 has its own dedicated routing
- avoids conflicts between IMU and barometer wiring
- allows future SPI transition

---

# Stage 2 — Future Migration to SPI

Later MPU6500 can switch to SPI without PCB redesign.

```text
GPIO11 → SCLK
GPIO12 → MOSI / SDI
GPIO13 → MISO / SDO
GPIO3  → CS / NCS
```

Advantages:

- faster IMU communication
- reduced I2C timing conflicts
- better scalability for higher update rates
- preserved PCB layout

---

# UART Usage

## Current Stage

```text
GPIO44 RX ← ELRS receiver
GPIO43 TX → telemetry/debug
```

## Future Multi-Level Architecture

```text
GPIO44 RX ← ESP32-C3 high-level controller
GPIO43 TX → telemetry/state data to ESP32-C3
```

ESP32-S3 remains the low-level stabilization core.

---

# Reserved Philosophy

ESP32-S3 lower level should contain only:

- IMU
- barometer
- stabilization
- mixer
- motor control
- fast communication

High-level features should later move to ESP32-C3:

- logging
- SD card
- telemetry processing
- failsafe logic
- optical flow
- state analysis
