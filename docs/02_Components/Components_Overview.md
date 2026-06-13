# Mini Drone — Components Overview

## Purpose

This document describes the main hardware components used in the current Mini Drone MVP platform and explains their roles within the system.

---

# Flight Controller

## ESP32-S3 SuperMini

<img src="images/esp32s3.png" width="300">

Main processing unit of the drone.

Requires 4 RMT channels to operate motors.

### Responsibilities

### Improved

* radio communication processing
* IMU data acquisition
* mixer calculations
* motor control

### Possible upgrade

* telemetry generation*
* stabilization algorithms*

---

# Radio Receiver 2.4 GHz

<img src="images/elrs24.png" width="300">

## ExpressLRS (ELRS)

Provides low-latency communication between the pilot and the drone.

### Responsibilities

* receiving control commands
* transmitting telemetry data

### Interface

UART communication by CRSF protocol

---

# Inertial Measurement Unit (IMU)

<img src="images/mpu6500.png" width="300">

## MPU6500

Primary motion sensor.

### Measures

* angular velocity
* linear acceleration

### Used for

* attitude estimation
* stabilization
* motion analysis

### Current configuration

Connected to I2C communication.

### Future option

Rewire to SPI communication.

---

# Barometric Sensor

<img src="images/baro280.png" width="300">

## BMP280

Measures atmospheric pressure.

### Used for

* altitude estimation
* vertical motion analysis
* future altitude-hold experiments

### Interface

I2C

---

# Electronic Speed Controllers (ESC)

<img src="images/hakrc15.png" width="300">

## 4-in-1 Brushless Motor Controller

### Responsibilities

* motor power regulation
* DShot command reception

### Control protocol

DShot150

---

# Motors

<img src="images/motors1503.png" width="300">

## 1503 Brushless Motors

Provide thrust and attitude control.

### Configuration

Four motors used in Quad X layout.

### Function

Lift generation and rotational axis control.

---

# Power System

### Components

* Li-Po 3S Battery
* DC-DC Converter Mini360
* PDB +5V / +3.3V / GND

<img src="images/mini360.png" width="300">

### Function

Power supplying control and power circuits.

---

# Frame

Custom lightweight 3D printed frame.

### Related documentation

Frame and STL section.

---

# Propellers

<img src="images/propellers.png" width="300">

Provide aerodynamic thrust and opposite direction torque self-compensation.

---

# System Overview

Current MVP consists of:

Radio → ELRS → ESP32-S3 → Mixer → ESC → Motors

### Sensors to be improved

MPU6500 → ESP32-S3

BMP280 → ESP32-S3

The platform is intentionally focused on the core flight stabilization functions and serves as a foundation for further research and development.
