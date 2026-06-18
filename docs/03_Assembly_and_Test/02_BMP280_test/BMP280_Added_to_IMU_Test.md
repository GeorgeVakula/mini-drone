# BMP280 Added to IMU Test

## Quick Navigation

This test extends the MPU6500 test environment.

All MPU6500 functionality from the previous section is included here together with BMP280 integration.

New to BMP280 integration?
→ Continue reading this section.

Already familiar with MPU6500 and BMP280 operation?
→ Review the test files and expected output, then proceed to 03_WiFi_IMU_Test.

Experienced developer?
→ Proceed to the next relevant section.

## Purpose

This test extends the previous MPU6500 validation by adding a BMP280 barometric sensor.

The goal is to verify simultaneous operation of both sensors and confirm that barometric data can be acquired together with IMU measurements before integrating the system into the final drone assembly.

This test is intended for component validation and early sensor integration only.

---

## Recommended Test Order

1. Run IMU_Baro.ino.

2. Verify that both MPU6500 and BMP280 provide valid data.

3. If the BMP280 is not detected or produces invalid readings, run I2C_Scanner.ino to diagnose communication problems.

4. Resolve wiring, address or power issues before continuing.

---

## Test Files

### IMU_Baro.ino

Main integration test.

Used to verify simultaneous operation of:

* MPU6500
* BMP280

The sketch outputs IMU and barometric data through Serial Monitor for observation and validation.

### I2C_Scanner.ino

Diagnostic utility.

This sketch should only be used if IMU_Baro.ino fails to detect one or more sensors.

Typical uses:

* checking I2C addresses
* verifying wiring
* detecting missing devices
* troubleshooting sensor communication

---

## Board Configuration

The sketch supports both development and flight-controller configurations.

### ESP32-C3 Test Mode

Used for breadboard testing and sensor validation.

### ESP32-S3 Flight Controller Mode

Used for the final Mini Drone hardware configuration.

Only one board configuration should be enabled at a time.

---

## Expected Output

The Serial Monitor should display valid information from both sensors.

Expected observations:

* stable roll and pitch values
* changing acceleration values when the board is moved
* valid pressure readings
* valid temperature readings
* changing altitude estimation

Sensor outputs should react logically to board movement and environmental changes.

---

## Important Notes

This test relies on Serial Monitor output.

It should be completed before enabling the final motor-control firmware based on Legacy RMT.

BMP280 validation does not replace later altitude-control testing. The purpose of this stage is only to confirm correct sensor operation and successful integration with the MPU6500 test environment.
