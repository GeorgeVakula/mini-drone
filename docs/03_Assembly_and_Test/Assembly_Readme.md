# Assembly and Test Guide

## Purpose

This section describes the recommended assembly and verification process for the Mini Drone MVP platform.

Unlike many hobby projects that are assembled completely before the first power-up, this project follows an incremental integration approach. Each subsystem is tested before becoming part of the final flight controller assembly.

The goal is to simplify troubleshooting, reduce integration risks and help users understand the function of each subsystem before combining them into a complete flying platform.

---

## Assembly Philosophy

The project follows three basic principles:

### Test Before Integration

Whenever possible, individual components should be tested before installation into the drone.

Examples include:

* sensor verification on a breadboard
* receiver communication tests
* power system voltage checks

This approach helps identify faulty components and wiring problems before they become difficult to locate inside the assembled system or issues that may lead to a critical component damaging.

---

### Integrate Step by Step

The platform should be assembled gradually.

After each new subsystem is added, a dedicated test should be performed before proceeding to the next stage.

This method reduces the number of unknown variables and makes troubleshooting significantly easier.

---

### One Change — One Test

Avoid introducing multiple major changes at the same time.

Whenever a new subsystem, firmware feature or hardware modification is added, perform a verification test before continuing with development.

---

## Important Notes

Several early tests rely on Serial Monitor and Serial Plotter output.

For this reason, sensor and communication validation should be completed before enabling the final motor control firmware.

The current motor control implementation uses Legacy RMT for DShot communication. This configuration may interfere with Serial Monitor operation and should be considered during the assembly process.

---

## Recommended Assembly and Test Sequence

### Stage 1 — Component Validation

* BMP280 test
* MPU6500 test
* ELRS receiver test

These tests can be performed on a breadboard before the drone frame is assembled.

---

### Stage 2 — Power System Check

Verify:

* battery connections
* DC-DC converter operation
* output voltages
* polarity

---

### Stage 3 — ESC and Motor Test

Verify:

* ESC operation
* motor functionality
* motor numbering
* motor rotation direction

---

### Stage 4 — Mixer and Control Test

Verify:

* radio channel mapping
* mixer operation
* motor response to control inputs

---

### Stage 5 — IMU Reaction Test

Verify:

* IMU axis orientation
* gyro direction
* stabilization response
* motor correction direction

---

### Stage 6 — First Flight Preparation

Perform final inspection and prepare the platform for initial flight testing.
