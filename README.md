# Mini Drone ESP32 MVP

Educational and experimental mini-drone project based on ESP32-S3, ELRS/CRSF radio input, MPU6500 IMU, Quad X mixer and DShot motor control.

![Mini Drone](images/MiniDroneSideView.jpg)

This repository describes the current MVP version: a minimal flight-control core intended for basic stabilization experiments, radio control, motor mixing and gradual development into a reproducible STEM/DIY platform.

## Current MVP focus

- ESP32-S3 flight-control core
- ELRS / CRSF radio input
- MPU6500 IMU for roll, pitch and yaw-rate estimation
- Quad X motor mixer
- DShot motor output through ESP32 RMT
- Basic horizon stabilization experiments

## Potential Research Directions

The current MVP focuses on the core flight stabilization functions and can be used as a foundation for further experimental work and student projects.

Possible directions include:

- Altitude Hold
- Optical Flow Navigation
- Visual Position Estimation
- Sensor Fusion
- Autonomous Flight Modes
- Adaptive PID Tuning
- Energy-Efficient Flight Strategies
- Indoor Navigation Methods
- Swarm Interaction Experiments

## Repository structure

firmware/   Main Arduino firmware files
docs/       MVP documentation and assembly guide
hardware/   Wiring, pinout and component notes
stl/        3D printable frame parts, when ready
tests/      Test notes and checklists
media/      Images, diagrams and demo material

## Status

Work in progress. The project is currently focused on basic horizon stabilization and safe test procedures.
