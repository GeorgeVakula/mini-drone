# Mini Drone AI Tuning Project
## Phase 1 — Platform Identification and Test Infrastructure

## Objective

Create a test infrastructure for experimental identification of a mini drone stabilization system.

The purpose of Phase 1 is:

- establish communication between PC and ESP32;
- collect experimental data;
- determine operating conditions of the platform;
- determine balance state of the platform;
- prepare data required for future fitness-function design.

PID optimization and genetic algorithm development are NOT part of Phase 1.

---

# System Architecture

## PC

The PC acts as:

- virtual pilot;
- test coordinator;
- telemetry logger;
- data analysis node;
- genetic algorithm host (future phase).

The PC generates all test commands.

---

## ESP32

The ESP32 acts as:

- stabilization controller;
- motor controller;
- telemetry source;
- safety controller.

The ESP32 executes received commands and reports system state.

The ESP32 is not responsible for:

- fitness calculation;
- genetic algorithm execution;
- experiment planning.

---

# Communication

## PC → ESP32

Commands equivalent to pilot input:

- ARM
- DISARM
- THROTTLE
- ROLL
- PITCH
- YAW

Additional service commands:

- LOAD_PID
- START_LOGGING
- STOP_LOGGING
- GET_STATUS

---

## ESP32 → PC

Telemetry:

- Roll
- Pitch
- GyroX
- GyroY
- GyroZ

Motor outputs:

- Motor1
- Motor2
- Motor3
- Motor4

System state:

- Armed
- Test Mode
- Warning
- Safety Triggered
- Recovery State

---

# Test Stand

Available degrees of freedom:

- Roll
- Pitch
- Yaw

Possible future extension:

- Limited vertical displacement

Current project does not require vertical displacement.

---

# Safety Layer

## Warning Threshold

7°

Purpose:

- indicate potentially unstable behavior;
- continue experiment.

---

## Hard Safety Threshold

10°

Purpose:

- prevent loss of control;
- terminate unsafe experiment.

When exceeded:

1. Stop current experiment.
2. Attempt recovery.
3. If recovery fails:
   - stop motors.
4. Generate report.
5. Send report to PC.

---

# Startup Procedure

## IMU Calibration

Performed automatically during startup.

Measurements:

- Gyro offsets
- Roll offset
- Pitch offset

Calibration data is stored and used throughout operation.

---

## RGB LED Indication

Suggested states:

- Yellow — Calibration
- Green — Ready
- Blue — Test Mode
- Red — Error

---

# Phase 1 Tests

## Test 1 — Dynamic Idle Identification

### Purpose

Determine stable idle level and vibration characteristics.

### Procedure

PC gradually increases throttle from minimum arm value.

Example:

120
130
140
150
...

Record:

- Roll
- Pitch
- GyroX
- GyroY
- GyroZ

### Result

Determine:

- stable idle level;
- vibration level;
- first noticeable dynamic response.

---

## Test 2 — Working Thrust Identification

### Purpose

Determine usable thrust region.

### Procedure

PC gradually increases throttle.

Example:

130
140
150
...
until safety threshold or predefined limit.

Record:

- Roll
- Pitch
- GyroX
- GyroY
- GyroZ

### Result

Determine:

- working thrust range;
- maximum safe test thrust;
- region of predictable response.

---

## Test 3 — Balance Vector Identification

### Purpose

Determine balanced motor configuration.

### Procedure

Start from equal motor values.

Example:

150
150
150
150

Observe:

- Roll
- Pitch
- Yaw rate

Apply small corrections:

151
150
150
150

or

150
151
150
149

until minimum attitude error is achieved.

### Balance Error

error = |roll| + |pitch|

Yaw is monitored but not optimized during Phase 1.

### Result

Determine:

Motor Balance Vector

Example:

M1 = +2
M2 = -1
M3 = +1
M4 = 0

relative to equal thrust configuration.

This vector becomes the reference state for future experiments.

---

# Data To Be Stored

For each sample:

- timestamp
- roll
- pitch
- gyroX
- gyroY
- gyroZ
- motor1
- motor2
- motor3
- motor4

Optional:

- warning flag
- safety flag
- recovery flag

---

# Output of Phase 1

## Calibration Data

- Roll offset
- Pitch offset
- Gyro offsets

## Dynamic Idle Data

- Stable idle value
- Vibration characteristics

## Working Thrust Data

- Operating thrust range
- Safe testing range

## Balance Data

- Motor Balance Vector

---

# Preparation For Phase 2

Phase 1 should provide all information required to build a fitness function.

Candidate fitness inputs:

- control command
- roll angle
- pitch angle
- roll rate
- pitch rate
- warning events
- safety events

---

# Phase 2 — PID Optimization

Genetic algorithm executes entirely on PC.

Workflow:

Experimental Data
↓
Fitness Evaluation
↓
Genetic Algorithm
↓
New PID
↓
Upload PID to ESP32
↓
Run Test
↓
Collect Results
↓
Repeat

The genetic algorithm never controls motors directly.

The algorithm only generates PID coefficients.

---

# Phase 3 — Stabilization Testing

PC loads PID coefficients.

PC acts as virtual pilot and generates test scenarios:

Examples:

- Roll +5°
- Roll -5°
- Pitch +5°
- Pitch -5°
- Return to horizon

Additional tests:

- External disturbance by operator
- Recovery after manual displacement

Evaluation metrics:

- response time
- overshoot
- oscillation level
- settling time
- safety events

---

# Completion Criteria

Phase 1 is complete when:

1. Wi-Fi communication is stable.
2. PC can act as virtual pilot.
3. Telemetry is logged.
4. Dynamic idle level is identified.
5. Working thrust range is identified.
6. Balance vector is identified.
7. Data required for fitness-function design is available.
