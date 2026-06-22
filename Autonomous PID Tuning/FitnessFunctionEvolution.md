# Mini Drone AI Tuning Project

## Phase 2 — Fitness Function Evaluation and Evolution

### Objective

Develop a repeatable procedure for evaluating, validating, and improving the fitness function used by the genetic algorithm.

The purpose of this phase is not to optimize PID coefficients directly.

The purpose is to determine whether the fitness function correctly predicts real-world controller performance.

---

# General Principle

The genetic algorithm operates entirely on the PC.

The test stand is used only for validation of selected candidates.

The test stand validates:

* PID candidates
* fitness-function quality

---

# Fitness Function Structure

The fitness function consists of three modification levels:

## Level 1 — Weight Coefficients

Weight coefficients define the relative importance of existing criteria.

Possible criteria:

### W1

Attitude error

* Roll error
* Pitch error

### W2

Settling time

Time required to return to target state.

### W3

Oscillation level

Residual oscillation after stabilization.

### W4

Angular rate

Gyro-based response aggressiveness.

### W5

Stability indicator

Number of warning events.

---

## Level 2 — Additional Criteria

Added only if weight modification is insufficient.

Possible additions:

### C1

Overshoot

### C2

Time to warning event

### C3

Stable hold duration

Only one new criterion should be introduced per revision cycle.

---

## Level 3 — Penalties

Used only after weight and criteria adjustments have been exhausted.

Possible penalties:

### P1

Warning event

### P2

Safety trigger

### P3

Recovery failure

Penalties should be applied gradually and only when justified by experimental results.

---

# Fitness Function Versioning

Fitness functions are versioned as:

Fitness_vA.B.C

Where:

A = weight configuration version

B = criteria set version

C = penalty configuration version

Examples:

Fitness_v1.1.1

Initial configuration

Fitness_v2.1.1

Modified weights

Fitness_v2.2.1

Additional criterion introduced

Fitness_v2.2.2

Penalty configuration modified

---

# Evaluation Procedure

## Step 1

Select fitness-function version.

Example:

Fitness_v1.1.1

---

## Step 2

Execute multiple independent GA runs.

Recommended:

20 independent runs

Each run uses:

* different random seed
* same fitness function
* same source data

---

## Step 3

Collect best PID candidate from each run.

Result:

20 best candidates

---

## Step 4

Analyze candidate distribution.

Questions:

* Are candidates converging to a common region?
* Are multiple disconnected solution regions appearing?
* Are previously rejected regions selected again?

---

## Step 5

Select real-world validation candidates.

Recommended:

Top 3 candidates

Selection should favor:

* convergence
* diversity
* consistency

---

# Real Stand Validation

Each candidate undergoes identical test scenarios.

Possible tests:

* horizon hold
* positive roll command
* negative roll command
* positive pitch command
* negative pitch command
* return to neutral position
* external disturbance recovery

---

# Candidate Classification

After testing, each candidate is classified.

## Accepted

Behavior matches fitness prediction.

## Rejected

Behavior does not match fitness prediction.

Possible reasons:

* oscillation
* instability
* excessive response
* insufficient response
* safety trigger
* recovery failure

---

# Rejected Candidate Database

All rejected candidates are stored.

Required fields:

* PID coefficients
* fitness value
* fitness version
* rejection reason
* test date

Example:

PID:

P = 12
I = 0
D = 4

Fitness:

v1.1.1

Result:

Rejected

Reason:

Oscillation

---

# Behavioral Region Mapping

The goal is not only to identify bad candidates.

The goal is to identify bad regions.

Example:

Region A

P = 20–40
D = 0–2

Behavior:

Oscillation tendency

---

Region B

P = 0–3
D = 0–1

Behavior:

Weak stabilization

---

Over time these regions form a behavioral map of the PID parameter space.

---

# Fitness Function Modification Strategy

Modification order is strictly controlled.

## Stage 1

Modify weights only.

No new criteria.

No new penalties.

---

## Stage 2

Introduce one new criterion.

Repeat evaluation cycle.

---

## Stage 3

Introduce penalties if required.

Repeat evaluation cycle.

---

# Rule for Any Modification

Any modification to:

* weights
* criteria
* penalties

creates a new fitness-function version.

A new version requires:

* 20 independent GA runs
* candidate analysis
* comparison against rejected database
* candidate selection
* stand validation

---

# Stand Admission Rule

Candidates are not automatically sent to the stand.

Before validation:

1. Compare with rejected database.
2. Check for convergence.
3. Check behavioral region.
4. Verify meaningful difference from previously rejected solutions.

Only then proceed to real-world testing.

---

# Success Criterion

A fitness function is considered validated when:

* independent GA runs converge to similar regions;
* selected candidates behave as predicted;
* rejected regions remain rejected;
* real-world validation confirms simulated ranking.

At this point the fitness function becomes the baseline for future PID optimization.
