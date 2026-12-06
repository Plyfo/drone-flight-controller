# Quadcopter Flight Controller: 10-Channel Radio Integration

Write the software that lets a pilot fly a quadcopter with a 10-channel radio transmitter. Your code reads the channels, applies flight physics and safety rules, and outputs four motor commands 50 times per second.

---

## Contents

1. [Learning Objectives](#learning-objectives)
2. [System Overview](#system-overview)
3. [Channel Map](#channel-map)
4. [Repository Layout](#repository-layout)
5. [Getting Started](#getting-started)
6. [Assignment Tasks](#assignment-tasks)
7. [Bonus Sections](#bonus-sections)
8. [Testing Your Work](#testing-your-work)
9. [Safety Rules](#safety-rules)
10. [Deliverables](#deliverables)
11. [Grading Rubric](#grading-rubric)

---

## Learning Objectives

By the end of this project you will be able to:

- Read and validate integer data from a hardware device.
- Convert between measurement scales using linear mapping.
- Apply Newton's laws, vectors and kinematics to a real machine.
- Explain how a quadcopter rolls, pitches and yaws using torque.
- Write safety logic (arming, emergency stop, failsafe) as a state machine.
- Test code with automated unit tests before running it on hardware.

---

## System Overview

```
 ┌──────────────┐   radio   ┌──────────┐  10 ints  ┌──────────────────┐  4 ints  ┌────────┐
 │ Transmitter  │ ────────► │ Receiver │ ────────► │ FlightController │ ───────► │ Motors │
 │ sticks/btns  │           │          │  (µs)     │   update(frame)  │   (µs)   │ M1–M4  │
 └──────────────┘           └──────────┘           └──────────────────┘          └────────┘
```

Every 0.02 s (50 Hz):

1. The receiver delivers a **frame**: a list of 10 integers between 1000 and 2000.
2. `FlightController.update(frame)` validates it, processes buttons, converts sticks to setpoints and mixes them.
3. Four integers between 1000 and 2000 go to the motor speed controllers.

---

## Channel Map

All values are **integers in microseconds (µs)**.

The sticks use the **AETR** channel order with **Mode 2** sticks (throttle on the left stick). This is the same layout as the VelociDrone controller setup used in practice sessions, so stick movements in the simulator and on the real drone match.

### Joystick channels (CH1–CH5)

| Channel | Control | Input | 1000 µs | 1500 µs | 2000 µs |
|---|---|---|---|---|---|
| **CH1** | Roll | Right stick ← → | Full left | Level | Full right |
| **CH2** | Pitch | Right stick ↓ ↑ | Full back | Level | Full forward |
| **CH3** | Throttle | Left stick ↓ ↑ | No power | Half power | Full power |
| **CH4** | Yaw | Left stick ← → | Turn left | No turn | Turn right |
| **CH5** | Gimbal tilt | Auxiliary axis | Camera down | 45° | Horizon |

### Button channels (CH6–CH9)

Released = **1000**, pressed = **2000**.

| Channel | Button | Action | Trigger |
|---|---|---|---|
| **CH6** | ARM | Arm or disarm the motors | On press (rising edge) |
| **CH7** | MODE | Cycle Stabilize → Altitude Hold → Position Hold | On press (rising edge) |
| **CH8** | WIND COMP | Toggle wind compensation (Bonus B) | On press (rising edge) |
| **CH9** | E-STOP | Cut all motors immediately | While held |

### System channel (CH10)

| Channel | Name | 1000 µs | 2000 µs |
|---|---|---|---|
| **CH10** | Link status | Radio link OK | Signal lost: enter failsafe |

CH10 is set by the receiver, not by the pilot.

---

## Repository Layout

```
drone-flight-controller/
├── README.md                         ← you are here
├── SUBMISSION.md                     ← fill in and submit with your code
├── requirements.txt
├── run_simulation.py                 ← bench test with scripted inputs
├── docs/
│   ├── PHYSICS_EQUATION_SHEET.md     ← every equation you need
│   ├── BONUS_A_STABILITY_CALIBRATION.md
│   └── BONUS_B_WIND_COMPENSATION.md
├── flight_controller/
│   ├── config.py                     ← constants (PROVIDED, complete)
│   ├── channels.py                   ← Part 1
│   ├── physics.py                    ← Part 2
│   ├── mixer.py                      ← Part 3
│   ├── controller.py                 ← Part 4
│   ├── hardware.py                   ← Part 5
│   ├── calibration.py                ← Bonus A
│   └── wind.py                       ← Bonus B
└── tests/                            ← automated checks for every part
```

Every function you must write currently ends in `raise NotImplementedError`. Replace that line with your code. **Do not change function names, parameters or return types.** The tests and the rest of the program depend on them.

---

## Getting Started

**Requirements:** Python 3.10 or newer.

```bash
git clone <repository-url>
```

```bash
cd drone-flight-controller
```

```bash
python -m pip install -r requirements.txt
```

```bash
python -m pytest
```

Every test fails at the start. That is expected. Your job is to make them pass, one part at a time.

---

## Assignment Tasks

Complete the parts in order. Each part builds on the one before it.

### Part 1: Reading the Channels (`channels.py`)

| Function | Parameters | Returns |
|---|---|---|
| `validate_frame` | `frame: list[int]` | `bool` |
| `get_channel` | `frame: list[int], channel: int` | `int` |
| `clamp` | `value, low, high` | same type as `value` |
| `apply_deadband` | `value_us: int, center_us: int = 1500, deadband_us: int = 20` | `int` |
| `normalize_stick` | `value_us: int` | `float` (−1.0 … +1.0) |
| `normalize_throttle` | `value_us: int` | `float` (0.0 … 1.0) |

### Part 2: Flight Physics (`physics.py`)

| Function | Parameters | Returns |
|---|---|---|
| `mph_to_mps` | `speed_mph: float` | `float` m/s |
| `weight_newtons` | `mass_kg: float, g: float = 9.81` | `float` N |
| `hover_throttle` | `mass_kg: float, max_total_thrust_n: float, g: float = 9.81` | `float` (0.0 … 1.0) |
| `stick_to_tilt_deg` | `stick: float, max_tilt_deg: float = 30` | `float` degrees |
| `stick_to_yaw_rate` | `stick: float, max_rate_dps: float = 180` | `float` deg/s |
| `stick_to_gimbal_deg` | `stick: float, min_deg: float = -90, max_deg: float = 0` | `float` degrees |
| `horizontal_acceleration` | `tilt_deg: float, g: float = 9.81` | `float` m/s² |
| `thrust_for_level_flight` | `mass_kg: float, tilt_deg: float, g: float = 9.81` | `float` N |
| `net_vertical_acceleration` | `thrust_n: float, mass_kg: float, tilt_deg: float = 0, g: float = 9.81` | `float` m/s² |
| `update_altitude` | `altitude_m, velocity_mps, acceleration_mps2, dt_s` | `(float, float)` |

### Part 3: Motor Mixing (`mixer.py`)

| Function | Parameters | Returns |
|---|---|---|
| `mix_quad_x` | `throttle: float, roll: float, pitch: float, yaw: float` | `(m1, m2, m3, m4)` floats 0.0 … 1.0 |
| `motor_to_pwm` | `command: float` | `int` µs (1000 … 2000) |

### Part 4: The Flight Controller (`controller.py`)

| Function / Method | Parameters | Returns |
|---|---|---|
| `is_button_pressed` | `value_us: int` | `bool` |
| `is_rising_edge` | `previous_us: int, current_us: int` | `bool` |
| `FlightController.can_arm` | `frame: list[int]` | `bool` |
| `FlightController.process_buttons` | `frame: list[int]` | `None` (updates state) |
| `FlightController.compute_setpoints` | `frame: list[int]` | `Setpoints` |
| `FlightController.failsafe_outputs` | none | `list[int]` (4 values) |
| `FlightController.update` | `frame: list[int]` | `list[int]` (4 values) |

### Part 5: Hardware Interface (`hardware.py`)

| Function | Parameters | Returns |
|---|---|---|
| `read_receiver_frame` | none | `list[int]` (10 values) |
| `write_motor_outputs` | `outputs: list[int]` | `None` |

Part 5 depends on the receiver and motor hardware on your airframe. Your instructor will provide the hardware details. Complete Parts 1–4 first; they run entirely on a laptop.

---

## Bonus Sections

| Bonus | Topic | Guide | Code |
|---|---|---|---|
| **A** | Stability calibration and stick feel: trims, endpoints, deadband, expo, hover-centered throttle, tilt compensation | [BONUS_A_STABILITY_CALIBRATION.md](docs/BONUS_A_STABILITY_CALIBRATION.md) | `calibration.py` |
| **B** | Wind compensation from a forecast (e.g. *Denver: wind from the north at 4 mph*) | [BONUS_B_WIND_COMPENSATION.md](docs/BONUS_B_WIND_COMPENSATION.md) | `wind.py` |

---

## Testing Your Work

Run every test:

```bash
python -m pytest
```

Run one part at a time:

```bash
python -m pytest tests/test_part1_channels.py -v
```

Run the bench simulation (after Parts 1–4 are complete):

```bash
python run_simulation.py
```

Expected simulation output once your controller works (input column omitted):

```
step                           M1-M4                    armed  mode
Power on, everything idle      [1000, 1000, 1000, 1000] False  STABILIZE
Press ARM                      [1080, 1080, 1080, 1080] True   STABILIZE
Throttle to 60%                [1600, 1600, 1600, 1600] True   STABILIZE
Roll right half stick          [1700, 1500, 1500, 1700] True   STABILIZE
Pitch forward half stick       [1500, 1500, 1700, 1700] True   STABILIZE
Yaw right full stick           [1450, 1750, 1450, 1750] True   STABILIZE
Signal lost (CH10)             [1378, 1378, 1378, 1378] True   ALTITUDE_HOLD
EMERGENCY STOP held            [1000, 1000, 1000, 1000] False  ALTITUDE_HOLD
```

---

## Safety Rules

1. **Propellers OFF** for all bench testing, calibration and code changes.
2. Every test in `tests/` must pass before the drone is powered with propellers on.
3. Test the **emergency stop (CH9)** and **failsafe (CH10)** with propellers off before every flight.
4. First flights take place outdoors or in a netted area, with the instructor present.
5. Never arm the drone while holding it or while anyone is within 5 m.

---

## Deliverables

1. Your completed `flight_controller/` package.
2. All core tests passing (`tests/test_part1` through `tests/test_part4`).
3. `SUBMISSION.md` completed, including the analysis questions for any bonus you attempt.
4. Commit history showing steady progress (at least one commit per part).

---

## Grading Rubric

| Category | Points |
|---|---|
| Part 1: Channels (all tests pass) | 15 |
| Part 2: Physics (all tests pass) | 20 |
| Part 3: Mixer (all tests pass) | 15 |
| Part 4: Controller (all tests pass) | 25 |
| Part 5: Hardware interface (works on bench, props off) | 10 |
| Code quality: readable names, comments where needed, no magic numbers | 10 |
| `SUBMISSION.md`: reflection and core questions | 5 |
| **Core total** | **100** |
| Bonus A: Calibration (tests + analysis questions) | +10 |
| Bonus B: Wind compensation (tests + analysis questions) | +10 |
