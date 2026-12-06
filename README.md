# Flight Controller: RadioMaster T8L

Flight-controller software that lets a pilot fly a quadcopter with a **RadioMaster T8L** 2.4 GHz ExpressLRS radio. The code reads the radio's 10 channels, applies flight physics and safety rules, and outputs four motor commands 50 times per second.

**Start here:** [How a Drone Flight Controller Works (slides, PDF)](docs/slides/How-a-Drone-Flight-Controller-Works.pdf): an 11-slide overview of the system, the physics and the build.

---

## Contents

1. [The Radio](#the-radio)
2. [System Overview](#system-overview)
3. [Channel Map](#channel-map)
4. [Setting Up the T8L](#setting-up-the-t8l)
5. [Repository Layout](#repository-layout)
6. [Getting Started](#getting-started)
7. [Build Guide](#build-guide)
8. [Bonus Sections](#bonus-sections)
9. [Testing](#testing)
10. [Safety Rules](#safety-rules)

---

## The Radio

The RadioMaster T8L is a compact radio with no screen. It is set up through a web configurator over USB-C, and the same USB-C cable lets it work as a controller for simulators such as VelociDrone.

| Control | Location | Type | Used for |
|---|---|---|---|
| Left stick | Left gimbal | Hall-effect stick, throttle does not spring back | Throttle (↑↓), Yaw (←→) |
| Right stick | Right gimbal | Hall-effect stick, springs to center | Pitch (↑↓), Roll (←→) |
| **SE** | Top of radio | 2-position latching switch | Arm / disarm |
| **S1** | Top of radio | Rotary dial | Camera tilt |
| **SB** | Below left stick | 3-position switch | Flight mode |
| **SC** | Below left stick | 3-position switch | Rate profile (stick sensitivity) |
| **SD** | Right of right stick | Momentary push button | Emergency stop |
| **SA** | Right of right stick | Momentary push button | Wind compensation on/off (Bonus B) |

---

## System Overview

```
 ┌──────────────┐  ExpressLRS ┌──────────────┐  10 ints  ┌──────────────────┐  4 ints  ┌────────┐
 │ RadioMaster  │ ──────────► │ ELRS receiver│ ────────► │ FlightController │ ───────► │ Motors │
 │     T8L      │   2.4 GHz   │  (CRSF/UART) │   (µs)    │   update(frame)  │   (µs)   │ M1–M4  │
 └──────────────┘             └──────────────┘           └──────────────────┘          └────────┘
```

Every 0.02 s (50 Hz):

1. The ELRS receiver delivers a **frame**: a list of 10 integers, each about 988–2012 µs.
2. `FlightController.update(frame)` validates it, reads the switches, converts the sticks to setpoints and mixes them.
3. Four integers between 1000 and 2000 go to the motor speed controllers.

If the radio link drops, the receiver stops sending frames and `update` receives `None`. The controller then enters **failsafe** and lets the drone sink slowly.

---

## Channel Map

All values are **integers in microseconds (µs)**. ExpressLRS sends about **988** at one end of travel, **1500** at center and **2012** at the other end.

The sticks use the **AETR** channel order with **Mode 2** sticks (throttle on the left stick). This matches the VelociDrone controller setup, so the sticks behave the same in the simulator and on the real drone. CH5 is the arm switch, as ExpressLRS recommends.

### Sticks (CH1–CH4)

| Channel | Control | T8L input | ≈ 988 µs | 1500 µs | ≈ 2012 µs |
|---|---|---|---|---|---|
| **CH1** | Roll | Right stick ← → | Full left | Level | Full right |
| **CH2** | Pitch | Right stick ↓ ↑ | Full back | Level | Full forward |
| **CH3** | Throttle | Left stick ↓ ↑ | No power | Half power | Full power |
| **CH4** | Yaw | Left stick ← → | Turn left | No turn | Turn right |

### Switches, dial and buttons (CH5–CH10)

| Channel | ELRS name | T8L control | Function | ≈ 988 µs | 1500 µs | ≈ 2012 µs |
|---|---|---|---|---|---|---|
| **CH5** | AUX1 | **SE** 2-position switch | Arm | Disarmed | n/a | Armed |
| **CH6** | AUX2 | **S1** dial | Camera tilt | −90° (down) | −45° | 0° (horizon) |
| **CH7** | AUX3 | **SB** 3-position switch | Flight mode | Stabilize | Altitude Hold | Position Hold |
| **CH8** | AUX4 | **SC** 3-position switch | Rate profile | Smooth (15°) | Normal (30°) | Sport (45°) |
| **CH9** | AUX5 | **SD** push button | Emergency stop | Released | n/a | Pressed: motors off |
| **CH10** | AUX6 | **SA** push button | Wind compensation | Released | n/a | Press to toggle |

**Arming rules:** the drone arms only when SE is flipped ON while the throttle is low and SD is not pressed. Flipping SE OFF disarms at any time. After an emergency stop, SE must be flipped OFF and ON again to re-arm.

---

## Setting Up the T8L

The T8L has no screen, so its channel map is set in the RadioMaster web configurator.

1. Connect the T8L to a computer with USB-C and open the web configurator (linked from RadioMaster's T8L product page).
2. On the channel map page, assign the controls exactly as in the [Channel Map](#channel-map) above.
3. Set SA and SD to momentary behavior (they must read pressed only while held). Check the **Key Mode** setting for SA and SD.
4. Calibrate the sticks in the configurator.
5. Bind the T8L to the drone's ELRS receiver, then check every channel moves as listed before flying (see [Bonus A](docs/BONUS_A_STABILITY_CALIBRATION.md), Section A.2).

To change the layout instead, edit the `Channel` table in `flight_controller/config.py`; everything else in the code follows it.

---

## Repository Layout

```
drone-flight-controller/
├── README.md                         ← you are here
├── requirements.txt
├── run_simulation.py                 ← bench test with scripted inputs
├── docs/
│   ├── PHYSICS_EQUATION_SHEET.md     ← every equation you need
│   ├── BONUS_A_STABILITY_CALIBRATION.md
│   ├── BONUS_B_WIND_COMPENSATION.md
│   └── slides/
│       └── How-a-Drone-Flight-Controller-Works.pdf   ← overview slides
├── flight_controller/
│   ├── config.py                     ← T8L channel map and constants (ready to use)
│   ├── channels.py                   ← Part 1
│   ├── physics.py                    ← Part 2
│   ├── mixer.py                      ← Part 3
│   ├── controller.py                 ← Part 4
│   ├── hardware.py                   ← Part 5
│   ├── calibration.py                ← Bonus A
│   └── wind.py                       ← Bonus B
└── tests/                            ← automated checks for every part
```

Every function still to be written ends in `raise NotImplementedError`. Replace that line with working code. **Do not change function names, parameters or return types.** The tests and the rest of the program depend on them.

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

Every test fails at the start. Each one passes once the matching function works, so the tests show exactly how far along the build is.

---

## Build Guide

Build the parts in order. Each part builds on the one before it.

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
| `dial_to_camera_tilt_deg` | `dial: float, min_deg: float = -90, max_deg: float = 0` | `float` degrees |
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
| `is_switch_on` | `value_us: int` | `bool` (SE, SA, SD) |
| `switch_position` | `value_us: int` | `int` 0 / 1 / 2 (SB, SC) |
| `is_rising_edge` | `previous_us: int, current_us: int` | `bool` |
| `FlightController.can_arm` | `frame: list[int]` | `bool` |
| `FlightController.process_switches` | `frame: list[int]` | `None` (updates state) |
| `FlightController.compute_setpoints` | `frame: list[int]` | `Setpoints` |
| `FlightController.failsafe_outputs` | none | `list[int]` (4 values) |
| `FlightController.update` | `frame: list[int] \| None` | `list[int]` (4 values) |

### Part 5: Hardware Interface (`hardware.py`)

| Function | Parameters | Returns |
|---|---|---|
| `read_receiver_frame` | none | `list[int]` (10 values), or `None` if the link is lost |
| `write_motor_outputs` | `outputs: list[int]` | `None` |

Part 5 reads the ExpressLRS receiver (CRSF protocol over a serial UART) and drives the motor speed controllers, so it depends on the hardware on the airframe. Finish Parts 1–4 first; they run entirely on a laptop.

---

## Bonus Sections

| Bonus | Topic | Guide | Code |
|---|---|---|---|
| **A** | Stability calibration and stick feel: trims, endpoints, deadband, expo, hover-centered throttle, tilt compensation | [BONUS_A_STABILITY_CALIBRATION.md](docs/BONUS_A_STABILITY_CALIBRATION.md) | `calibration.py` |
| **B** | Wind compensation from a forecast (e.g. *Denver: wind from the north at 4 mph*) | [BONUS_B_WIND_COMPENSATION.md](docs/BONUS_B_WIND_COMPENSATION.md) | `wind.py` |

---

## Testing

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

Expected simulation output once the controller works (input column omitted):

```
step                               M1-M4                    armed  mode
Power on, everything idle          [1000, 1000, 1000, 1000] False  STABILIZE
Flip SE to arm                     [1080, 1080, 1080, 1080] True   STABILIZE
Throttle to 60%                    [1600, 1600, 1600, 1600] True   STABILIZE
Roll right half stick              [1700, 1500, 1500, 1700] True   STABILIZE
Pitch forward half stick           [1500, 1500, 1700, 1700] True   STABILIZE
Yaw right full stick               [1450, 1750, 1450, 1750] True   STABILIZE
SC down: SPORT rates, roll half    [1750, 1450, 1450, 1750] True   STABILIZE
SB middle: ALTITUDE_HOLD           [1600, 1600, 1600, 1600] True   ALTITUDE_HOLD
Signal lost (no frame)             [1378, 1378, 1378, 1378] True   ALTITUDE_HOLD
SD pressed: EMERGENCY STOP         [1000, 1000, 1000, 1000] False  ALTITUDE_HOLD
```

---

## Safety Rules

1. **Propellers OFF** for all bench testing, calibration and code changes.
2. Every test in `tests/` must pass before the drone is powered with propellers on.
3. Before every flight, with propellers off, test the **emergency stop (SD)** and **failsafe** (switch the T8L off and confirm the motors drop to the failsafe value).
4. First flights take place outdoors or in a netted area, with an experienced pilot present.
5. Never arm the drone while holding it or while anyone is within 5 m.
