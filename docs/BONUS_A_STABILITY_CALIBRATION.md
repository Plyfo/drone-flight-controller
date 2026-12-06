# Bonus A: Stability Calibration and Stick Feel

**Goal:** the drone holds still when the sticks are released, and every stick movement feels smooth, proportional and predictable at every throttle setting and lean angle.

**Code:** `flight_controller/calibration.py`
**Tests:** `pytest tests/test_bonus_a_calibration.py`
**Equations:** [Equation Sheet](PHYSICS_EQUATION_SHEET.md), Sections 2, 5 and 6

---

## A.1 Why the Drone Drifts or Feels "Wrong"

| Symptom | Cause | Fix (function) |
|---|---|---|
| Drifts sideways with sticks released | Stick center reads 1504 instead of 1500 | Trim (`measure_center`, `compute_trim`, `apply_trim`) |
| Cannot reach full roll or full throttle | Stick only travels 1020–1980 | Endpoint mapping (`map_endpoints`) |
| Small "kick" when leaving center | Simple deadband jumps from 0 to 21/500 | Rescaled deadband (`rescale_deadband`) |
| Too twitchy near center | Linear response is too sensitive for small corrections | Expo curve (`apply_expo`) |
| Hover point is at an odd stick position | Hover needs 42% throttle, not 50% | Hover-centered throttle (`hover_centered_throttle`) |
| Drone sinks when leaning into a turn | Tilted thrust has less vertical component | Tilt compensation (`tilt_compensated_throttle`) |

---

## A.2 Calibration Procedure

> **Safety:** propellers OFF for every step in this section.

### Step 1: Measure the stick centers

1. Power on the transmitter and receiver. Do not touch the sticks.
2. Record 100 frames (2 seconds at 50 Hz).
3. Call `measure_center()` on the samples of each centered channel.
4. Call `compute_trim()` to get the trim for each channel.

| Channel | Function | Measured center (µs) | Trim (µs) |
|---|---|---|---|
| CH1 | Roll | | |
| CH2 | Pitch | | |
| CH4 | Yaw | | |
| CH5 | Gimbal tilt | | |

CH3 (throttle) has no spring center, so it is not trimmed.

### Step 2: Measure the endpoints

1. Slowly move each stick through its full range, including the corners.
2. Record the smallest and largest value seen on each channel.
3. Pass them to `map_endpoints()` so every channel reaches exactly 1000 and 2000.

| Channel | Raw minimum (µs) | Raw maximum (µs) |
|---|---|---|
| CH1 Roll | | |
| CH2 Pitch | | |
| CH3 Throttle | | |
| CH4 Yaw | | |
| CH5 Gimbal | | |

### Step 3: Verify the buttons

Press and release each button and confirm the values:

| Channel | Released | Pressed |
|---|---|---|
| CH6 Arm | 1000 | 2000 |
| CH7 Mode | 1000 | 2000 |
| CH8 Wind compensation | 1000 | 2000 |
| CH9 Emergency stop | 1000 | 2000 |
| CH10 Link status | 1000 (link OK) | 2000 (signal lost) |

---

## A.3 Target Channel Values

After calibration, these are the values the controller should see:

| Channel | At rest, disarmed | Steady hover | Full deflection |
|---|---|---|---|
| CH1 Roll | 1500 | 1500 | 1000 / 2000 → ±30° |
| CH2 Pitch | 1500 | 1500 | 1000 / 2000 → ±30° |
| CH3 Throttle (linear, core project) | 1000 | ≈ 1420 | 2000 → 100% |
| CH3 Throttle (hover-centered, Bonus A) | 1000 | **1500** | 2000 → 100% |
| CH4 Yaw | 1500 | 1500 | 1000 / 2000 → ±180°/s |
| CH5 Gimbal | any | any | 1000 → −90°, 2000 → 0° |
| CH6–CH9 Buttons | 1000 | 1000 | 2000 when pressed |
| CH10 Link status | 1000 | 1000 | 2000 = failsafe |

**Where does 1420 come from?** Hover throttle = $\dfrac{m g}{T_{max}} = \dfrac{1.2 \times 9.81}{28.0} = 0.420$, and $1000 + 0.420 \times 1000 = 1420$ µs.

---

## A.4 Recommended Starting Settings

| Setting | Roll / Pitch | Yaw | Throttle |
|---|---|---|---|
| Deadband | 20 µs | 20 µs | none |
| Expo | 0.30 | 0.20 | none |
| Max rate / angle | 30° | 180°/s | n/a |
| Hover-centered | n/a | n/a | yes |
| Tilt compensation | n/a | n/a | yes |

Start with these values, then adjust in small steps (0.05 for expo, 5 µs for deadband). Change one setting at a time.

---

## A.5 Putting It Together

Replace the simple stick processing in `FlightController.compute_setpoints` with this pipeline:

```
Roll / Pitch / Yaw / Gimbal:
  raw µs → map_endpoints → apply_trim → rescale_deadband → apply_expo → physics (degrees)

Throttle:
  raw µs → map_endpoints → normalize_throttle → hover_centered_throttle
         → (after roll/pitch are known) tilt_compensated_throttle
```

The order matters. Trim must come before the deadband, otherwise an off-center stick sits partly outside the dead zone and the drone drifts.

---

## A.6 Analysis Questions

Answer these in `SUBMISSION.md`:

1. With expo = 0.3, what lean angle does half stick produce? Compare it to expo = 0.
2. At a 30° lean, by what percentage must throttle increase to hold altitude? Show the equation.
3. In Denver the air is about 17% thinner, so each motor produces about 17% less thrust. Recalculate the hover throttle. Where does the throttle stick sit at hover with and without hover-centering?
4. Why is the rescaled deadband better than the simple one? Sketch both curves for inputs 1450–1600.
5. What would happen if the drone was trimmed while sitting on a sloped surface?
