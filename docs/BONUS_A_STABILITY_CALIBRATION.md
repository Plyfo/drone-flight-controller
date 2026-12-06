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

1. Power on the T8L and the drone's ELRS receiver. Do not touch the sticks.
2. Record 100 frames (2 seconds at 50 Hz).
3. Call `measure_center()` on the samples of each centered channel.
4. Call `compute_trim()` to get the trim for each channel.

| Channel | Function | Measured center (µs) | Trim (µs) |
|---|---|---|---|
| CH1 | Roll | | |
| CH2 | Pitch | | |
| CH4 | Yaw | | |

CH3 (throttle) and CH6 (S1 dial) have no spring center, so they are not trimmed.

> The T8L web configurator also has its own stick calibration. Run that first; the steps here correct anything left over.

### Step 2: Measure the endpoints

1. Slowly move each stick through its full range, including the corners, and turn S1 fully both ways.
2. Record the smallest and largest value seen on each channel. With ExpressLRS these are usually close to 988 and 2012.
3. Pass them to `map_endpoints()` so every channel reaches exactly 1000 and 2000.

| Channel | Raw minimum (µs) | Raw maximum (µs) |
|---|---|---|
| CH1 Roll | | |
| CH2 Pitch | | |
| CH3 Throttle | | |
| CH4 Yaw | | |
| CH6 S1 dial | | |

### Step 3: Verify the switches and buttons

Move each switch, press each button, and confirm the values (± a few µs):

| Channel | T8L control | Position / state | Expected (µs) |
|---|---|---|---|
| CH5 | SE switch | OFF / ON | ≈ 988 / ≈ 2012 |
| CH7 | SB switch | up / middle / down | ≈ 988 / 1500 / ≈ 2012 |
| CH8 | SC switch | up / middle / down | ≈ 988 / 1500 / ≈ 2012 |
| CH9 | SD button | released / held | ≈ 988 / ≈ 2012 |
| CH10 | SA button | released / held | ≈ 988 / ≈ 2012 |

If SA or SD stays at 2012 after being released, change its **Key Mode** in the T8L web configurator so it is momentary.

### Step 4: Verify failsafe

With propellers off, arm the drone, then switch the T8L off. Within `FAILSAFE_TIMEOUT_S` (0.25 s) `read_receiver_frame()` must return `None` and the motors must drop to the failsafe value.

---

## A.3 Target Channel Values

After calibration, these are the values the controller should see:

| Channel | At rest, disarmed | Steady hover | Full deflection |
|---|---|---|---|
| CH1 Roll | 1500 | 1500 | 1000 / 2000 → ±30° (Normal rates) |
| CH2 Pitch | 1500 | 1500 | 1000 / 2000 → ±30° (Normal rates) |
| CH3 Throttle (linear, core project) | 1000 | ≈ 1420 | 2000 → 100% |
| CH3 Throttle (hover-centered, Bonus A) | 1000 | **1500** | 2000 → 100% |
| CH4 Yaw | 1500 | 1500 | 1000 / 2000 → ±180°/s (Normal rates) |
| CH5 SE arm | 1000 (OFF) | 2000 (ON) | n/a |
| CH6 S1 camera tilt | any | any | 1000 → −90°, 2000 → 0° |
| CH7 SB flight mode | any | any | 1000 / 1500 / 2000 → Stabilize / Alt Hold / Pos Hold |
| CH8 SC rate profile | any | any | 1000 / 1500 / 2000 → Smooth / Normal / Sport |
| CH9 SD, CH10 SA buttons | 1000 | 1000 | 2000 while held |

Values in this table are after `map_endpoints()`, so ExpressLRS's 988 and 2012 appear as 1000 and 2000.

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

The SC switch (CH8) picks the rate profile in flight. **Smooth** (15°, 90°/s) is the best place to start, then move to **Normal** and **Sport** as the pilot gets comfortable. The limits live in `RATE_PROFILE_LIMITS` in `config.py`.

---

## A.5 Putting It Together

Replace the simple stick processing in `FlightController.compute_setpoints` with this pipeline:

```
Roll / Pitch / Yaw / S1 dial:
  raw µs → map_endpoints → apply_trim → rescale_deadband → apply_expo → physics (degrees)

Throttle:
  raw µs → map_endpoints → normalize_throttle → hover_centered_throttle
         → (after roll/pitch are known) tilt_compensated_throttle
```

The order matters. Trim must come before the deadband, otherwise an off-center stick sits partly outside the dead zone and the drone drifts.
