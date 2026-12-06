# Bonus B: Wind Compensation from a Forecast

**Goal:** given a wind forecast, calculate how far the drone must lean into the wind to hold its position, and apply that lean automatically when the pilot presses the WIND COMP button (CH8).

**Code:** `flight_controller/wind.py`
**Tests:** `pytest tests/test_bonus_b_wind.py`
**Equations:** [Equation Sheet](PHYSICS_EQUATION_SHEET.md), Sections 1, 4, 6 and 8

---

## B.1 The Scenario

> **Forecast:** Denver, CO: wind from the **north** at **4 mph**.

The wind pushes the drone toward the south. If the pilot does nothing, the drone drifts. An experienced pilot holds a little forward stick toward the wind. Your code will calculate exactly how much.

---

## B.2 The Physics

When the drone hovers in a steady wind, three forces act on it:

```
            NORTH (wind comes from here)
                 ^
                 |
       T (thrust, tilted into the wind)
                \
                 \ θ
                  \
     F_drag <----- [drone] 
     (wind pushes   |
      it south)     | mg
                    v
```

For the drone to stay still, the forces must balance (Newton's 1st law):

| Direction | Balance |
|---|---|
| Vertical | $T\cos\theta = m\,g$ |
| Horizontal | $T\sin\theta = F_D$ |

Divide the two equations to remove $T$:

```math
\tan\theta = \frac{F_D}{m\,g} \qquad\text{where}\qquad F_D = \tfrac{1}{2}\,\rho\,C_dA\,v^2
```

---

## B.3 Step-by-Step Method

| Step | What to calculate | Function | Equation sheet |
|---|---|---|---|
| 1 | Convert wind speed to m/s | `physics.mph_to_mps` | Section 1 |
| 2 | Convert "N" to degrees | `compass_to_degrees` | Section 4 |
| 3 | Air density at the location's altitude | `air_density` | Section 8 |
| 4 | Drag force on the drone | `drag_force` | Section 8 |
| 5 | Compensation force: points TOWARD where the wind comes from | (inside `wind_trim_offsets`) | Section 4 |
| 6 | Rotate the compensation into the drone's forward / right frame | `world_to_body` | Section 4 |
| 7 | Lean angle for each axis | `compensation_tilt_deg` | Section 6 |
| 8 | Convert each lean angle to a channel offset in µs | `tilt_to_channel_offset` | Section 2 |

---

## B.4 Worked Example: Denver, Facing North

Fill in each blank, then check your work with the tests.

| Quantity | Your calculation | Check value |
|---|---|---|
| Wind speed $v$ | 4 mph × 0.44704 = ______ m/s | ≈ 1.79 m/s |
| Direction (from) | "N" = ______ ° | 0° |
| Air density $\rho$ | $1.225\,e^{-1609/8500}$ = ______ kg/m³ | ≈ 1.014 kg/m³ |
| Drag $F_D$ | ½ × ρ × 0.04 × v² = ______ N | ≈ 0.065 N |
| Weight $m g$ | 1.2 × 9.81 = ______ N | 11.77 N |
| Lean angle $\theta$ | atan(F_D / mg) = ______ ° | ≈ 0.32° |
| Pitch offset | θ / 30° × 500 = ______ µs | ≈ +5 µs |
| Roll offset | ______ µs | 0 µs |

**Result:** add **+5 µs** to CH2 (pitch forward, into the wind) and **0 µs** to CH1.

A 4 mph breeze needs only a tiny correction. Try 20 mph from the north: the drag force is 25 times larger, and the pitch offset grows to about **+131 µs** (≈ 7.8° of lean).

---

## B.5 Heading Matters

The correction is fixed relative to the **ground** (always lean north), but the sticks move relative to the **drone**. When the drone turns, the same correction moves to a different stick:

| Drone faces | Roll offset (CH1) | Pitch offset (CH2) | Pilot sees |
|---|---|---|---|
| North (0°) | 0 | +5 | Leans forward |
| East (90°) | −5 | 0 | Leans left |
| South (180°) | 0 | −5 | Leans back |
| West (270°) | +5 | 0 | Leans right |

This is why `wind_trim_offsets` needs the current `heading_deg` from the compass.

---

## B.6 Connecting It to the Controller

1. Set the forecast: `fc.wind_report = DENVER_EXAMPLE`
2. Update `fc.heading_deg` from the compass every loop.
3. In `compute_setpoints`, when `self.wind_compensation` is `True`:
   - call `wind_trim_offsets(self.wind_report, self.heading_deg)`,
   - add the roll offset to the CH1 value and the pitch offset to the CH2 value,
   - clamp both to 1000–2000,
   - then continue with the normal stick processing.
4. The pilot toggles the feature on and off with CH8.

> **Watch out:** with the offsets added before the deadband, a 5 µs correction falls inside the 20 µs dead zone and disappears. Decide whether to add the offset before or after the deadband, and explain your choice in `SUBMISSION.md`.

---

## B.7 Analysis Questions

1. Show that doubling the wind speed makes the required lean about four times larger (for small angles). Which equation causes this?
2. Calculate the pitch offset for the same 4 mph wind at sea level. Why is it larger than in Denver?
3. A forecast says "wind from the SW at 12 mph" and the drone faces north. Predict the signs of the roll and pitch offsets before running the code.
4. Real wind gusts. Why can a forecast only give a *starting* correction? What sensor would you need to correct for gusts?
5. The method calculates roll and pitch separately with `atan`. When is this approximation accurate, and when does it break down?
