# Bonus B: Wind Compensation from a Forecast

**Goal:** given a wind forecast, calculate how far the drone must lean into the wind to hold its position, and apply that lean automatically when the pilot presses the **SA** button on the T8L (CH10).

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

| Quantity | Calculation | Result |
|---|---|---|
| Wind speed $v$ | 4 mph × 0.44704 | 1.79 m/s |
| Direction (from) | "N" | 0° |
| Air density $\rho$ | $1.225\,e^{-1609/8500}$ | 1.014 kg/m³ |
| Drag $F_D$ | ½ × ρ × 0.04 × v² | 0.065 N |
| Weight $m g$ | 1.2 × 9.81 | 11.77 N |
| Lean angle $\theta$ | atan(F_D / mg) | 0.32° |
| Pitch offset | θ / 30° × 500 | +5 µs |
| Roll offset | facing north, no sideways component | 0 µs |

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
   - apply the deadband to CH1 and CH2 first,
   - then add the roll offset to CH1 and the pitch offset to CH2,
   - clamp both to 1000–2000,
   - then continue with the normal stick processing.
4. The pilot toggles the feature on and off by pressing SA (CH10).

> **Why after the deadband?** If the offset is added first, a 5 µs correction falls inside the 20 µs dead zone and is erased. Adding it afterwards keeps even small corrections.
