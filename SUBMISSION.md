# Project Submission

**Name:**
**Date:**
**Parts completed:** ☐ 1  ☐ 2  ☐ 3  ☐ 4  ☐ 5  ☐ Bonus A  ☐ Bonus B

---

## Test Results

Paste the last lines of `python -m pytest` here:

```
```

---

## Core Questions

1. **Linear mapping.** Write the equation that converts a stick value in µs to the range −1 … +1. Show that 1750 µs gives 0.5.

2. **Hover.** Using the drone's mass and maximum thrust, calculate the hover throttle as a fraction and as a CH3 value in µs. Show your work.

3. **Leaning.** At a 30° lean, what horizontal acceleration does the drone have if it holds altitude? How much extra thrust does it need compared to hovering level?

4. **Yaw.** Explain, using Newton's 3rd law, why speeding up motors M2 and M4 makes the drone turn clockwise.

5. **Rising edge.** Why must the ARM button use a rising edge instead of simply checking whether the button is pressed? What would happen at 50 Hz otherwise?

6. **Failsafe.** Why does the failsafe set the motors to 90% of hover throttle instead of turning them off?

---

## Bonus A: Calibration

Recorded calibration values:

| Channel | Center (µs) | Trim (µs) | Raw min (µs) | Raw max (µs) |
|---|---|---|---|---|
| CH1 Roll | | | | |
| CH2 Pitch | | | | |
| CH3 Throttle | n/a | n/a | | |
| CH4 Yaw | | | | |
| CH5 Gimbal | | | | |

Answers to the analysis questions in `docs/BONUS_A_STABILITY_CALIBRATION.md`, Section A.6:

1.
2.
3.
4.
5.

---

## Bonus B: Wind Compensation

Completed worked-example table (Denver, facing north):

| Quantity | Value |
|---|---|
| Wind speed (m/s) | |
| Air density (kg/m³) | |
| Drag force (N) | |
| Lean angle (°) | |
| Roll offset (µs) | |
| Pitch offset (µs) | |

Did you add the wind offset before or after the deadband? Why?

Answers to the analysis questions in `docs/BONUS_B_WIND_COMPENSATION.md`, Section B.7:

1.
2.
3.
4.
5.

---

## Reflection

What was the hardest part of this project, and how did you solve it?
