# Physics Equation Sheet: Quadcopter Flight Controller

This sheet has every equation you need for the core project and both bonus sections. Section numbers match the references in the code docstrings.

---

## Constants and Symbols

| Symbol | Meaning | Value used in this project | Units |
|---|---|---|---|
| $g$ | Gravitational acceleration | 9.81 | m/s² |
| $m$ | Mass of the drone | 1.2 | kg |
| $T_{max}$ | Total thrust, all 4 motors at full power | 28.0 | N |
| $L$ | Arm length (center to motor) | 0.125 | m |
| $C_dA$ | Drag coefficient × frontal area | 0.04 | m² |
| $\rho_0$ | Air density at sea level | 1.225 | kg/m³ |
| $H$ | Atmospheric scale height | 8500 | m |
| $\theta$ | Tilt (lean) angle: roll or pitch | (varies) | degrees / radians |
| $\psi$ | Heading (yaw), clockwise from north | (varies) | degrees / radians |
| $\Delta t$ | Time between control loops | 0.02 | s |

---

## 1. Units and Conversions

| Convert | Equation |
|---|---|
| mph → m/s | $v_{m/s} = v_{mph} \times 0.44704$ |
| m/s → mph | $v_{mph} = v_{m/s} \div 0.44704$ |
| degrees → radians | $\theta_{rad} = \theta_{deg} \times \dfrac{\pi}{180}$ |
| radians → degrees | $\theta_{deg} = \theta_{rad} \times \dfrac{180}{\pi}$ |
| frequency → period | $\Delta t = \dfrac{1}{f}$  (50 Hz → 0.02 s) |
| feet → meters | $1\ \text{ft} = 0.3048\ \text{m}$ |

> **Python note:** `math.sin`, `math.cos` and `math.tan` use **radians**. Always convert first with `math.radians(angle_deg)`.

---

## 2. Linear Mapping (Two-Point Form)

Every conversion between a channel value and a physical quantity is a straight line through two known points $(x_1, y_1)$ and $(x_2, y_2)$:

```math
y = y_1 + (x - x_1)\,\frac{y_2 - y_1}{x_2 - x_1}
```

The slope $\dfrac{y_2 - y_1}{x_2 - x_1}$ is the "rate of change," just like $\dfrac{\Delta x}{\Delta t}$ is velocity.

| Use | Point 1 | Point 2 | Simplified result |
|---|---|---|---|
| Stick → normalized | (1000, −1) | (2000, +1) | $s = \dfrac{x - 1500}{500}$ |
| Throttle → normalized | (1000, 0) | (2000, 1) | $t = \dfrac{x - 1000}{1000}$ |
| Normalized → tilt | (−1, −30°) | (+1, +30°) | $\theta = 30° \cdot s$ |
| Normalized S1 dial → camera tilt | (−1, −90°) | (+1, 0°) | $\phi = -45° + 45° \cdot s$ |
| Motor command → PWM | (0, 1000) | (1, 2000) | $PWM = 1000 + 1000\,c$ |

**Clamping:** after mapping, limit the result to its allowed range:

```math
\text{clamp}(x, a, b) = \min\big(\max(x, a),\ b\big)
```

---

## 3. Kinematics (Constant Acceleration)

| Equation | Use it to find |
|---|---|
| $v = v_0 + a\,t$ | velocity after time $t$ |
| $x = x_0 + v_0\,t + \tfrac{1}{2}a\,t^2$ | position after time $t$ |
| $v^2 = v_0^2 + 2a\,\Delta x$ | velocity without knowing time |
| $\bar{v} = \dfrac{\Delta x}{\Delta t}$ | average velocity |
| $a = \dfrac{\Delta v}{\Delta t}$ | average acceleration |

**In a control loop** the time step is small, so acceleration is treated as constant during each step:

```math
v_{new} = v + a\,\Delta t \qquad\qquad y_{new} = y + v\,\Delta t + \tfrac{1}{2}a\,(\Delta t)^2
```

---

## 4. Vectors and Relative Velocity

**Components** of a vector with magnitude $A$ at angle $\phi$:

| Angle measured from... | x-component | y-component |
|---|---|---|
| +x axis, counter-clockwise (math class) | $A\cos\phi$ | $A\sin\phi$ |
| **North, clockwise (compass, used in this project)** | **East:** $A\sin\phi$ | **North:** $A\cos\phi$ |

**Magnitude and direction** from components:

```math
|A| = \sqrt{A_x^2 + A_y^2} \qquad\qquad \phi = \operatorname{atan2}(A_{east},\ A_{north})
```

**Relative velocity:** the drone's velocity over the ground is its velocity through the air plus the wind:

```math
\vec{v}_{ground} = \vec{v}_{air} + \vec{v}_{wind}
```

**Meteorological wind direction:** forecasts give the direction the wind comes **from**. The air moves toward $\phi_{from} + 180°$.

> "Wind from the north at 4 mph" means the air moves **toward the south** at 4 mph.

**Rotating a vector into the drone's frame** (heading $\psi$, clockwise from north):

```math
\text{forward} = N\cos\psi + E\sin\psi \qquad\qquad \text{right} = E\cos\psi - N\sin\psi
```

---

## 5. Newton's Laws and Hovering

| Law | Equation | Drone meaning |
|---|---|---|
| 1st | $\sum \vec{F} = 0 \Rightarrow \vec{a} = 0$ | Hovering still = forces balanced |
| 2nd | $\sum \vec{F} = m\vec{a}$ | Extra thrust → upward acceleration |
| 3rd | $\vec{F}_{AB} = -\vec{F}_{BA}$ | Propeller pushes air down → air pushes drone up |

**Weight:**

```math
W = m\,g
```

**Hover condition** (thrust balances weight):

```math
T_{hover} = m\,g \qquad\qquad \text{hover throttle} = \frac{m\,g}{T_{max}}
```

**Thrust-to-weight ratio** (must be > 1 to take off; 2 or more is good for control):

```math
TWR = \frac{T_{max}}{m\,g}
```

**Vertical acceleration** (level drone):

```math
a_y = \frac{T - m\,g}{m}
```

---

## 6. Forces on a Tilted Drone

When the drone leans by angle $\theta$, its thrust $T$ tilts with it and splits into two components (free-body diagram):

```
              T
             /
            /  θ
           /____  ← drone tilted by θ
          |
          | mg
          v
```

```math
T_{vertical} = T\cos\theta \qquad\qquad T_{horizontal} = T\sin\theta
```

**Holding altitude while leaning** ($a_y = 0$):

```math
T\cos\theta = m\,g \quad\Longrightarrow\quad T = \frac{m\,g}{\cos\theta}
```

**Horizontal acceleration** at constant altitude: divide the two equations:

```math
\frac{T\sin\theta}{T\cos\theta} = \frac{m\,a_x}{m\,g} \quad\Longrightarrow\quad a_x = g\tan\theta
```

**General vertical acceleration** with tilt:

```math
a_y = \frac{T\cos\theta - m\,g}{m}
```

**Tilt in two directions** (roll $\phi$ and pitch $\theta$ at once):

```math
T_{vertical} = T\cos\phi\cos\theta
```

**Banked turn** (same physics as a car on a banked curve):

```math
\tan\theta = \frac{v^2}{r\,g}
```

---

## 7. Torque and Rotation

**Torque:**

```math
\tau = r\,F\sin\phi
```

For a motor on an arm, the thrust is perpendicular to the arm ($\phi = 90°$), so $\tau = L\,F$.

**Rotational Newton's 2nd law:**

```math
\sum \tau = I\,\alpha
```

**Angular kinematics** (same form as linear kinematics):

| Linear | Angular |
|---|---|
| $v = \dfrac{\Delta x}{\Delta t}$ | $\omega = \dfrac{\Delta \psi}{\Delta t}$ |
| $v = v_0 + a\,t$ | $\omega = \omega_0 + \alpha\,t$ |
| $x = x_0 + v\,\Delta t$ | $\psi = \psi_0 + \omega\,\Delta t$ |

**How a quadcopter turns:**

| Motion | How it is produced |
|---|---|
| Roll right | Left motors push harder than right motors → net torque about the front-back axis |
| Pitch forward | Rear motors push harder than front motors → nose tips down |
| Yaw clockwise | Each spinning propeller pushes the body the **opposite** way (Newton's 3rd law). Speeding up the counter-clockwise props twists the body **clockwise**. |

---

## 8. Air and Drag (Extension)

**Drag force** of air moving at speed $v$ past an object:

```math
F_D = \tfrac{1}{2}\,\rho\,C_dA\,v^2
```

Doubling the wind speed makes the drag force **four times** larger.

**Air density at altitude** $h$ (meters above sea level):

```math
\rho = \rho_0\,e^{-h/H}
```

| Location | Altitude | Air density $\rho$ |
|---|---|---|
| Sea level | 0 m | 1.225 kg/m³ |
| Denver, CO | 1609 m | ≈ 1.014 kg/m³ |

Thinner air means less drag **and** less propeller thrust. A drone in Denver produces roughly 17% less thrust than at sea level with the same motor speed.

**Leaning into a steady wind** to hold position (forces balanced):

```math
T\sin\theta = F_D, \qquad T\cos\theta = m\,g \quad\Longrightarrow\quad \tan\theta = \frac{F_D}{m\,g}
```

---

## 9. Work, Energy and Power (Reference)

| Quantity | Equation |
|---|---|
| Work | $W = F\,d\cos\phi$ |
| Kinetic energy | $KE = \tfrac{1}{2}m v^2$ |
| Gravitational potential energy | $PE = m\,g\,h$ |
| Power | $P = \dfrac{W}{t} = F\,v$ |
| Electrical power | $P = V\,I$ |

**Example:** climbing at 3 m/s needs at least $P = m\,g\,v = 1.2 \times 9.81 \times 3 \approx 35\ \text{W}$ of useful power, plus what the motors and propellers lose as heat.

---

## 10. Channel Value Quick Reference

RadioMaster T8L over ExpressLRS. ExpressLRS sends about 988–2012 µs; values past 1000 or 2000 are clamped.

| Value (µs) | Stick meaning | Throttle meaning | SE switch, SA/SD buttons | SB/SC 3-position switches |
|---|---|---|---|---|
| ≈ 988 | Full left / full down (−1.0) | Off (0.0) | OFF / released | Position 0 (up) |
| 1500 | Centered (0.0) | Half (0.5) | Threshold | Position 1 (middle) |
| ≈ 2012 | Full right / full up (+1.0) | Full (1.0) | ON / pressed | Position 2 (down) |

3-position switch thresholds: below 1300 → position 0, above 1700 → position 2, otherwise position 1.

All channel values are **integers**. Convert to `float` only for physics math, and convert back to `int` (with `round()`) before sending anything to the motors.
