# Controller Tuning

This note documents how the controllers were tuned and records the gains
deployed in the firmware. The primary balancing loop (DC motors, Build 2) was
tuned with the **Ziegler–Nichols closed-loop (ultimate-gain) method** and then
refined empirically.

---

## 1. Controller form

The Arduino PID builds use the Arduino `PID_v1` library, which implements the
**parallel form** with direct gains:

$$u(t) = K_p\,e(t) + K_i\!\int e(t)\,dt + K_d\,\frac{de(t)}{dt}$$

The error is `e = setpoint − pitch`, where `pitch` is the MPU6050 DMP angle
(degrees). The loop runs at a fixed **10 ms** sample time (`SetSampleTime(10)`)
with the output clamped to ±255 PWM.

The classical gains relate to the integral/derivative times by:

$$T_i = \frac{K_p}{K_i}, \qquad T_d = \frac{K_d}{K_p}$$

---

## 2. Ziegler–Nichols procedure (Build 2 — DC motors)

1. Set $K_i = 0$ and $K_d = 0$ (proportional only).
2. Increase $K_p$ until the robot exhibits **sustained, constant-amplitude
   oscillation** about the upright position. That value is the **ultimate gain
   $K_u$**.
3. Measure the **oscillation period $T_u$** (seconds).
4. Apply the classic Z–N PID rule:

   | Gain | Z–N rule | In library terms |
   |------|----------|------------------|
   | $K_p$ | $0.6\,K_u$ | — |
   | $T_i$ | $0.5\,T_u$ | $K_i = K_p/T_i$ |
   | $T_d$ | $0.125\,T_u$ | $K_d = K_p\,T_d$ |

5. Fine-tune from that starting point on the real robot (reduce $K_d$ to limit
   derivative noise amplification, trim $K_i$ to remove steady-state lean).

> **Measured values (fill in from your run):**
> $K_u \approx$ `____`, $T_u \approx$ `____` s.
> The deployed Build 2 gains ($K_p=60$, $K_i=270$, $K_d=2.2$) correspond to
> $T_i = 0.22$ s and $T_d = 0.037$ s — i.e. $K_u \approx 100$ and
> $T_u \approx 0.44$ s under the rule above, with $K_d$ lowered from the
> Z–N estimate (~3.3) after on-robot refinement.

---

## 3. Deployed gains

| Build | File | Controller | $K_p$ | $K_i$ | $K_d$ | Setpoint | Loop |
|-------|------|-----------|-------|-------|-------|----------|------|
| 1. Stepper | `src/Selfbalancing.cpp` | PD (complementary filter) | 15 | 0 | 0.5 | 0° | ~loop-rate |
| 2. DC | `src/selfbalancing_dc.cpp` | PID (Z–N) | 60 | 270 | 2.2 | 0.6° | 10 ms |
| 3. DC + commands | `src/pid_control_commands.cpp` | PD-dominant | 200 | 0.05 | 170 | teleop | 10 ms |

Notes:
- **Build 1 (stepper)** uses a hand-tuned **PD** law ($K_i=0$) on a
  complementary-filtered angle (0.98 gyro / 0.02 accelerometer), with motor
  speed clamped to ±300 steps/s.
- **Build 3** runs a near-zero integral ($T_i \approx 4000$ s), i.e. an
  effectively **PD** controller, chosen so the teleoperation offsets (`w/a/s/d`)
  do not wind up the integrator. The right motor is scaled to 0.35 to correct a
  drivetrain imbalance.
- **Build 2** motor speed factors are symmetric (0.7 / 0.7).

---

## 4. LQR (Build 4 — ESP32) — for reference

The ESP32 build is **not** a PID; it uses **state feedback** on the state
$x = [\theta,\ \dot\theta,\ \dot{x}_\text{wheel}]^\top$:

$$u = -K x = -(K_\theta\,\theta + K_{\dot\theta}\,\dot\theta + K_{\dot x}\,\dot x_\text{wheel})$$

| Gain | Value | Role |
|------|-------|------|
| $K_\theta$ | 200 | tilt angle |
| $K_{\dot\theta}$ | 0.4 | angular-rate damping |
| $K_{\dot x}$ | 2.2 | wheel-speed damping |

The angle and rate come from the DMP; wheel velocity is estimated from the
quadrature encoders (1320 ticks/rev) and low-pass filtered (0.7/0.3). A ±35°
tilt cutoff stops the motors as a safety limit.

---

## 5. Observations

- The DMP-filtered angle was markedly more stable than a raw complementary
  filter, which made the PID gains easier to find.
- Derivative gain is the most noise-sensitive term; it was kept as low as the
  damping requirement allowed.
- Stability was ultimately limited by the hardware (actuator delay, torque,
  centre-of-mass height) more than by the control law.

> _Add your own plots/measurements here (e.g. step response, oscillation
> traces) to complete the experimental record._
