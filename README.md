# Design and Comparative Control of a Two-Wheeled Self-Balancing Robot

**Author:** Mohammed Abdelsabour

A study of real-time stabilization of a two-wheeled inverted-pendulum robot,
comparing **stepper vs DC** actuation, **PID vs LQR** control, and **on-board
(Arduino) vs host-side (LabVIEW)** architectures on a common mechanical platform.

<p align="center">
  <img src="https://github.com/user-attachments/assets/0f9456c4-af40-45c2-a49a-6bac624c76b0" width="45%" />
  <img src="https://github.com/user-attachments/assets/b35528be-25dc-4952-9109-12a4ea6aa7e9" width="45%" />
</p>
<p align="center">
  <b>Left:</b> Arduino + Stepper Motors &nbsp;&nbsp;|&nbsp;&nbsp;
  <b>Right:</b> LabVIEW + DC Motors
</p>

---

## Abstract

This project addresses the real-time stabilization of a two-wheeled
self-balancing robot, a classic example of an underactuated, inherently
unstable, nonlinear system modelled as an inverted pendulum on a mobile base.
Orientation is estimated from an **MPU6050** inertial measurement unit whose
on-board **Digital Motion Processor (DMP)** performs sensor fusion, yielding a
low-noise, drift-reduced pitch angle. Four firmware variants are developed to
isolate the effect of design choices on closed-loop performance: (i) an Arduino
proportional–derivative (PD) controller driving stepper motors, (ii) an Arduino
proportional–integral–derivative (PID) controller driving DC motors and tuned by
the Ziegler–Nichols method, (iii) a teleoperable PD-dominant DC variant, and
(iv) an ESP32 **linear–quadratic regulator (LQR)** using full state feedback
with wheel-encoder velocity estimation. A host-side LabVIEW implementation
communicating over VISA serial is also provided for rapid controller
prototyping. The study shows that the DMP markedly improves angle stability,
that stepper actuation simplifies tuning while DC actuation exposes practical
nonlinearities, and that overall performance is bounded by mechanical design
(centre-of-mass height, actuator torque and delay) as much as by the control
law.

**Keywords:** inverted pendulum, self-balancing robot, PID control, LQR,
state feedback, sensor fusion, MPU6050 DMP, Ziegler–Nichols, embedded control.

---

## Nomenclature

| Symbol | Description | Unit |
|--------|-------------|------|
| $\theta$ | Body tilt angle from vertical | rad (deg in firmware) |
| $\dot\theta$ | Tilt angular velocity | rad/s |
| $x,\ \dot{x}$ | Wheel position, velocity | m, m/s |
| $M$ | Mass of wheel/base assembly | kg |
| $m$ | Mass of pendulum body | kg |
| $l$ | Distance from wheel axis to body centre of mass | m |
| $I$ | Body moment of inertia about the wheel axis | kg·m² |
| $g$ | Gravitational acceleration | m/s² |
| $u,\ F$ | Control input (motor force/torque, applied as PWM) | N, N·m |
| $K_p,K_i,K_d$ | Proportional, integral, derivative gains | — |
| $\mathbf{K}$ | LQR state-feedback gain vector | — |
| $\mathbf{Q},\mathbf{R}$ | LQR state/input weighting matrices | — |
| $\alpha$ | Complementary-filter coefficient | — |

---

## 1. Introduction

A two-wheeled self-balancing robot is an underactuated mechatronic system: it
has more degrees of freedom (tilt and translation) than independent control
inputs (wheel torque). Left uncontrolled it is unstable — any deviation from the
upright equilibrium grows — so continuous feedback is required to hold balance.
The problem is a standard benchmark in control education because it couples
nonlinear dynamics, state estimation from noisy sensors, actuator limitations
and real-time implementation.

This repository documents the complete design: the dynamic model (§2), the
control laws (§3), the hardware realization (§4), the software architecture (§5),
the experimental tuning methodology (§6), and the observed behaviour (§7). Four
firmware variants and one LabVIEW variant allow direct comparison of actuation
and control strategies on the same chassis.

---

## 2. Dynamic Model

### 2.1 Equations of motion

Treating the chassis as an inverted pendulum of mass $m$ with centre of mass at
distance $l$ above the wheel axis, and the wheel/base assembly as a cart of mass
$M$ driven by a horizontal force $F$, the nonlinear equations of motion are

$$(M+m)\,\ddot{x} + m l\,\ddot\theta\cos\theta - m l\,\dot\theta^{2}\sin\theta = F$$

$$(I + m l^{2})\,\ddot\theta + m l\,\ddot{x}\cos\theta - m g l\,\sin\theta = 0$$

### 2.2 Linearization

For balancing, the robot operates near the upright equilibrium
$\theta \approx 0$. Applying the small-angle approximations
$\sin\theta \approx \theta$, $\cos\theta \approx 1$ and neglecting the
second-order term $\dot\theta^{2}\theta$ gives the linear model

$$(M+m)\,\ddot{x} + m l\,\ddot\theta = F$$

$$(I + m l^{2})\,\ddot\theta + m l\,\ddot{x} - m g l\,\theta = 0$$

### 2.3 State-space representation

Choosing the state $\mathbf{x} = \begin{bmatrix} x & \dot{x} & \theta & \dot\theta \end{bmatrix}^{\top}$
and input $u = F$, the linearized dynamics take the standard form

$$\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}u, \qquad y = \mathbf{C}\mathbf{x}$$

The pair $(\mathbf{A},\mathbf{B})$ is controllable, which guarantees that a
state-feedback law can place the closed-loop poles in the left half-plane and
stabilize the upright equilibrium. The numerical entries of $\mathbf{A}$ and
$\mathbf{B}$ follow from the measured physical parameters $(M, m, l, I)$; the
ESP32 build (§3.3) uses the reduced state
$\begin{bmatrix}\theta & \dot\theta & \dot{x}_\text{wheel}\end{bmatrix}^{\top}$,
since wheel position is not regulated.

---

## 3. Control Design

### 3.1 Orientation estimation

The controllers act on the pitch angle $\theta$. Two estimators are used:

- **MPU6050 DMP** (Builds 2–4): the IMU's Digital Motion Processor fuses the
  accelerometer and gyroscope internally and outputs a quaternion, from which
  pitch is extracted. This provides a filtered, drift-reduced angle with minimal
  CPU load.
- **Complementary filter** (Build 1): a lightweight fusion of the integrated
  gyro rate and the accelerometer tilt,

$$\theta_k = \alpha\left(\theta_{k-1} + \dot\theta_\text{gyro}\,\Delta t\right) + (1-\alpha)\,\theta_\text{acc}, \qquad \alpha = 0.98.$$

### 3.2 PID control

The Arduino DC builds use a discrete PID law in parallel (ideal) form,

$$u(t) = K_p\,e(t) + K_i\!\int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}, \qquad e = \theta_\text{ref} - \theta,$$

executed at a fixed 10 ms sample period with the output saturated to the motor
PWM range $[-255, 255]$. The proportional term supplies restoring effort
proportional to tilt, the derivative term adds damping, and the integral term
removes steady-state lean from mechanical asymmetry. Gains were obtained by the
Ziegler–Nichols method (§6).

### 3.3 LQR state feedback

The ESP32 build implements an optimal regulator that minimizes the quadratic
cost

$$J = \int_0^{\infty}\!\left(\mathbf{x}^{\top}\mathbf{Q}\,\mathbf{x} + u^{\top}\mathbf{R}\,u\right)dt,$$

for which the optimal control is the linear state feedback

$$u = -\mathbf{K}\mathbf{x}, \qquad \mathbf{K} = \mathbf{R}^{-1}\mathbf{B}^{\top}\mathbf{P},$$

where $\mathbf{P}$ is the symmetric positive-definite solution of the algebraic
Riccati equation

$$\mathbf{A}^{\top}\mathbf{P} + \mathbf{P}\mathbf{A} - \mathbf{P}\mathbf{B}\mathbf{R}^{-1}\mathbf{B}^{\top}\mathbf{P} + \mathbf{Q} = \mathbf{0}.$$

With the reduced state
$\mathbf{x} = \begin{bmatrix}\theta & \dot\theta & \dot{x}_\text{wheel}\end{bmatrix}^{\top}$,
the deployed control law is

$$u = -\left(K_\theta\,\theta + K_{\dot\theta}\,\dot\theta + K_{\dot x}\,\dot{x}_\text{wheel}\right),$$

with tilt and tilt-rate from the DMP and wheel velocity from the quadrature
encoders (1320 ticks/rev, low-pass filtered). A $\pm 35^\circ$ tilt cutoff acts
as a safety limit.

---

## 4. Hardware

```mermaid
flowchart LR
    IMU["MPU6050 (DMP)"] -->|pitch angle| CTRL["Controller<br/>PID / LQR"]
    CTRL -->|PWM / step| DRV["Motor driver<br/>L298N / DRV8825"]
    DRV --> MOT["Wheels"]
    MOT -->|physical tilt| IMU
```

| Component | Role |
|-----------|------|
| Arduino Uno | MCU for Builds 1–3 |
| ESP32 dev board | MCU for Build 4 (LQR) |
| MPU6050 | 6-axis IMU with on-board DMP |
| L298N / DRV8825 (×2) | DC / stepper motor drivers |
| DC gear motors or NEMA 17 (×2) | Actuators |
| Quadrature encoders (×2) | Wheel velocity (LQR build) |
| Li-ion battery pack | Power |

Complete pin-by-pin wiring tables and the bill of materials are in
**[docs/hardware.md](docs/hardware.md)**.

---

## 5. Software Architecture

The firmware is organized as a **PlatformIO** project; each variant is a
separate build environment sharing the vendored libraries in `lib/`
(`I2Cdev`, `MPU6050` with MotionApps/DMP, `PID_v1`, `LMotorController`).

| Build | Environment | File | MCU | Actuator | Controller | Gains |
|-------|-------------|------|-----|----------|-----------|-------|
| 1 | `uno_stepper` | `src/Selfbalancing.cpp` | Uno | NEMA 17 / DRV8825 | PD (comp. filter) | $K_p$ 15, $K_d$ 0.5 |
| 2 | `uno` (default) | `src/selfbalancing_dc.cpp` | Uno | DC / L298N | **PID** (Z–N) | $K_p$ 60, $K_i$ 270, $K_d$ 2.2 |
| 3 | `uno_cmd` | `src/pid_control_commands.cpp` | Uno | DC / L298N | PD + serial teleop | $K_p$ 200, $K_i$ 0.05, $K_d$ 170 |
| 4 | `esp32_lqr` | `src/LQR.cpp` | ESP32 | DC / L298N + encoders | **LQR** | $K_\theta$ 200, $K_{\dot\theta}$ 0.4, $K_{\dot x}$ 2.2 |

### Build & flash

```bash
pio run                      # default (Build 2: DC PID)
pio run -e uno_stepper       # Build 1
pio run -e uno_cmd           # Build 3
pio run -e esp32_lqr         # Build 4
pio run -e uno -t upload     # upload
pio device monitor           # serial monitor
```

`AccelStepper` (Build 1) is fetched automatically; the ESP32 build is pinned to
`espressif32@6.9.0` (Arduino-ESP32 core 2.x) for the legacy LEDC PWM API.

A host-side **LabVIEW + VISA** implementation, in which the Arduino is a
sensor/actuator bridge, is provided in **[labview/](labview)**.

---

## 6. Experimental Methodology

The primary DC balancing loop (Build 2) was tuned with the **Ziegler–Nichols
closed-loop (ultimate-gain) method**: with $K_i = K_d = 0$, $K_p$ is raised
until sustained oscillation at the ultimate gain $K_u$ and period $T_u$, after
which the classical rules $K_p = 0.6K_u$, $T_i = 0.5T_u$, $T_d = 0.125T_u$ give
the starting gains, which are then refined on the robot. The full procedure,
the conversion to the library's parallel-gain form, the deployed gains for all
builds, and the LQR gains are documented in **[docs/tuning.md](docs/tuning.md)**.

---

## 7. Results and Discussion

- **Sensor fusion.** The MPU6050 DMP produced a substantially more stable angle
  estimate than a raw software filter, directly easing controller tuning.
- **Actuation.** Stepper motors gave deterministic, repeatable motion and the
  simplest tuning; DC motors introduced nonlinearity, actuator delay and torque
  limits that measurably degraded balance quality.
- **Control law.** PID was sufficient for upright regulation; LQR state feedback
  gave coordinated use of angle, angular-rate and wheel-velocity information,
  with explicit damping of wheel drift.
- **Mechanical design.** Increasing the centre-of-mass height sharply reduced
  stability margins — performance was bounded by hardware (torque, bandwidth,
  geometry) at least as much as by the controller.

> _Quantitative results (step response, settling time, oscillation traces) can
> be added here to complete the experimental record; the measured $K_u$ and
> $T_u$ fields are left to be filled in [docs/tuning.md](docs/tuning.md)._

Demonstration videos: **[media/](media)** —
[Demo 1](media/IMG_4845.mov), [Demo 2](media/IMG_4846.mov).
(GitHub streams these on open; for an inline preview, drag a clip into the web
editor and paste the generated `user-attachments` link.)

---

## 8. Conclusion

Stable balancing of a two-wheeled robot is a combined challenge of sensor
fusion, control design, actuator selection, mechanical configuration and
real-time software. The MPU6050 DMP enabled reliable orientation estimation,
and the comparison between stepper/DC actuation and PID/LQR control provided
practical insight into the trade-offs and limits of each approach.

---

## 9. Future Work

- Higher-torque, lower-latency motor drivers to widen control bandwidth.
- Lower the centre of mass to improve stability margins.
- Full model-based LQR design with numerically computed gains from measured
  $(M, m, l, I)$.
- A state observer / Kalman filter for advanced estimation.
- Completion of the LabVIEW VIs and the Arduino serial-bridge firmware.

---

## Repository Structure

```
README.md                 This document
platformio.ini            PlatformIO build environments
src/                      Firmware variants (Builds 1–4)
lib/                      Vendored libraries (I2Cdev, MPU6050, PID_v1, LMotorController)
labview/                  LabVIEW + VISA implementation
docs/hardware.md          Wiring tables + block diagram
docs/tuning.md            Tuning methodology + deployed gains
media/                    Demonstration videos
```

---

## References

1. J. G. Ziegler and N. B. Nichols, "Optimum settings for automatic
   controllers," *Trans. ASME*, vol. 64, pp. 759–768, 1942.
2. K. Ogata, *Modern Control Engineering*, 5th ed. Prentice Hall, 2010.
3. B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic
   Methods*. Prentice Hall, 1990.
4. K. Ogata, *System Dynamics*, 4th ed. Prentice Hall, 2004 (inverted-pendulum
   modelling).
5. InvenSense, *MPU-6000/MPU-6050 Product Specification* and *Register Map*,
   2013.
