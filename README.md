# Two-Wheeled Self-Balancing Robot

**Mohammed Abdelsabour**

This is a two-wheeled robot that keeps itself upright. It is the classic
inverted-pendulum problem, and I used it to compare a few design choices on one
chassis: stepper motors against DC motors, a PID controller against an LQR, and
running the control loop on the Arduino against running it off-board in LabVIEW.

<p align="center">
  <img src="https://github.com/user-attachments/assets/0f9456c4-af40-45c2-a49a-6bac624c76b0" width="45%" />
  <img src="https://github.com/user-attachments/assets/b35528be-25dc-4952-9109-12a4ea6aa7e9" width="45%" />
</p>

---

## Abstract

The robot balances by measuring how far it is tilting and driving the wheels to
push back. Tilt comes from an **MPU6050** IMU, whose built-in **Digital Motion
Processor (DMP)** fuses the accelerometer and gyroscope and hands back a clean
pitch angle, so the microcontroller does not have to filter the raw data itself.
I wrote four firmware versions so each design choice could be looked at on its
own: an Arduino PD controller with stepper motors, an Arduino PID with DC motors
(tuned by Ziegler–Nichols), a DC version that also takes steering commands over
serial, and an ESP32 LQR that uses full state feedback with wheel encoders for
speed. There is also a LabVIEW version that talks to the Arduino over VISA
serial, which made it quick to try gains without reflashing. The short version
of what I found: the DMP makes a big difference to how steady the angle reading
is, steppers are much easier to tune than DC motors, and in the end the
mechanical build (how high the mass sits, how much torque the motors have) limits
balance as much as the control law does.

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

A balancing robot has two wheels on a single axle and a body that wants to fall
over. It is underactuated: there are more things that can move (tilt and
position) than there are motors to move them. On its own the upright position is
unstable, so any small lean keeps growing until it tips. The only way to keep it
up is to measure the lean many times a second and react to it.

That is what makes it a good project. You end up touching the dynamics, the
sensor and its noise, the limits of the motors, and the timing of the control
loop all at once. The sections below walk through the model (§2), the control
laws (§3), the hardware (§4), the code (§5), how I tuned it (§6), and what
actually happened (§7).

---

## 2. Dynamic Model

### 2.1 Equations of motion

Model the body as an inverted pendulum of mass $m$ with its centre of mass a
distance $l$ above the wheel axis, sitting on a base of mass $M$ that a
horizontal force $F$ pushes along the ground. The equations of motion are

$$(M+m)\,\ddot{x} + m l\,\ddot\theta\cos\theta - m l\,\dot\theta^{2}\sin\theta = F$$

$$(I + m l^{2})\,\ddot\theta + m l\,\ddot{x}\cos\theta - m g l\,\sin\theta = 0$$

### 2.2 Linearization

While it is balancing, the robot only ever sits near upright, so $\theta$ stays
small. Using $\sin\theta \approx \theta$, $\cos\theta \approx 1$ and dropping the
tiny $\dot\theta^{2}\theta$ term leaves a linear model:

$$(M+m)\,\ddot{x} + m l\,\ddot\theta = F$$

$$(I + m l^{2})\,\ddot\theta + m l\,\ddot{x} - m g l\,\theta = 0$$

### 2.3 State-space representation

Take the state as $\mathbf{x} = \begin{bmatrix} x & \dot{x} & \theta & \dot\theta \end{bmatrix}^{\top}$
with input $u = F$. The linear model becomes

$$\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}u, \qquad y = \mathbf{C}\mathbf{x}.$$

$(\mathbf{A},\mathbf{B})$ is controllable, which is the formal reason a
state-feedback law can pull the unstable pole back into the stable region and
hold the robot up. The actual numbers in $\mathbf{A}$ and $\mathbf{B}$ depend on
the measured $(M, m, l, I)$. The ESP32 build (§3.3) drops wheel position and
works with the reduced state
$\begin{bmatrix}\theta & \dot\theta & \dot{x}_\text{wheel}\end{bmatrix}^{\top}$,
since nothing is trying to hold it at a fixed spot on the floor.

---

## 3. Control Design

### 3.1 Getting the angle

Every controller works from the pitch angle $\theta$. I get it two ways:

- **MPU6050 DMP** (Builds 2–4). The IMU fuses its own accelerometer and
  gyroscope and outputs a quaternion, and I read pitch out of that. It is clean,
  it does not drift much, and it barely costs any CPU time.
- **Complementary filter** (Build 1). A simple blend of the integrated gyro rate
  and the accelerometer tilt:

$$\theta_k = \alpha\left(\theta_{k-1} + \dot\theta_\text{gyro}\,\Delta t\right) + (1-\alpha)\,\theta_\text{acc}, \qquad \alpha = 0.98.$$

### 3.2 PID control

The DC builds run a standard PID on the angle error $e = \theta_\text{ref} - \theta$:

$$u(t) = K_p\,e(t) + K_i\!\int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt},$$

on a fixed 10 ms tick, with the output clamped to the PWM range $[-255, 255]$.
The $K_p$ term pushes back harder the more it leans, $K_d$ damps the motion so it
does not overshoot, and $K_i$ cleans up the slow lean that comes from the robot
not being perfectly symmetric. I set the gains with Ziegler–Nichols (§6).

### 3.3 LQR state feedback

The ESP32 build uses an LQR instead. Rather than tune three terms by feel, you
pick a cost that trades off how much you care about the state staying small
against how much control effort you are willing to spend,

$$J = \int_0^{\infty}\!\left(\mathbf{x}^{\top}\mathbf{Q}\,\mathbf{x} + u^{\top}\mathbf{R}\,u\right)dt,$$

and the optimal controller is a straight state feedback,

$$u = -\mathbf{K}\mathbf{x}, \qquad \mathbf{K} = \mathbf{R}^{-1}\mathbf{B}^{\top}\mathbf{P},$$

where $\mathbf{P}$ solves the algebraic Riccati equation

$$\mathbf{A}^{\top}\mathbf{P} + \mathbf{P}\mathbf{A} - \mathbf{P}\mathbf{B}\mathbf{R}^{-1}\mathbf{B}^{\top}\mathbf{P} + \mathbf{Q} = \mathbf{0}.$$

On the robot, with the reduced state
$\mathbf{x} = \begin{bmatrix}\theta & \dot\theta & \dot{x}_\text{wheel}\end{bmatrix}^{\top}$,
that comes out as

$$u = -\left(K_\theta\,\theta + K_{\dot\theta}\,\dot\theta + K_{\dot x}\,\dot{x}_\text{wheel}\right).$$

Angle and angle rate come from the DMP; wheel speed comes from the quadrature
encoders (1320 ticks/rev, then low-pass filtered). If the tilt ever passes
$\pm 35^\circ$ the motors cut out, as a safety stop.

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

Every pin, for every build, is listed in **[docs/hardware.md](docs/hardware.md)**
along with the full parts list.

---

## 5. Software Architecture

The firmware is a **PlatformIO** project. Each version is its own build
environment, and they all share the libraries in `lib/` (`I2Cdev`, `MPU6050`
with the DMP/MotionApps header, `PID_v1`, `LMotorController`).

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

`AccelStepper` (Build 1) is pulled in automatically. The ESP32 build is pinned to
`espressif32@6.9.0` (Arduino-ESP32 core 2.x) because `LQR.cpp` uses the older
LEDC PWM calls that core 3.x dropped.

The LabVIEW version, where the Arduino is only a sensor/motor bridge over VISA
serial, lives in **[labview/](labview)**.

---

## 6. How I Tuned It

Build 2 (the DC PID) was tuned with the **Ziegler–Nichols** closed-loop method.
You start with $K_i$ and $K_d$ at zero, raise $K_p$ until the robot rocks back
and forth at a steady amplitude, and note that gain ($K_u$) and the period of
the rocking ($T_u$). The Z–N rules ($K_p = 0.6K_u$, $T_i = 0.5T_u$,
$T_d = 0.125T_u$) give a starting point, and then I nudged the gains on the real
robot from there. The full working, including how those convert to the library's
gains and the numbers for every build, is in **[docs/tuning.md](docs/tuning.md)**.

---

## 7. Results and Discussion

- **The DMP angle.** Switching from a raw software filter to the DMP made the
  angle much steadier, which was what made the gains findable at all.
- **Steppers vs DC.** The steppers moved exactly as told and were easy to tune.
  The DC motors brought in backlash, lag and a torque ceiling, and the balance
  quality dropped off because of it.
- **PID vs LQR.** PID was enough to keep it upright. The LQR used the angle,
  angle rate and wheel speed together, which let it damp the slow forward/back
  drift that PID alone kept fighting.
- **Where it broke down.** Raising the centre of mass cut the stability margin
  fast. More often than not the limit was the hardware (torque, response speed,
  geometry), not the controller.

> _I still want to add real measurements here (a step response, settling time, a
> plot of the oscillation), and the measured $K_u$ / $T_u$ in
> [docs/tuning.md](docs/tuning.md)._

**Demonstration videos** (also in [media/](media)):

https://github.com/mohammedabdelsaboor/Self-Balacing-robot/raw/main/media/IMG_4845.mov

https://github.com/mohammedabdelsaboor/Self-Balacing-robot/raw/main/media/IMG_4846.mov

> If a clip does not play inline, open it from [media/](media). To force an
> auto-playing preview, drag the file into the GitHub web editor and paste the
> `user-attachments` link it generates.

---

## 8. Conclusion

Keeping a two-wheeled robot upright turned out to be a bit of everything: a
decent angle reading, a controller that reacts fast enough, motors that can
actually deliver, and a frame that is not working against you. The MPU6050 DMP
took care of the sensing, and building the same robot four ways made the
stepper/DC and PID/LQR trade-offs concrete instead of theoretical.

---

## Repository Structure

```
README.md                 This document
platformio.ini            PlatformIO build environments
src/                      Firmware versions (Builds 1–4)
lib/                      Bundled libraries (I2Cdev, MPU6050, PID_v1, LMotorController)
labview/                  LabVIEW + VISA version
docs/hardware.md          Wiring tables + block diagram
docs/tuning.md            Tuning method + the gains I used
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
