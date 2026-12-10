# Self-Balancing Robot

A two-wheeled self-balancing (inverted-pendulum) robot, implemented across
multiple actuation methods and control strategies. The project compares
**stepper vs DC motors**, **PID vs LQR** control, and **on-board (Arduino) vs
host-side (LabVIEW)** architectures, and documents the real-world hardware
limits that govern stability.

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

The robot maintains upright balance in real time using closed-loop feedback.
Orientation is obtained from an **MPU6050 IMU** whose on-board **Digital Motion
Processor (DMP)** fuses accelerometer and gyroscope data into a drift-reduced
pitch angle. That angle drives a feedback controller — **PID** in the Arduino
and LabVIEW builds, **LQR state feedback** in the ESP32 build — which commands
the motors to counteract tilt. Four firmware variants let the stepper/DC and
PID/LQR trade-offs be compared on the same mechanical platform.

---

## Objectives

- Design and implement a closed-loop controller that keeps the robot upright.
- Use the MPU6050 DMP for low-noise, low-latency orientation feedback.
- Compare stepper-motor and DC-motor actuation on identical hardware.
- Compare classical **PID** tuning (Ziegler–Nichols) with **LQR** state feedback.
- Document how mechanical design (centre-of-mass height, torque, delay) bounds
  achievable stability.

---

## Repository layout

```
├── README.md
├── platformio.ini          # build environments (one per firmware variant)
├── src/                     # application firmware
│   ├── Selfbalancing.cpp        # Build 1 — Uno + steppers, PD
│   ├── selfbalancing_dc.cpp     # Build 2 — Uno + DC, PID (Z–N)
│   ├── pid_control_commands.cpp # Build 3 — Uno + DC, PD + serial teleop
│   └── LQR.cpp                  # Build 4 — ESP32 + DC + encoders, LQR
├── lib/                     # vendored libraries (I2Cdev, MPU6050, PID_v1, LMotorController)
├── labview/                 # LabVIEW + VISA implementation (DC motors)
├── docs/
│   ├── hardware.md          # wiring tables + block diagram
│   └── tuning.md            # Ziegler–Nichols method + deployed gains
└── media/                   # demonstration videos
```

---

## System architecture

```mermaid
flowchart LR
    IMU["MPU6050 (DMP)"] -->|pitch angle| CTRL["Controller<br/>PID / LQR"]
    CTRL -->|PWM / step| DRV["Motor driver<br/>L298N / DRV8825"]
    DRV --> MOT["Wheels"]
    MOT -->|physical tilt| IMU
```

Full pin-by-pin wiring for every build is in **[docs/hardware.md](docs/hardware.md)**.

---

## Hardware

| Component | Role |
|-----------|------|
| Arduino Uno | MCU for Builds 1–3 |
| ESP32 dev board | MCU for Build 4 (LQR) |
| MPU6050 | 6-axis IMU with on-board DMP |
| L298N / DRV8825 (×2) | DC / stepper motor drivers |
| DC gear motors or NEMA 17 (×2) | Actuators |
| Quadrature encoders (×2) | Wheel velocity (LQR build) |
| Li-ion battery pack | Power |

See **[docs/hardware.md](docs/hardware.md)** for the complete bill of materials
and wiring tables.

---

## Control strategies

Orientation feedback is identical across builds (MPU6050 DMP pitch). The
controllers differ:

| Build | File | Controller | Gains |
|-------|------|-----------|-------|
| 1. Stepper | `src/Selfbalancing.cpp` | PD, complementary filter | Kp 15, Kd 0.5 |
| 2. DC | `src/selfbalancing_dc.cpp` | **PID** (Ziegler–Nichols) | Kp 60, Ki 270, Kd 2.2 |
| 3. DC + teleop | `src/pid_control_commands.cpp` | PD-dominant + serial commands | Kp 200, Ki 0.05, Kd 170 |
| 4. ESP32 | `src/LQR.cpp` | **LQR** state feedback | Kθ 200, Kθ̇ 0.4, Kẋ 2.2 |

The tuning methodology (Ziegler–Nichols closed-loop procedure), the controller
equations, and notes on each variant are in **[docs/tuning.md](docs/tuning.md)**.

---

## Build & flash (PlatformIO)

Each firmware variant is its own PlatformIO environment:

```bash
pio run                      # build the default (uno / DC PID) environment
pio run -e uno_stepper       # Build 1 — steppers
pio run -e uno               # Build 2 — DC PID
pio run -e uno_cmd           # Build 3 — DC PID + serial teleop
pio run -e esp32_lqr         # Build 4 — ESP32 LQR
pio run -e uno -t upload     # upload to the board
pio device monitor           # serial monitor
```

Libraries in `lib/` are bundled; `AccelStepper` (stepper build) is fetched
automatically from the PlatformIO registry. The ESP32 build is pinned to
`espressif32@6.9.0` (Arduino-ESP32 core 2.x) for the legacy LEDC PWM API.

---

## LabVIEW implementation

A host-side variant runs the controller in **LabVIEW**, with the Arduino acting
as a sensor/actuator bridge over **VISA serial**. See **[labview/](labview)**.

---

## Demonstrations

Demonstration videos are in **[media/](media)**:

- [Demo 1 — media/IMG_4845.mov](media/IMG_4845.mov)
- [Demo 2 — media/IMG_4846.mov](media/IMG_4846.mov)

> GitHub streams these when you open the file. To embed an auto-playing preview
> at the top of this README, drag the clip into the GitHub web editor and paste
> the generated `user-attachments` link here.

---

## Key observations

- The MPU6050 **DMP** substantially improves angle stability over a raw
  software filter, making the controllers easier to tune.
- **Stepper** motors give deterministic, repeatable motion and the simplest
  tuning; **DC** motors introduce nonlinearity, delay and torque limits that
  directly degrade balance.
- Raising the **centre of mass** sharply reduces stability margins.
- Overall performance is bounded by **hardware** (actuator bandwidth, torque,
  mechanical design) at least as much as by the control algorithm.

---

## Future work

- Faster/higher-torque motor drivers to widen the control bandwidth.
- Lower the centre of mass to improve stability margins.
- Full **LQR/state-space** design with a model-based gain computation.
- Add a state observer / advanced sensor fusion.
- Complete the LabVIEW VIs and the Arduino serial-bridge firmware.
