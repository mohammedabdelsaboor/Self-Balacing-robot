# Self-Balancing Robot — Arduino IDE Version

This branch contains the **Arduino-based implementations** of the two-wheeled
self-balancing robot. Everything here runs entirely on the microcontroller
(C++ in the Arduino IDE) with orientation estimation handled by the
**MPU6050 Digital Motion Processor (DMP)** and a **PID**/**LQR** feedback
controller.

> For the project overview, schematics and demo videos see the **`main`**
> branch. For the LabVIEW + VISA implementation see the **`labview`** branch.

---

## Sketches

Each sketch lives in its own folder so it opens directly in the Arduino IDE.

| Folder | Sketch | Actuator | Controller | Notes |
|--------|--------|----------|------------|-------|
| [`Selfbalancing/`](Selfbalancing) | `Selfbalancing.ino` | NEMA 17 stepper (×2) via DRV8825 | PID | Uses the `AccelStepper` library; deterministic low-speed motion. |
| [`selfbalancing_dc/`](selfbalancing_dc) | `selfbalancing_dc.ino` | DC gear motors via L298N | PID | PWM balance loop driven by the DMP pitch angle. |
| [`pid_control_commands/`](pid_control_commands) | `pid_control_commands.ino` | DC gear motors via L298N | PID | DC version with serial command handling. |
| [`LQR/`](LQR) | `LQR.ino` | DC gear motors via L298N | LQR (state feedback) | Targets an **ESP32** (240 MHz) for the heavier state-feedback math. |

---

## Required Libraries

The custom/reference libraries needed to compile the DC and PID sketches are
bundled in [`libraries/arduino-self-balancing-robot-master.zip`](libraries):

- `I2Cdev`
- `MPU6050` (with `MPU6050_6Axis_MotionApps20`)
- `PID_v1`
- `LMotorController`

**Install:** in the Arduino IDE, use *Sketch → Include Library → Add .ZIP
Library…* and select the zip (or extract its contents into your Arduino
`libraries/` folder). The stepper sketch additionally needs the standard
**`AccelStepper`** library from the Library Manager.

---

## Hardware

| Component | Role |
|-----------|------|
| Arduino Uno / Nano (ESP32 for `LQR.ino`) | Sensing and control |
| MPU6050 | 6-axis IMU with on-board DMP |
| DRV8825 (×2) + NEMA 17 (×2) | Stepper configuration |
| L298N + DC gear motors (×2) | DC configuration |
| Li-ion battery pack | Power |

Wiring/schematics are on the **`main`** branch under `docs/`.
