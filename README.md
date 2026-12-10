# Self-Balancing Robot — LabVIEW Version

This branch contains the **LabVIEW + VISA implementation** of the two-wheeled
self-balancing robot, using **DC gear motors** driven by an **L298N** driver.

High-level control, monitoring and visualization run in **LabVIEW**, while an
Arduino acts purely as a sensor/actuator interface: it reads the **MPU6050**
via the **DMP**, streams the processed pitch angle to LabVIEW over **VISA
serial**, and drives the motors from the commands LabVIEW sends back.

> For the project overview, schematics and demo videos see the **`overview`**
> branch. For the pure-Arduino (stepper/DC/LQR) implementations see the
> **`main`** branch.

---

## Architecture

```
MPU6050 ──DMP──> Arduino ──VISA serial──> LabVIEW (PID + visualization)
                    ▲                           │
                    └────── motor commands ◀─────┘
                    │
                  L298N ──> DC gear motors (×2)
```

- **LabVIEW** — control logic, real-time plots (tilt angle, error, control
  effort) and online PID tuning.
- **Arduino** — DMP orientation streaming and L298N motor actuation only.

---

## Contents

| Folder | What goes here |
|--------|----------------|
| [`vi-files/`](vi-files) | LabVIEW VIs: front panel + block diagram for the balancing controller. |
| [`arduino-firmware/`](arduino-firmware) | The Arduino serial-bridge sketch (DMP angle out, motor commands in). |

> These folders are currently **skeletons** — drop the actual `.vi` files and
> the bridge sketch in as they are finalized. See each folder's README.

---

## Requirements

- **LabVIEW** with the **VISA** driver installed.
- Arduino Uno/Nano + **MPU6050** + **L298N** + DC gear motors (×2).
- A USB serial connection between the PC (LabVIEW) and the Arduino.

> **Note:** The LabVIEW implementation targets **DC motors only**. Stepper
> motors are used exclusively in the `main` (Arduino) branch.
