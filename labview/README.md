# LabVIEW + VISA Implementation (DC motors)

This subproject implements the balancing controller in **LabVIEW**, with an
Arduino acting purely as a sensor/actuator interface over **VISA serial**.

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

## Contents

| Folder | What goes here |
|--------|----------------|
| [`vi-files/`](vi-files) | LabVIEW VIs: front panel + block diagram for the balancing controller. |
| [`arduino-firmware/`](arduino-firmware) | The Arduino serial-bridge sketch (DMP angle out, motor commands in). |

> These folders are **skeletons** — drop the actual `.vi` files and the bridge
> sketch in as they are finalized.

## Requirements

- **LabVIEW** with the **VISA** driver installed.
- Arduino Uno/Nano + **MPU6050** + **L298N** + DC gear motors (×2).
- A USB serial link between the PC (LabVIEW) and the Arduino.

> The LabVIEW implementation targets **DC motors only**. Stepper motors are used
> exclusively in the Arduino implementations (see [`../src/`](../src)).
