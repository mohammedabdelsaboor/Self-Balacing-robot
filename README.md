# Self-Balancing Robot — Arduino / PlatformIO Version

This branch contains the **microcontroller implementations** of the two-wheeled
self-balancing robot, built as a **PlatformIO** project. Orientation comes from
the **MPU6050 Digital Motion Processor (DMP)** and balance is held by a
**PID** or **LQR** feedback controller.

> For the project overview, schematics and demo videos see the **`overview`**
> branch. For the LabVIEW + VISA implementation see the **`labview`** branch.

---

## Layout

```
platformio.ini        ← build environments (one per program)
lib/                  ← shared libraries (vendored)
  I2Cdev/
  MPU6050/            MPU6050 + MotionApps20 (DMP) + helper_3dmath
  PID_v1/
  LMotorController/
src/                  ← the programs (one setup()/loop() each)
  selfbalancing_dc.cpp
  Selfbalancing.cpp
  pid_control_commands.cpp
  LQR.cpp
```

Libraries are separated from application code: everything in `lib/` is a
dependency, everything in `src/` is robot logic.

---

## Build environments

Each sketch is its own program, so every PlatformIO environment builds exactly
one file from `src/`.

| Environment | Source | Board | Actuator | Controller |
|-------------|--------|-------|----------|------------|
| `uno` (default) | `selfbalancing_dc.cpp` | Arduino Uno | DC motors / L298N | PID |
| `uno_stepper` | `Selfbalancing.cpp` | Arduino Uno | NEMA 17 / DRV8825 | PID (+ AccelStepper) |
| `uno_cmd` | `pid_control_commands.cpp` | Arduino Uno | DC motors / L298N | PID + serial commands |
| `esp32_lqr` | `LQR.cpp` | ESP32 | DC motors / L298N | LQR (state feedback) |

### Build / upload / monitor

```bash
pio run                      # build the default (uno) environment
pio run -e uno_stepper       # build a specific environment
pio run -e uno -t upload     # upload to the board
pio device monitor           # open the serial monitor
```

(Install PlatformIO via the VS Code extension or `pip install platformio`.)

---

## Dependencies

- Bundled in `lib/`: `I2Cdev`, `MPU6050` (with `MPU6050_6Axis_MotionApps20`),
  `PID_v1`, `LMotorController` — no manual install needed.
- Pulled automatically from the PlatformIO registry: **`AccelStepper`**
  (only for `uno_stepper`, declared in `platformio.ini`).

---

## Hardware

| Component | Role |
|-----------|------|
| Arduino Uno (ESP32 for `esp32_lqr`) | Sensing and control |
| MPU6050 | 6-axis IMU with on-board DMP |
| DRV8825 (×2) + NEMA 17 (×2) | Stepper configuration |
| L298N + DC gear motors (×2) | DC configuration |
| Li-ion battery pack | Power |

Wiring/schematics are on the **`overview`** branch under `docs/`.
