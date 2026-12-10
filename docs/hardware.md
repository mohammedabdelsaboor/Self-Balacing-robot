# Hardware & Wiring

All connections below are derived directly from the pin assignments in the
firmware ([`../src/`](../src)). There is no separate schematic image; these
tables and the block diagram are the authoritative wiring reference.

---

## System block diagram

```mermaid
flowchart LR
    BAT["Li-ion battery pack"] -->|VIN| DRV["Motor driver<br/>(L298N or DRV8825)"]
    BAT -->|5V/3V3| MCU["MCU<br/>(Arduino Uno / ESP32)"]
    IMU["MPU6050 IMU<br/>(DMP)"] -->|I2C: SDA/SCL| MCU
    IMU -->|INT| MCU
    MCU -->|direction + PWM| DRV
    DRV -->|drive| ML["Left motor"]
    DRV -->|drive| MR["Right motor"]
    ENC["Wheel encoders<br/>(ESP32/LQR only)"] -->|quadrature A/B| MCU
```

---

## Shared sensor — MPU6050 (all builds)

The MPU6050 communicates over I²C and raises an interrupt when a new DMP packet
is ready.

| MPU6050 pin | Arduino Uno | ESP32 (LQR) |
|-------------|-------------|-------------|
| VCC | 5V (or 3V3) | 3V3 |
| GND | GND | GND |
| SDA | A4 | GPIO 21 |
| SCL | A5 | GPIO 22 |
| INT | D2 (INT0) | GPIO 23 |

---

## Build 1 — Arduino Uno + stepper motors (`src/Selfbalancing.cpp`)

Two **DRV8825** drivers in STEP/DIR mode, driven through the `AccelStepper`
library.

| Signal | Uno pin | Driver |
|--------|---------|--------|
| Stepper 1 STEP | D2 | DRV8825 #1 |
| Stepper 1 DIR  | D3 | DRV8825 #1 |
| Stepper 2 STEP | D4 | DRV8825 #2 |
| Stepper 2 DIR  | D5 | DRV8825 #2 |

> Note: the stepper build reads the MPU6050 with a complementary filter rather
> than the DMP interrupt, so the IMU INT pin is not used here.

---

## Build 2 — Arduino Uno + DC motors (`src/selfbalancing_dc.cpp`)

One **L298N** dual H-bridge.

| L298N | Uno pin | Function |
|-------|---------|----------|
| ENA | D11 (PWM) | Left speed |
| IN1 | D7 | Left dir A |
| IN2 | D6 | Left dir B |
| IN3 | D5 | Right dir A |
| IN4 | D4 | Right dir B |
| ENB | D10 (PWM) | Right speed |

---

## Build 3 — Arduino Uno + DC motors, serial commands (`src/pid_control_commands.cpp`)

Same L298N driver; note the IN1/IN2 pins are swapped relative to Build 2.

| L298N | Uno pin | Function |
|-------|---------|----------|
| ENA | D11 (PWM) | Left speed |
| IN1 | D6 | Left dir A |
| IN2 | D7 | Left dir B |
| IN3 | D4 | Right dir A |
| IN4 | D5 | Right dir B |
| ENB | D10 (PWM) | Right speed |

Serial commands (115200/9600 baud): `w`/`s` tilt forward/back, `a`/`d` steer,
`x` recentre.

---

## Build 4 — ESP32 + DC motors + encoders (`src/LQR.cpp`)

L298N driven with the ESP32 **LEDC** PWM peripheral (20 kHz, 8-bit), plus
quadrature wheel encoders for the velocity state.

| L298N | ESP32 GPIO | Function |
|-------|-----------|----------|
| ENA | 25 (LEDC ch0) | Left speed |
| IN1 | 26 | Left dir A |
| IN2 | 27 | Left dir B |
| IN3 | 12 | Right dir A |
| IN4 | 13 | Right dir B |
| ENB | 14 (LEDC ch1) | Right speed |

| Encoder | ESP32 GPIO |
|---------|-----------|
| Left A  | 34 |
| Left B  | 35 |
| Right A | 32 |
| Right B | 33 |

Encoder parameters: 11 PPR × 4 (quadrature) × 30 (gear ratio) = **1320 ticks/rev**.

---

## Bill of materials

### Shared
| Component | Description |
|-----------|-------------|
| Arduino Uno | MCU for Builds 1–3 |
| ESP32 dev board | MCU for Build 4 (LQR) |
| MPU6050 | 6-axis IMU with on-board DMP |
| Wheels + chassis | Mechanical structure |
| Li-ion battery pack | Power supply |

### Stepper configuration
| Component | Description |
|-----------|-------------|
| DRV8825 (×2) | Stepper drivers |
| NEMA 17 (×2) | Bipolar stepper motors |

### DC configuration
| Component | Description |
|-----------|-------------|
| L298N | Dual H-bridge driver |
| DC gear motors (×2) | Brushed motors |
| Quadrature encoders (×2) | Wheel velocity (LQR build) |
