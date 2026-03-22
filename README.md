# 🤖 Autonomous Line Follower Bot

> Real-time sensor-based feedback control for high-contrast track tracing — built on Arduino Uno/Nano with a 6-channel IR array and PD controller.

![Platform](https://img.shields.io/badge/Platform-Arduino%20Uno%20%2F%20Nano-00979D?style=flat-square&logo=arduino&logoColor=white)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20(Arduino)-blue?style=flat-square)
![Control](https://img.shields.io/badge/Control-PD%20Feedback-orange?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

---

## 📋 Table of Contents

- [Overview](#-overview)
- [Hardware Requirements](#-hardware-requirements)
- [Wiring / Pin Map](#-wiring--pin-map)
- [How It Works](#-how-it-works)
- [Getting Started](#-getting-started)
- [Tuning Guide](#-tuning-guide)
- [Serial Debug Output](#-serial-debug-output)
- [Project Structure](#-project-structure)
- [Troubleshooting](#-troubleshooting)
- [Learning Outcomes](#-learning-outcomes)

---

## 🔍 Overview

This project implements a fully autonomous line-following robot using an **Arduino Uno or Nano**. A 6-element IR reflectance sensor array continuously samples the track surface. A **Proportional-Derivative (PD) control loop** computes steering correction in real time and adjusts left/right motor PWM values, enabling smooth, stable tracking.

**Key Features:**
- ⚡ PD feedback loop running at ~2 kHz
- 📡 6-sensor weighted-centroid positional error
- 🔄 Automatic lost-line recovery
- 🖥️ Live Serial debug output (disable for competition)
- 🧩 Single-file, no external libraries required

---

## 🛒 Hardware Requirements

| Component | Specification | Qty |
|---|---|:---:|
| Arduino Uno / Nano | ATmega328P, 16 MHz | 1 |
| IR Reflectance Sensors | TCRT5000 or equivalent (analog), 5 V | 6 |
| Motor Driver Module | L298N Dual H-Bridge | 1 |
| DC Gear Motors | 3–6 V, 150–300 RPM | 2 |
| Robot Chassis + Wheels | Any 2WD chassis | 1 |
| Battery Pack | 7–12 V, ≥ 1000 mAh (NiMH or Li-ion) | 1 |
| Jumper Wires | Male-to-male & male-to-female | — |

---

## 🔌 Wiring / Pin Map

```
Arduino         →   Connected To
─────────────────────────────────────────────────────
A0              →   IR Sensor 1 OUT  (leftmost)
A1              →   IR Sensor 2 OUT
A2              →   IR Sensor 3 OUT
A3              →   IR Sensor 4 OUT
A4              →   IR Sensor 5 OUT
A5              →   IR Sensor 6 OUT  (rightmost)

D9  (PWM)       →   L298N  ENA       (Left motor speed)
D10 (PWM)       →   L298N  ENB       (Right motor speed)
D4              →   L298N  IN1       (Left motor dir A)
D5              →   L298N  IN2       (Left motor dir B)
D6              →   L298N  IN3       (Right motor dir A)
D7              →   L298N  IN4       (Right motor dir B)

5V              →   IR Sensor VCC (all 6)
GND             →   IR Sensor GND, L298N GND (common)
VIN             →   Battery positive (7–12 V)
```

> **Note:** The L298N onboard 5V regulator can power the Arduino via VIN — fit the ENA-5V jumper and ensure battery voltage is ≤ 12 V.

---

## ⚙️ How It Works

### 1 — IR Sampling
Each sensor outputs an analog voltage. Values below `IR_THRESHOLD` (default `500`) indicate the sensor is over the **black track line**.

```cpp
sensorBits[i] = (analogRead(IR_PINS[i]) < IR_THRESHOLD);
```

### 2 — Weighted Centroid Error
Sensors are assigned weights from **–5** (far left) to **+5** (far right). The signed error is the weighted average of all active sensors.

```
error = Σ(weight[i] × sensor[i])  /  COUNT(active sensors)

Weights:  S1   S2   S3   S4   S5   S6
          -5   -3   -1   +1   +3   +5

error = 0   → robot centred on line
error < 0   → line is to the LEFT
error > 0   → line is to the RIGHT
```

### 3 — PD Correction

```cpp
correction = (KP * error) + (KD * (error - lastError));

leftPWM  = constrain(BASE_SPEED + correction, 0, 255);
rightPWM = constrain(BASE_SPEED - correction, 0, 255);
```

### 4 — Motor Drive
Corrected PWM values are written to the L298N enable pins. The loop repeats every **500 µs (~2 kHz)**.

### 5 — Lost-Line Recovery
If all sensors read white (no line detected), the bot spins toward the **last known error direction** until the line is reacquired.

---

## 🚀 Getting Started

### Prerequisites
- [Arduino IDE 1.8+](https://www.arduino.cc/en/software) or Arduino IDE 2.x
- USB-A to USB-B cable (Uno) or USB to Mini/Micro-B (Nano)
- No external libraries needed

### Upload Steps

1. **Clone this repo**
   ```bash
   git clone https://github.com/your-username/line-follower-bot.git
   cd line-follower-bot
   ```

2. **Open the sketch**
   ```
   File > Open > line_follower_bot.ino
   ```

3. **Select your board**
   ```
   Tools > Board > Arduino AVR Boards > Arduino Uno  (or Nano)
   ```

4. **Select the port**
   ```
   Tools > Port > COMx  (Windows)  or  /dev/ttyUSBx  (Linux/Mac)
   ```

5. **Upload**
   ```
   Ctrl + U  (or click the → Upload button)
   ```

6. **Open Serial Monitor** at `9600` baud to view live telemetry.

---

## 🎛️ Tuning Guide

All tuning constants are at the top of the sketch for easy access:

```cpp
const int   BASE_SPEED   = 200;   // Base PWM duty (0–255)
const float KP           = 30.0;  // Proportional gain
const float KD           = 10.0;  // Derivative gain
const int   IR_THRESHOLD = 500;   // Analog threshold (0–1023)
```

| Parameter | Default | Increase → | Decrease → |
|---|:---:|---|---|
| `BASE_SPEED` | `200` | Faster overall speed | Slower, more stable on curves |
| `KP` | `30` | Faster correction (may oscillate) | Sluggish, drifts off line |
| `KD` | `10` | Damped, smoother turns | Oscillation on sharp corners |
| `IR_THRESHOLD` | `500` | More sensitive (picks up grey) | Less sensitive |

### Recommended Tuning Sequence

1. Set `KD = 0`. Increase `KP` until the bot oscillates, then back off **20%**.
2. Re-enable `KD`. Raise it until oscillation is damped and turns are smooth.
3. Increase `BASE_SPEED` gradually. Re-tune `KP`/`KD` if tracking becomes unstable.
4. Calibrate `IR_THRESHOLD` for your track — open Serial Monitor and observe raw analog values on and off the line.

---

## 🖥️ Serial Debug Output

With Serial Monitor open at **9600 baud**, each loop prints:

```
IR:[0,0,1,1,0,0] Err:0.0  L:200 R:200    ← centred on line
IR:[0,0,0,1,1,0] Err:2.0  L:260 R:140    ← line to the right
IR:[0,1,1,0,0,0] Err:-2.0 L:140 R:260    ← line to the left
IR:[0,0,0,0,0,0] Err:0.0  L:80  R:200    ← line lost, recovering
```

> **Competition tip:** Comment out `debugPrint()` in `loop()` and `Serial.begin()` in `setup()` to save ~2 ms per loop.

---

## 📁 Project Structure

```
line-follower-bot/
├── line_follower_bot.ino   # Main Arduino sketch (all logic)
└── README.md               # This file
```

The sketch is self-contained — no external libraries required. Sections are clearly separated:

- **Pin definitions** — IR sensor and motor driver pins
- **Tuning constants** — `KP`, `KD`, `BASE_SPEED`, `IR_THRESHOLD`
- `setup()` — pin modes, serial init, forward direction set
- `loop()` — read → error → PD → PWM → drive
- **Motor helpers** — `setForward()`, `motorStop()`, `spinLeft()`, `spinRight()`
- **Debug** — `debugPrint()`

---

## 🔧 Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| Bot spins constantly | Sensors never detect line | Check IR orientation & `IR_THRESHOLD` |
| Goes straight off line | Left/right motors swapped | Swap ENA/ENB or IN1/IN3 wires |
| Oscillates wildly | `KP` too high | Reduce `KP` by 20–30% |
| Slow to correct curves | `KP` too low | Increase `KP` in steps of 5 |
| Overshoots every corner | `KD` too low | Increase `KD` in steps of 2 |
| Serial shows all zeros | Sensors not powered | Check 5V and GND connections |
| Motors don't spin | Wrong PWM pins / ENA jumper off | Verify D9/D10; remove ENA-5V jumper |

---

## 📚 Learning Outcomes

Working through this project builds hands-on experience in:

- **Sensor feedback** — reading and thresholding analog IR values
- **Weighted centroid** — sub-millimetre positional error estimation
- **PD/PID control** — designing and iteratively tuning a feedback controller
- **Real-time embedded systems** — decision-making at kHz loop rates
- **Motor control** — PWM speed + H-bridge direction control
- **Error handling** — lost-line recovery strategies
- **Serial debugging** — inspecting live embedded system state

---

<div align="center">

**Built with ❤️ for robotics learners and competition teams**

*Arduino · C++ · IR Sensors · PD Control · Embedded Systems*

</div>
