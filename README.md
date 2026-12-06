# 🤖 Self-Balancing Robot (PID & Complementary Filter)

![C++](https://img.shields.io/badge/Language-C++-blue.svg)
![Hardware](https://img.shields.io/badge/Hardware-Arduino%20%7C%20MPU6050-orange.svg)
![Status](https://img.shields.io/badge/Status-Completed-success.svg)

> **🥇 First Place — University-wide Robotics Competition, June 2025**

## 📖 Overview

This project is a two-wheeled self-balancing robot based on the inverted
pendulum concept. It utilizes a closed-loop control system to maintain
stability in real-time.

The system reads orientation data (pitch angle) from an IMU sensor, filters
the noise using a **complementary filter**, and computes the necessary motor
adjustments using a **PID (Proportional-Integral-Derivative)** controller.

<p align="center">
  <img src="assets/control-loop.svg" alt="Control loop: MPU6050, complementary filter, PID, L298N motors, with Bluetooth tuning" width="860" />
</p>

<!--
  TODO: Add a photo or short GIF of the robot balancing here, e.g.:
  ![Robot balancing demo](assets/balance-demo.gif)
  Drop the file into an `assets/` folder in this repo and update the path above.
-->

## 🚀 Key Features

* **Real-Time Stability:** Maintains vertical balance within ±2 degrees of error.
* **Sensor Fusion:** A **complementary filter** (α = 0.95) merges accelerometer
  data (noisy) and gyroscope data (prone to drift) into a stable pitch estimate.
* **PID Control Loop:** Custom-tuned P, I, and D parameters for rapid response
  to external disturbances.
* **Wireless Tuning:** An HC-05 Bluetooth module lets you start/stop balancing
  and retune Kp, Ki, Kd and the PWM limit live, without re-uploading code.
* **Safety Cut-off:** Motors stop automatically if the tilt exceeds 45°.

## 🛠️ Hardware Stack

* **Microcontroller:** Arduino board with a second hardware UART (`Serial1`),
  e.g. Arduino Nano Every — a classic Uno/Nano has no `Serial1` and won't compile
* **Sensor:** MPU6050 (6-Axis Accelerometer & Gyroscope)
* **Motor Driver:** L298N H-Bridge Module
* **Actuators:** 2x High-torque DC Gear Motors
* **Power:** 12V Li-ion Battery Pack
* **Communication:** HC-05 Bluetooth Module

## 💻 Software & Algorithms

### 1. The Complementary Filter

Raw sensor data is inherently imperfect. The accelerometer is sensitive to
vibrations, while the gyroscope drifts over time. A complementary filter
blends the two: it trusts the integrated gyro rate in the short term (95%)
and lets the accelerometer angle slowly correct the drift (5%).

```cpp
// From balance.ino
float accAngle = atan2(ax, az) * 180.0 / PI;      // angle from gravity
float gyroRate = (gy - gyroBias) / 131.0;         // deg/s, bias removed
float newAngle = alpha * (currentAngle + gyroRate * dt)
               + (1 - alpha) * accAngle;          // alpha = 0.95
```

The gyro bias is measured at start-up from 200 samples while the robot is
held still.

### 2. PID Control

The robot corrects its tilt by driving the wheels in the direction of the
fall. The PID controller calculates the motor speed (`Output`) based on the
error (`SetPoint - CurrentAngle`), with the set point at 0° (upright).
Starting gains are **Kp = 14.0, Ki = 0.6, Kd = 0.9**; the integral term is
clamped to ±50 to prevent wind-up, and the output is clamped to ±`maxPWM`
(default 150) and passed through a square-root curve for finer control
near upright.

* **Proportional (Kp):** Reacts to the current error (leaning angle).
* **Integral (Ki):** Reacts to the accumulation of past errors (eliminates
  steady-state drift).
* **Derivative (Kd):** Predicts future error based on the rate of change
  (dampens oscillations).

## 🔌 Pinout / Wiring

| Component | Arduino pin |
| --- | --- |
| **MPU6050 SDA** | SDA (A4 on Nano Every) |
| **MPU6050 SCL** | SCL (A5 on Nano Every) |
| **L298N ENA** (motor A speed) | 3 (PWM) |
| **L298N IN1 / IN2** (motor A direction) | 8 / 9 |
| **L298N ENB** (motor B speed) | 5 (PWM) |
| **L298N IN3 / IN4** (motor B direction) | 10 / 11 |
| **HC-05 TX** | `Serial1` RX (D0 on Nano Every) |
| **HC-05 RX** | `Serial1` TX (D1 on Nano Every) |

USB `Serial` (9600 baud) logs `angle,output,Kp,Ki,Kd,maxPWM` as CSV for the
Serial Plotter; Bluetooth runs at 9600 baud on `Serial1`.

### Bluetooth commands

Send one command per line from any serial Bluetooth terminal app:

| Command | Effect |
| --- | --- |
| `START` or `s` | Start balancing (resets integral) |
| `STOP` or `x` | Stop balancing and cut the motors |
| `P<value>` | Set Kp, e.g. `P14` |
| `I<value>` | Set Ki, e.g. `I0.6` |
| `D<value>` | Set Kd, e.g. `D0.9` |
| `M<value>` | Set the PWM limit, e.g. `M150` |
| `RST` or `r` | Re-initialise the MPU6050 |

## ⚙️ Installation & Usage

1. **Clone the repository:**
   ```bash
   git clone https://github.com/Kahaan83/Self-Balancing-robot.git
   ```
2. **Open the project:** Open `balance.ino` in the Arduino IDE.
3. **Install dependencies:** Ensure you have the `Wire.h` and `MPU6050`
   libraries installed via the Library Manager.
4. **Upload:** Connect your board via USB and upload the code.
5. **Calibration:** Place the robot on a flat surface and hold it upright
   before powering on to calibrate the gyro offsets.

## 📈 Future Improvements

* Implement a remote control feature via a mobile app.
* Upgrade to an ESP32 for faster processing and Wi-Fi telemetry.
* Add obstacle avoidance using ultrasonic sensors.

## 👤 Author

**Kahaan Shah**

* [GitHub](https://github.com/Kahaan83)
* [LinkedIn](https://www.linkedin.com/in/kahaan-shah-842095334/)

---

*This project was built as part of the University Robotics Competition 2025.*
