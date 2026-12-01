# Micromouse Maze Solver

![ESP32](https://img.shields.io/badge/-ESP32-2b2b2b?style=flat-square) ![C++](https://img.shields.io/badge/-C++-2b2b2b?style=flat-square) ![VL53L0X](https://img.shields.io/badge/-VL53L0X-2b2b2b?style=flat-square) ![MPU6050](https://img.shields.io/badge/-MPU6050-2b2b2b?style=flat-square)

ESP32 micromouse that explores a maze using time-of-flight wall sensing, encoder odometry and gyro-locked 90° turns.

<p align="center">
  <img src="https://raw.githubusercontent.com/mubinzz/Muhammod-Mubin/main/projects/ms1.jpeg" width="32%" alt="photo">
  <img src="https://raw.githubusercontent.com/mubinzz/Muhammod-Mubin/main/projects/ms2.jpeg" width="32%" alt="photo">
  <img src="https://raw.githubusercontent.com/mubinzz/Muhammod-Mubin/main/projects/ms3.jpeg" width="32%" alt="photo">
</p>

## Features
- 3× VL53L0X ToF sensors (left / front / right) with XSHUT address assignment
- Left-hand wall-following navigation, one cell at a time
- Gyro-only turn exit with `TURN_TRIM` fine tuning for accurate 90° turns
- Wheel encoders for cell-distance tracking (44 mm wheels)
- Startup wall scan: averages 20 readings and shows L/F/R on the OLED before the first move
- OLED menu: Run, Sensor view, PID tuning, Settings, Gear test; settings saved in EEPROM

## Hardware
| Part | Details |
|---|---|
| Controller | ESP32 |
| Sensors | 3× VL53L0X ToF, MPU6050 IMU, 2× wheel encoders |
| Motor driver | TB6612-style dual H-bridge (PWMA/PWMB, AIN/BIN) |
| UI | SSD1306 OLED, 2 buttons, buzzer |

## Repository layout
| File | Purpose |
|---|---|
| `micromouse_maze_solver.ino` | Complete firmware: sensors, motion control, navigation and menu |

## Build & upload
1. Open the `.ino` file in the Arduino IDE (or PlatformIO).
2. Install the board package for your controller and these libraries: **VL53L0X (Pololu)**, **MPU6050**, **Adafruit SSD1306 / GFX**.
3. Check the pin definitions at the top of the sketch against your wiring.
4. Select the board and port, then upload.

---
Built by [Muhammod Mubin](https://github.com/mubinzz) · Mechatronics Engineering, KUET
