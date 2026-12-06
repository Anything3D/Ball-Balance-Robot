# Autonomous 3-RPS Ball Balance Robot (ESP32-P4 + MIPI-CSI Vision + Online Spatial Learning)

![ESP-IDF v5.4+](https://img.shields.io/badge/ESP--IDF-v5.4%2B-red)
![MCU](https://img.shields.io/badge/MCU-ESP32--P4%20Dual--Core%20400MHz-blue)
![Vision](https://img.shields.io/badge/Camera-OV5647%20MIPI--CSI%2050Hz-green)
![Drivers](https://img.shields.io/badge/Steppers-3x%20TMC2209%20UART-orange)
![License](https://img.shields.io/badge/License-MIT-brightgreen)

An open-source, high-speed **3-DOF Rotary Stewart Platform (3-RPS) Ball Balancing Robot** powered by the **Waveshare ESP32-P4-NANO** (400 MHz dual-core RISC-V + ESP32-C6 Wi-Fi 6 co-processor), an overhead **OV5647 MIPI-CSI camera** running real-time `50 Hz` computer vision, and **3× NEMA 17 stepper motors** driven by **TMC2209** silent stepper drivers over a shared single-wire UART bus.

Beyond classic PID stabilization, this firmware features a **steady-state α–β Kalman velocity filter**, **55 ms phase-lead latency prediction**, **static stiction breakaway compensation**, a **full-plate anti-overshoot integrator**, an online **9-sector (3×3 biquadratic) spatial gravity & mistake learner** persisted in NVS flash, and **continuous parametric trajectory tricks** (*Circle, Rounded Square, Triangle, 5-Point Star, Figure-8, and Breathing Spiral*).

<p align="center">
  <img src="docs/images/live_verified_center.jpg" alt="Live Overhead Camera View Balancing at Center" width="520"/>
</p>

---

## ✨ Key Features

- **50 Hz Hardware-Accelerated MIPI-CSI Vision**:
  - Captures low-latency frames from an overhead **OV5647** sensor via the ESP32-P4 MIPI-CSI + ISP pipeline while simultaneously streaming live hardware-encoded MJPEG video to the browser UI.
  - Sub-pixel HSV ball segmentation with configurable circular or 4-corner polygon plate masking and automatic overhead LED glare rejection.
- **Zero-Lag State Estimation & Non-Linear Control**:
  - **2-State α–β Kalman Filter**: Computes smooth ball position $(x, y)$ and velocity $(v_x, v_y)$ without finite-difference quantization spikes.
  - **55 ms Phase-Lead Compensation**: Predicts ball trajectory ahead of camera/stepper transport delay.
  - **Static Stiction Breakaway Boost**: Automatically applies a smooth radial breakaway tilt (`≤ 0.55°`) when the ball stalls off-target due to surface rolling friction, fading out immediately once the ball starts rolling.
  - **Full-Plate Anti-Overshoot Integrator**: Eliminates steady-state offset anywhere on the plate (`r < 95 mm`) with `6×` fast zero-crossing bleed so windup never causes overshoot.
- **Autonomous 9-Sector Spatial Level & Mistake Learning**:
  - Continuously maps residual gravity drift (`level_trim_m[3][3][3]`) and high-speed outward roll-offs (`mistake_trim_m[3][3][3]`) across a **3×3 bilinear spatial grid** of the platform.
  - Automatically saves learned surface topology to non-volatile flash (`NVS`) every 60 seconds.
- **Continuous Parametric Trajectory Tricks (with Velocity & Acceleration Feedforward)**:
  - **Center Hold**, **Circle Orbit**, **Rounded Square**, **Equilateral Triangle**, **5-Point Star**, **Figure-8 (Lemniscate)**, and **Breathing Spiral**.
  - Includes **Adaptive Cross-Track Phase Pacing**: if the ball lags behind the moving target by more than `18 mm`, the trajectory clock automatically slows down and waits for the ball to catch up smoothly.
- **Full-Featured Real-Time Web Dashboard**:
  - Hosted directly on the ESP32-P4 (`/ball` UI + `/api/ball/stream` MJPEG + `/api/ball/state` telemetry).
  - Live interactive target clicking, PID tuning, HSV color auto-tuning, mechanical bottom-stop homing (`Stand Up`), Smart Auto-Leveling, and 9-sector ML heatmaps.

---

## 📦 Bill of Materials (BOM)

| Qty | Component | Specification / Notes |
| :-: | :--- | :--- |
| 1 | **Controller Board** | Waveshare **ESP32-P4-NANO** (400 MHz RISC-V + onboard ESP32-C6 Wi-Fi 6) |
| 1 | **Camera Module** | **OV5647** MIPI-CSI Camera (22-pin / 15-pin FPC cable, mounted overhead) |
| 3 | **Stepper Motors** | **NEMA 17** Bipolar Stepper Motors (`1.8°` step angle, `40–48 mm` body, ~`1.5 A`) |
| 3 | **Stepper Drivers** | **TMC2209** SilentStepStick modules (configured for UART mode & `16×` microstepping) |
| 1 | **Power Supply** | `12V` or `24V DC` (`≥ 5A`) switching power supply + `3× 100 µF` decoupling capacitors |
| 1 | **Resistor** | `1 kΩ` ¼W resistor (for single-wire TMC2209 `PDN_UART` TX-to-RX bridge) |
| 1 | **Mechanical Frame** | 3-RPS Rotary Stewart Platform (`250 mm` top plate, `3× 157.5 mm` crank arms, `3× 114.3 mm` pushrods with M3/M4 ball joints) |
| 1 | **Ball** | Standard `40 mm` orange table-tennis ball |

---

## 🔌 Hardware Pinout & Wiring Summary

All three TMC2209 drivers share an active-low enable pin (`GPIO 3`) and a single-wire UART bus (`GPIO 20` TX via `1 kΩ` resistor + `GPIO 21` RX).

| Function | ESP32-P4 GPIO | Header Pin | TMC2209 / Peripheral Connection |
| :--- | :---: | :---: | :--- |
| **Shared Stepper `EN`** | `GPIO 3` | Pin 7 | Connected to `EN` on all 3× TMC2209 (`0` = Enabled) |
| **TMC2209 `UART TX`** | `GPIO 20` | Pin 8 | Connect via **`1 kΩ` resistor** to shared `PDN_UART` bus |
| **TMC2209 `UART RX`** | `GPIO 21` | Pin 12 | Connect directly to shared `PDN_UART` bus |
| **Motor 1 (`330°` Bottom-Right)** | `GPIO 4` / `5` / `25` | Pins 9, 11, 19 | `STEP = 4`, `DIR = 5`, `DIAG = 25` (`MS1=0, MS2=0` → **Addr 0**) |
| **Motor 2 (`210°` Bottom-Left)** | `GPIO 32` / `33` / `26` | Pins 13, 15, 21 | `STEP = 32`, `DIR = 33`, `DIAG = 26` (`MS1=1, MS2=0` → **Addr 1**) |
| **Motor 3 (`90°` Top/Rear)** | `GPIO 23` / `24` / `27` | Pins 16, 18, 22 | `STEP = 23`, `DIR = 24`, `DIAG = 27` (`MS1=0, MS2=1` → **Addr 2**) |
| **Camera MIPI-CSI I2C** | `GPIO 7` / `8` | CSI Ribbon | `SDA = 7`, `SCL = 8` (Reserved for OV5647 camera) |

👉 **Full wiring diagrams, 40-pin header map, and TMC2209 jumper tables**: see [`docs/PINOUT_AND_WIRING_GUIDE.md`](docs/PINOUT_AND_WIRING_GUIDE.md).

---

## 📐 Mechanical & Kinematic Specifications

| Parameter | Value | Description |
| :--- | :---: | :--- |
| **Platform Diameter ($D_p$)** | `250.0 mm` | Circular balancing surface (`160 mm` square mode also supported) |
| **Platform Joint Radius ($R_p$)** | `110.0 mm` | Center-to-upper ball joint radius (`220 mm` PCD) |
| **Base Motor Shaft Radius ($R_b$)** | `181.0 mm` | Center-to-motor shaft axis radius (`7.125 in`) |
| **Lower Crank Arm Length ($L_1$)** | `157.5 mm` | Motor shaft to elbow ball joint (`6.20 in`) |
| **Upper Pushrod Length ($L_2$)** | `114.3 mm` | Elbow ball joint to top plate ball joint (`4.50 in`) |
| **Motor Azimuth Angles** | `330°, 210°, 90°` | `M1` (Bottom-Right), `M2` (Bottom-Left), `M3` (Top/Rear) |
| **Angular Resolution** | `8.8889 steps/deg` | `200 steps/rev × 16 microsteps = 3200 steps/rev` |

👉 **Complete 3-RPS inverse kinematics equations and geometry**: see [`docs/MECHANICAL_AND_KINEMATICS.md`](docs/MECHANICAL_AND_KINEMATICS.md).

---

## 🚀 Quick-Start: Build & Flash Instructions

### 1. Clone the Repository
```bash
git clone https://github.com/YOUR_USERNAME/Ball-Balance-Robot.git
cd "Ball-Balance-Robot"
```

### 2. Configure Your Wi-Fi Credentials (Never Committed to Git)
Create a local untracked file `main/config_local.h` (already listed in `.gitignore`):
```c
#pragma once
#define WIFI_SSID "Your_WiFi_SSID"
#define WIFI_PASSWORD "Your_WiFi_Password"
```
*(Alternatively, run `idf.py menuconfig` → **`Example Connection Configuration`** → set **`WiFi SSID`** and **`WiFi Password`**).*

### 3. Build and Flash with ESP-IDF (`v5.4+`)
```bash
idf.py set-target esp32p4
idf.py build
idf.py -p COM5 flash monitor
```

### 4. Open the Web Control Dashboard
Check the serial monitor for the assigned IP address and open your browser to:
- **Ball Balance Control Dashboard**: `http://<ROBOT_IP_ADDRESS>/ball` (or `http://esp-web.local/ball`)
- **Live Annotated MJPEG Stream**: `http://<ROBOT_IP_ADDRESS>/api/ball/stream`
- **Live JSON Telemetry**: `http://<ROBOT_IP_ADDRESS>/api/ball/state`

### 5. Wireless Wi-Fi OTA Updates (No USB Cable Required)
Once flashed once over USB with the dual-OTA partition table (`ota_0` / `ota_1`), you can seal the robot enclosure and push all future firmware updates wirelessly over Wi-Fi:
- **Web UI**: Open **Setup → Wi-Fi OTA Firmware Update**, select `build/simple_video_server.bin`, and click **Upload & Flash OTA**.
- **CLI (`ota_flash.py`)**:
  ```bash
  python ota_flash.py <ROBOT_IP_ADDRESS> build/simple_video_server.bin
  ```
- **Rollback Protection**: Built with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`; if a new firmware fails to boot or start the HTTP server, the bootloader automatically reverts to the previous working partition.

👉 **Step-by-step calibration & operating instructions**: see [`docs/CALIBRATION_AND_USAGE_GUIDE.md`](docs/CALIBRATION_AND_USAGE_GUIDE.md).

---

## 📚 Documentation Index

- **[`docs/PINOUT_AND_WIRING_GUIDE.md`](docs/PINOUT_AND_WIRING_GUIDE.md)** — ESP32-P4-NANO GPIO mapping, TMC2209 single-wire UART bus, `MS1/MS2` address jumpers, and power supply safety.
- **[`docs/MECHANICAL_AND_KINEMATICS.md`](docs/MECHANICAL_AND_KINEMATICS.md)** — 3-RPS Stewart platform geometry, actuator layout, and closed-form inverse kinematics derivation.
- **[`docs/CONTROL_AND_ML_ARCHITECTURE.md`](docs/CONTROL_AND_ML_ARCHITECTURE.md)** — 50 Hz HSV vision pipeline, α–β Kalman velocity estimator, phase-lead PD + stiction boost, 9-sector spatial level/mistake learner, and continuous parametric trick trajectories.
- **[`docs/CALIBRATION_AND_USAGE_GUIDE.md`](docs/CALIBRATION_AND_USAGE_GUIDE.md)** — Wi-Fi setup, ESP-IDF build commands, mechanical homing, HSV auto-tuning, Smart Auto-Leveling, and autonomous tricks.

---

## 🗂️ Repository Structure

```text
├── CMakeLists.txt                  # Top-level ESP-IDF project build file
├── partitions.csv                  # Custom flash partition table (16 MB Flash)
├── sdkconfig.defaults              # Common default Kconfig settings
├── sdkconfig.defaults.esp32p4      # ESP32-P4 target, OV5647 MIPI-CSI, PSRAM & Wi-Fi defaults
├── main/
│   ├── config.h                    # Hardware pinout, geometry & sanitized Wi-Fi placeholders
│   ├── robot_logic.c / .h          # 50 Hz vision, Kalman filter, PD+I control, 9-sector ML & trick trajectories
│   ├── kinematics.c / .h           # Closed-form 3-RPS rotary Stewart platform inverse kinematics
│   ├── steppers.c / .h             # 1000 Hz step generator, velocity slew limiter & TMC2209 UART driver
│   ├── vision_math.c / .h          # Fast RGB565-to-HSV conversion & pixel/mm coordinate transforms
│   ├── pid.c / .h                  # Base PID data structures & helpers
│   ├── webpage.html / webpage.h    # Embedded interactive Web UI dashboard (/ball)
│   └── simple_video_server_example.c # MIPI-CSI video pipeline, HTTP server & REST API endpoints
├── components/
│   └── example_video_common/       # MIPI-CSI OV5647 camera initialization & hardware JPEG encoder
├── frontend/                       # Web video server static assets
└── docs/                           # Hardware, kinematics, control theory & calibration guides
```

---

## 📄 License

This project is released under the **MIT License**. See [`LICENSE`](LICENSE) for details.
