# Build, Flash, Calibration & Usage Guide

This guide walks you through building the ESP-IDF firmware, configuring Wi-Fi safely without committing secrets, flashing the **Waveshare ESP32-P4-NANO**, and calibrating the robot for its first autonomous balance.

---

## 1. Prerequisites

1. **ESP-IDF v5.4+ (with ESP32-P4 support)**:
   - Install [ESP-IDF v5.4 or newer](https://docs.espressif.com/projects/esp-idf/en/latest/esp32p4/get-started/index.html).
   - Open the **ESP-IDF PowerShell / Command Prompt** (or VS Code ESP-IDF extension terminal).
2. **Hardware Requirements**:
   - Waveshare ESP32-P4-NANO board (with onboard ESP32-C6 Wi-Fi 6 module).
   - OV5647 MIPI-CSI camera connected to the CSI port.
   - 12V–24V DC power supply connected to the 3× TMC2209 stepper drivers.
   - Standard 40 mm orange table-tennis ball.

---

## 2. Configuring Wi-Fi Credentials Safely

To keep your Wi-Fi credentials out of Git history, you have two clean options:

### Option A: Local Untracked Header (`main/config_local.h`) — *Recommended*
Create a file named `main/config_local.h` (which is automatically ignored by `.gitignore`):

```c
#pragma once
#define WIFI_SSID "MyHomeNetwork"
#define WIFI_PASSWORD "MySecretPassword"
```

### Option B: Via `idf.py menuconfig`
Run:
```bash
idf.py menuconfig
```
Navigate to **`Example Connection Configuration`** → set **`WiFi SSID`** and **`WiFi Password`**, then press `S` to save and `Q` to quit (`sdkconfig` is also ignored by `.gitignore`).

---

## 3. Building & Flashing the Firmware

From the root directory of this repository:

```bash
# 1. Set target to ESP32-P4 (only needed once on a fresh clone)
idf.py set-target esp32p4

# 2. Build the firmware
idf.py build

# 3. Flash and open serial monitor (replace COM5 / /dev/ttyACM0 with your port)
idf.py -p COM5 flash monitor
```

Once booted, look at the serial monitor output for the assigned IPv4 address:
```text
I (4820) esp_netif_handlers: example_netif_sta ip: 192.168.x.xxx, mask: 255.255.255.0, gw: 192.168.x.1
```
Open **`http://<ROBOT_IP_ADDRESS>/`** (or **`http://esp-web.local/`** via mDNS) in any desktop or mobile browser.

---

## 4. First-Time Calibration Walkthrough

### Step 1: Mechanical Bottom-Stop Homing (`Stand Up` / `Set Home`)
Because stepper motors are open-loop on power-up, the three crank arms must start from a known horizontal reference:
1. Click **`Stand Up (Auto Home)`** in the Web UI (or enable **Auto-Standup on Boot**).
2. The firmware drives all three crank arms down against their mechanical bottom stops (`-35°`), zeroes the step counters equally, and smoothly ramps all three arms up to the horizontal `0°` home posture.
3. If one motor arm sits slightly higher or lower due to mechanical horn tolerances, adjust the **`M1 Trim`**, **`M2 Trim`**, and **`M3 Trim`** sliders (`±15°`) while viewing the platform with a bubble level, then click **`Save Calibration`**.

### Step 2: Platform Boundary Alignment
1. Look at the live camera stream in the Web UI.
2. Adjust **`Plate Center X`**, **`Plate Center Y`**, and **`Plate Radius (px)`** (or switch to **Square Plate Mode** and drag the 4 corner markers) so the green boundary overlay aligns with the inner rim of your balancing plate.
3. Verify that the **M1 (330°)**, **M2 (210°)**, and **M3 (90°)** labels on the overlay match the physical positions of your three motors in the camera view. If rotated, adjust **`Camera Angle Offset`**.

### Step 3: HSV Ball Color Tuning
1. Place the orange table-tennis ball on the plate.
2. Click **`Auto-Tune Ball Color`** while the ball is near the center of the plate, or fine-tune the **`H Min/Max`**, **`S Min/Max`**, and **`V Min/Max`** sliders until the green crosshair locks tightly onto the center of the ball with no false triggers on background reflections.
3. Click **`Save Calibration`** to store your settings permanently in NVS flash.

---

## 5. Operating Modes & Autonomous Tricks

### Manual Target & Click-to-Move
- In **Center Hold** mode, click anywhere inside the plate on the live camera feed to command the robot to balance the ball at that exact $(x, y)$ coordinate.
- Double-click (or click **`Center Target`**) to return the target to `(0, 0)`.

### Autonomous Trick Modes
Select any of the built-in continuous trajectory patterns from the **Autonomous Tricks** panel:
- **Center**: Locks the ball dead-center at `(0, 0)` with sub-millimeter steady-state precision.
- **Circle**: Smoothly orbits the ball around a `36 mm` radius circle using centripetal tilt feedforward.
- **Square / Triangle / Star**: Guides the ball along polygon and 5-point star paths with smooth cosine corner deceleration.
- **Figure-8**: Tracks a continuous Lissajous lemniscate curve across the center of the plate.
- **Spiral**: Continuously expands and contracts the orbital radius between `8 mm` and `42 mm`.

### Smart Auto-Level & Online Learning
- **Smart Auto-Level (`Start Auto-Level`)**: Uses the ball itself as a high-sensitivity 2-axis spirit level! Keep the ball on the plate while Auto-Level adjusts the motor trims until the ball naturally settles at `(0, 0)` with `0°` PID command, then automatically saves the result to NVS.
- **Online Spatial Learning (`ML Learning` Toggle)**: Keeps the 9-sector spatial gravity & mistake learner active during normal operation to automatically compensate for floor tilt or local surface unevenness. Click **`Reset ML`** if you move the robot to a different table and want to re-learn from scratch.

---

## 6. Wireless Wi-Fi OTA Firmware Updates

After the initial USB flash (which installs the `ota_0` / `ota_1` dual-partition table and rollback-enabled bootloader), you never need USB access again:

1. **Build the new firmware**:
   ```bash
   idf.py build
   ```
2. **Flash over Wi-Fi** (choose either method):
   - **Web Dashboard**: Navigate to **Setup → Wi-Fi OTA Firmware Update**, select `build/simple_video_server.bin`, and click **Upload & Flash OTA**.
   - **Command Line**:
     ```bash
     python ota_flash.py <ROBOT_IP_ADDRESS> build/simple_video_server.bin
     ```
3. **Automatic Safety**:
   - Stepper motors are automatically parked and disabled before flash writes begin.
   - Firmware streams in `1024`-byte chunks over HTTP (`/api/ota/begin`, `/api/ota/chunk`, `/api/ota/end`) so it works reliably across the ESP32-C6 SDIO Wi-Fi bridge.
   - On reboot, `esp_ota_mark_app_valid_cancel_rollback()` confirms the new partition is healthy; otherwise the bootloader rolls back to the previous working firmware.
