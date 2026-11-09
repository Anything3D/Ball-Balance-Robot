# Hardware Pinout & Wiring Guide

This document details the complete electrical pinout, power distribution, and stepper driver configuration for the **ESP32-P4 Autonomous 3-RPS Ball Balance Robot** built around the **Waveshare ESP32-P4-NANO** development board, an **OV5647 MIPI-CSI camera**, and **3× TMC2209 silent stepper drivers**.

---

## 1. Waveshare ESP32-P4-NANO GPIO Mapping

```text
                       Waveshare ESP32-P4-NANO
                    +---------------------------+
              3.3V  | 1 (3V3)           (5V)  2 |  5V Power Input
    (Reserved Cam)  | 3 (GPIO7)        (5V)   4 |
    (Reserved Cam)  | 5 (GPIO8)        (GND)  6 |  Common Ground
           [EN Pin] | 7 (GPIO3)     (GPIO20)  8 |  [UART TX -> 1kΩ -> PDN_UART]
          [M1 STEP] | 9 (GPIO4)        (GND) 10 |
           [M1 DIR] | 11 (GPIO5)    (GPIO21) 12 |  [UART RX <- PDN_UART]
          [M2 STEP] | 13 (GPIO32)      (GND) 14 |
           [M2 DIR] | 15 (GPIO33)   (GPIO23) 16 |  [M3 STEP]
              3.3V  | 17 (3V3)      (GPIO24) 18 |  [M3 DIR]
          [M1 DIAG] | 19 (GPIO25)      (GND) 20 |
          [M2 DIAG] | 21 (GPIO26)   (GPIO27) 22 |  [M3 DIAG]
                    | ...                   ... |
                    +---------------------------+
```

### Complete GPIO Assignment Table

| Signal Function | ESP32-P4 GPIO | Physical Header Pin | Direction | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Shared Stepper Enable (`EN`)** | `GPIO 3` | Pin 7 | Output | Active-Low (`0` = Motors Enabled, `1` = Freewheel) |
| **TMC2209 UART TX** | `GPIO 20` | Pin 8 | Output | Connect via `1 kΩ` resistor to shared `PDN_UART` bus |
| **TMC2209 UART RX** | `GPIO 21` | Pin 12 | Input | Connect directly to shared `PDN_UART` bus |
| **Motor 1 `STEP`** (330° Bottom-Right) | `GPIO 4` | Pin 9 | Output | Hardware/High-speed step pulse |
| **Motor 1 `DIR`** (330° Bottom-Right) | `GPIO 5` | Pin 11 | Output | Direction control |
| **Motor 1 `DIAG`** (StallGuard) | `GPIO 25` | Pin 19 | Input | Optional StallGuard4 diagnostic output |
| **Motor 2 `STEP`** (210° Bottom-Left) | `GPIO 32` | Pin 13 | Output | Hardware/High-speed step pulse |
| **Motor 2 `DIR`** (210° Bottom-Left) | `GPIO 33` | Pin 15 | Output | Direction control |
| **Motor 2 `DIAG`** (StallGuard) | `GPIO 26` | Pin 21 | Input | Optional StallGuard4 diagnostic output |
| **Motor 3 `STEP`** (90° Top/Rear) | `GPIO 23` | Pin 16 | Output | Hardware/High-speed step pulse |
| **Motor 3 `DIR`** (90° Top/Rear) | `GPIO 24` | Pin 18 | Output | Direction control |
| **Motor 3 `DIAG`** (StallGuard) | `GPIO 27` | Pin 22 | Input | Optional StallGuard4 diagnostic output |
| **Camera SCCB `SDA`** | `GPIO 7` | Pin 3 / CSI FPC | I2C | **Reserved** for MIPI-CSI OV5647 camera — do not use |
| **Camera SCCB `SCL`** | `GPIO 8` | Pin 5 / CSI FPC | I2C | **Reserved** for MIPI-CSI OV5647 camera — do not use |

> [!IMPORTANT]
> **Avoid Strapping & SDIO Pins**:
> - `GPIO 7` and `GPIO 8` are used internally by the MIPI-CSI camera I2C bus.
> - `GPIO 14`–`GPIO 19` are used by the onboard SDIO link between the ESP32-P4 and the ESP32-C6 Wi-Fi co-processor.
> - `GPIO 34`–`GPIO 38` are boot strapping pins and should not be pulled externally during reset.

---

## 2. Single-Wire TMC2209 UART Bus & Addressing

All three **TMC2209** drivers share a single half-duplex UART line (`PDN_UART`) running at `115200 baud`:

```mermaid
flowchart LR
    TX["ESP32-P4 GPIO 20 (TX)"] -->|1 kΩ Resistor| BUS(("Shared PDN_UART Node"))
    RX["ESP32-P4 GPIO 21 (RX)"] --- BUS
    BUS --- M1["TMC2209 #1 PDN_UART (Addr 0)"]
    BUS --- M2["TMC2209 #2 PDN_UART (Addr 1)"]
    BUS --- M3["TMC2209 #3 PDN_UART (Addr 2)"]
```

### TMC2209 Hardware Address Configuration (`MS1` / `MS2` Jumpers)

Because all 3 drivers share the same UART wire, each driver **must** have a unique hardware slave address configured via its `MS1` and `MS2` pins:

| Motor | Platform Position | Base Angle | UART Address | `MS1` Pin | `MS2` Pin |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Motor 1 (`M1`)** | Front / Bottom-Right | `330°` | `0` | `GND` (`0`) | `GND` (`0`) |
| **Motor 2 (`M2`)** | Front / Bottom-Left | `210°` | `1` | `3.3V` (`1`) | `GND` (`0`) |
| **Motor 3 (`M3`)** | Rear / Top | `90°` | `2` | `GND` (`0`) | `3.3V` (`1`) |

> [!TIP]
> Most TMC2209 breakout modules include internal pull-down resistors (`GND`) on `MS1` and `MS2`. Leaving both jumpers open selects Address `0`. Placing a jumper to `VIO` (`3.3V`) on `MS1` selects Address `1`, and placing a jumper to `VIO` (`3.3V`) on `MS2` selects Address `2`.

---

## 3. Power Supply & Protection Guidelines

1. **Motor Power (`VM`)**:
   - Supply `12V–24V DC` (minimum `3A–5A` rated power supply) to the `VM` and `GND` pins of each TMC2209 driver.
   - Place a **`100 µF` (25V or 35V) electrolytic decoupling capacitor** directly across `VM` and `GND` at each TMC2209 socket to absorb back-EMF voltage spikes during high-acceleration step reversals.
2. **Logic Power (`VIO`)**:
   - Connect `VIO` on all three TMC2209 drivers to the **`3.3V`** rail of the ESP32-P4-NANO (**never 5V**, as ESP32-P4 GPIOs are 3.3V logic).
   - Ensure the ESP32-P4 `GND` and the `12V/24V` motor supply `GND` share a common ground reference.
3. **Power-Up Sequence**:
   - Never connect or disconnect NEMA 17 motor phase coils (`A1, A2, B1, B2`) while `12V/24V` power is energized, as doing so will immediately destroy the TMC2209 H-bridge FETs.
   - Always connect a common ground before applying power.

---

## 4. Camera Setup (OV5647 MIPI-CSI)

- **Sensor**: OV5647 connected to the 22-pin / 15-pin MIPI-CSI FPC connector on the Waveshare ESP32-P4-NANO.
- **Mounting Position**: Overhead looking straight down at the center of the balancing platform (`~250–320 mm` above the top plate so the entire circular/square platform fits comfortably inside the `320×240` processed field of view).
- **Orientation Alignment**:
  - Camera image `+X` (right in camera frame) corresponds to `0°` on the platform.
  - Camera image `-Y` (up/top in camera frame) corresponds to `90°` (**Motor 3** at the top/rear of the image).
  - **Motor 1** (`330°`) sits at the bottom-right of the camera image; **Motor 2** (`210°`) sits at the bottom-left.
  - If your camera is rotated differently, use the **Camera Angle Offset** slider (`-180°` to `+180°`) and **Invert X / Invert Y** toggles in the Web UI, which automatically rotate the vision-to-platform coordinate frame in real time and save to NVS.
