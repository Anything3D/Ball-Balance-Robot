#ifndef CONFIG_H
#define CONFIG_H

// ============================================================================
// Wi-Fi Credentials Configuration
// ============================================================================
// Option 1: Configure via `idf.py menuconfig` -> "Example Connection Configuration"
// Option 2: Create an untracked `main/config_local.h` defining WIFI_SSID and WIFI_PASSWORD
// Option 3: Edit the placeholders below before building (do not commit real credentials)
#if __has_include("config_local.h")
#include "config_local.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID "YOUR_WIFI_SSID"
#endif

#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#endif

// ============================================================================
// TMC2209 Stepper Driver Pins (3-Motor 120-Degree Rotary Stewart Platform)
// ============================================================================
#define PIN_EN 3 // Shared Enable Pin (Active Low: 0 = Enabled, 1 = Disabled)

// Shared UART Bus for TMC2209 (Single-wire UART with 1k resistor)
#define UART_PORT_NUM UART_NUM_1
#define PIN_UART_TX 20
#define PIN_UART_RX 21

// Motor 1 (Address 0: MS1=0, MS2=0 — 330 deg Bottom-Right)
#define PIN_M1_STEP 4
#define PIN_M1_DIR 5
#define PIN_M1_DIAG 25

// Motor 2 (Address 1: MS1=1, MS2=0 — 210 deg Bottom-Left)
#define PIN_M2_STEP 32
#define PIN_M2_DIR 33
#define PIN_M2_DIAG 26

// Motor 3 (Address 2: MS1=0, MS2=1 — 90 deg Top/Rear)
#define PIN_M3_STEP 23
#define PIN_M3_DIR 24
#define PIN_M3_DIAG 27

// ============================================================================
// Stepper Motor & Mechanical Specifications
// ============================================================================
#define MOTOR_STEPS_PER_REV 200
#define MICROSTEPS 16
#define TOTAL_STEPS_PER_REV (MOTOR_STEPS_PER_REV * MICROSTEPS) // 3200 steps/rev
#define STEPS_PER_DEGREE ((float)TOTAL_STEPS_PER_REV / 360.0f) // ~8.8889 steps/deg

// Platform Geometry (in mm)
#define PLATFORM_RADIUS 110.0f // Distance from center to ball joint on top plate (220mm PCD)
#define BASE_RADIUS 181.0f     // Distance from center to motor shaft (7.125 inches)
#define LINK_1_LENGTH 157.5f   // Crank arm length L_c (6.20 inches)
#define LINK_2_LENGTH 114.3f   // Pushrod length L_r (4.50 inches)

#define MAX_TILT_ANGLE 15.0f   // Maximum allowed plate tilt in degrees

// ============================================================================
// PID & Control Loop Settings
// ============================================================================
#define CONTROL_LOOP_HZ 100
#define CONTROL_LOOP_DT (1.0f / CONTROL_LOOP_HZ)

#define DEFAULT_KP 0.15f
#define DEFAULT_KI 0.01f
#define DEFAULT_KD 0.08f

// ============================================================================
// Camera & Vision Settings (OV5647 MIPI-CSI on Waveshare ESP32-P4-NANO)
// ============================================================================
#define CAM_I2C_SDA 7
#define CAM_I2C_SCL 8
#define CAM_WIDTH 320
#define CAM_HEIGHT 240

// Default HSV Thresholds for Orange Table-Tennis Ball (40 mm)
#define DEFAULT_H_MIN 5
#define DEFAULT_H_MAX 25
#define DEFAULT_S_MIN 120
#define DEFAULT_S_MAX 255
#define DEFAULT_V_MIN 100
#define DEFAULT_V_MAX 255

#endif // CONFIG_H
