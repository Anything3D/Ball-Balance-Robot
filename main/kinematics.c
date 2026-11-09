// ============================================================
// kinematics.c  –  Rotary Stewart Platform IK
// 
// Robot dimensions (USER-CONFIRMED):
//   Platform attachment radius  Rp = 110 mm  (220mm dia)
//   Crank arm length            Lc = 157.5 mm (6.20 in * 25.4)
//   Push rod length             Lr = 114.3 mm (4.50 in * 25.4)
//   Base pivot radius           Rb = 181.0 mm (7.125 in * 25.4)
//
// Each motor sits at 0°, 120°, 240°.
// The platform attachment points are at the SAME angles (simplified,
// assumes the platform arm offset is already baked into Rp).
//
// IK Steps:
//  1. From desired tilt (tx_deg, ty_deg) and z_offset build the 3D
//     position of each platform attachment point.
//  2. The vertical component of that displacement is the required
//     HEIGHT CHANGE at that arm.
//  3. Convert height change -> crank rotation angle via asin(h/Lc).
//  4. Return the three motor angles in degrees (relative to flat=0).
// ============================================================
#include "kinematics.h"
#include <math.h>
#include <stdio.h>
#include <stdbool.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---- Robot geometry (millimeters) ----
#define RP   110.0f   // Platform attachment radius
#define LC   157.5f   // Crank arm length
// Maximum safe height delta: leave 10% margin
#define MAX_H_DELTA (LC * 0.90f)  // ~142mm

// Motor attachment angles on base (degrees): Motor 0 is at 330° (BR), Motor 1 is at 210° (BL), Motor 2 is at 90° (Top).
static const float BASE_ANGLE_DEG[3] = {330.0f, 210.0f, 90.0f};

bool kinematics_solve(float tilt_x_deg, float tilt_y_deg, float z_offset_mm,
                      float *th1, float *th2, float *th3) {
    // Clamp tilts: up to 5.5° allows strong acceleration to pull ball from edges/corners
    if (tilt_x_deg >  5.5f) tilt_x_deg =  5.5f;
    if (tilt_x_deg < -5.5f) tilt_x_deg = -5.5f;
    if (tilt_y_deg >  5.5f) tilt_y_deg =  5.5f;
    if (tilt_y_deg < -5.5f) tilt_y_deg = -5.5f;

    float tx = tilt_x_deg * (float)M_PI / 180.0f;
    float ty = tilt_y_deg * (float)M_PI / 180.0f;

    float angles_out[3];

    for (int i = 0; i < 3; i++) {
        float theta = BASE_ANGLE_DEG[i] * (float)M_PI / 180.0f;

        float ax = RP * cosf(theta);
        float ay = RP * sinf(theta);

        // Height of this point on a platform tilted towards (tx, ty):
        // Tilts down towards the joystick direction so the ball rolls towards it
        float h = -(ax * sinf(tx) + ay * sinf(ty)) + z_offset_mm;

        // Clamp to physical reach of crank arm
        if (h >  MAX_H_DELTA) h =  MAX_H_DELTA;
        if (h < -MAX_H_DELTA) h = -MAX_H_DELTA;

        // Crank rotation angle:  sin(motor_angle) = h / Lc
        float ratio = h / LC;
        // Safety: clamp ratio to [-1,1] to avoid NaN from asinf
        if (ratio >  1.0f) ratio =  1.0f;
        if (ratio < -1.0f) ratio = -1.0f;

        angles_out[i] = asinf(ratio) * 180.0f / (float)M_PI; // degrees
    }

    *th1 = angles_out[0];
    *th2 = angles_out[1];
    *th3 = angles_out[2];
    return true;  // This simplified IK always has a solution within clamp limits
}
