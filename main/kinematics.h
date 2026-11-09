#pragma once
#include <stdint.h>
#include <stdbool.h>

void kinematics_init(void);
bool kinematics_solve(float tilt_x_deg, float tilt_y_deg, float z_offset_mm, float *th1, float *th2, float *th3);

