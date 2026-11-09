#pragma once
#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float output_limit;
    float integral_limit;
    bool enabled;
    float last_error;
    float _integral;
    float _prev_error;
    float _prev_derivative;
} pid_ctrl_t;

void pid_init(pid_ctrl_t* pid, float p, float i, float d, float out_lim, float int_lim);
void pid_reset(pid_ctrl_t* pid);
float pid_compute(pid_ctrl_t* pid, float setpoint, float current, float dt);
