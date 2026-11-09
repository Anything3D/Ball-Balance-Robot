#include "pid.h"

void pid_init(pid_ctrl_t* pid, float p, float i, float d, float out_lim, float int_lim) {
    pid->kp = p; pid->ki = i; pid->kd = d;
    pid->output_limit = out_lim;
    pid->integral_limit = int_lim;
    pid->enabled = true;
    pid_reset(pid);
}

void pid_reset(pid_ctrl_t* pid) {
    pid->_integral = 0.0f;
    pid->_prev_error = 0.0f;
    pid->_prev_derivative = 0.0f;
    pid->last_error = 0.0f;
}

float pid_compute(pid_ctrl_t* pid, float setpoint, float current, float dt) {
    if (!pid->enabled || dt <= 0.0f) return 0.0f;
    
    float error = setpoint - current;
    pid->last_error = error;
    
    pid->_integral += error * dt;
    if (pid->_integral > pid->integral_limit) pid->_integral = pid->integral_limit;
    else if (pid->_integral < -pid->integral_limit) pid->_integral = -pid->integral_limit;
    
    float derivative = (error - pid->_prev_error) / dt;
    derivative = pid->_prev_derivative + 0.5f * (derivative - pid->_prev_derivative);
    
    pid->_prev_error = error;
    pid->_prev_derivative = derivative;
    
    float output = (pid->kp * error) + (pid->ki * pid->_integral) + (pid->kd * derivative);
    
    if (output > pid->output_limit) output = pid->output_limit;
    else if (output < -pid->output_limit) output = -pid->output_limit;
    
    return output;
}
