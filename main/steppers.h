#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t step_pin;
    uint8_t dir_pin;
    uint8_t diag_pin;
    uint8_t addr;

    long  position;
    long  target_position;
    float target_velocity;   // if non-zero: velocity mode (steps/sec). overrides position mode.
    float current_speed;
    float _current_velocity;
} stepper_t;

extern stepper_t motors[3];

void steppers_init(void);
void steppers_enable(void);
void steppers_disable(void);
void steppers_emergency_stop(void);
bool steppers_is_enabled(void);
void steppers_enable_and_standup(float multiplier);
void steppers_set_targets(float tilt_x, float tilt_y, float z_offset, float multiplier);
void steppers_set_motion_command(const char *state, const char *mode, float tx, float ty, float z, float mult);
void steppers_set_path_params(float dia_mm, float tilt_deg, float speed_rads);
void steppers_set_trims(int32_t m1, int32_t m2, int32_t m3, float tx, float ty);
void steppers_get_trims(int32_t *m1, int32_t *m2, int32_t *m3, float *tx, float *ty);
void steppers_save_trims(void);
void steppers_load_trims(void);
void steppers_tick(float dt);
void steppers_home_all(void);
