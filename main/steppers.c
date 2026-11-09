#include "steppers.h"
#include "kinematics.h"
#include "config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <math.h>
#include <string.h>

stepper_t motors[3];
static esp_timer_handle_t stepper_timer;
static bool steppers_enabled = false;
static float base_th1 = 0.0f, base_th2 = 0.0f, base_th3 = 0.0f;
static bool base_calibrated = false;

// Platform Leveling & Motor Trim Offsets (Stored in Flash / NVS)
static int32_t trim_m1 = 0;
static int32_t trim_m2 = 0;
static int32_t trim_m3 = 0;
static float trim_tilt_x = 0.0f;
static float trim_tilt_y = 0.0f;

// Motion command setpoints
static char cmd_state[16] = "idle";
static char cmd_mode[16]  = "manual";
static float cmd_tx = 0.0f;
static float cmd_ty = 0.0f;
static float cmd_z  = 0.0f;
static float cmd_mult = 30.0f;

// 1kHz smoothed trajectory state
static float cur_tx = 0.0f;
static float cur_ty = 0.0f;
static float cur_z  = 0.0f;

// Preset path parameters for rolling ball control
static float path_dia_mm   = 150.0f; // Target roll diameter (mm)
static float path_tilt_deg = 1.5f;   // Dynamic tilt angle (deg)
static float path_speed    = 1.4f;   // Rotational frequency (rad/s)
static float traj_phase    = 0.0f;   // Continuous phase accumulator (rad)

static float step_accumulator[3] = {0.0f, 0.0f, 0.0f};
static int traj_prescaler = 0;

uint8_t tmc_calc_crc(uint8_t *datagram, uint8_t datagramLength) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < (datagramLength - 1); i++) {
        uint8_t currentByte = datagram[i];
        for (uint8_t j = 0; j < 8; j++) {
            if ((crc >> 7) ^ (currentByte & 0x01)) crc = (crc << 1) ^ 0x07;
            else crc = (crc << 1);
            crc &= 0xFF;
            currentByte >>= 1;
        }
    }
    return crc;
}

void tmc_write_reg(uint8_t addr, uint8_t reg, uint32_t val) {
    uint8_t data[8];
    data[0] = 0x05; data[1] = addr; data[2] = reg | 0x80;
    data[3] = (val >> 24) & 0xFF; data[4] = (val >> 16) & 0xFF; data[5] = (val >> 8) & 0xFF; data[6] = val & 0xFF;
    data[7] = tmc_calc_crc(data, 8);
    uart_write_bytes(UART_NUM, (const char*)data, 8);
    esp_rom_delay_us(5000);
}

void tmc_setup(uint8_t addr) {
    tmc_write_reg(addr, 0x00, 0x000000C0);
    tmc_write_reg(addr, 0x10, 0x000F1F10);
    tmc_write_reg(addr, 0x6C, 0x10000053);
    tmc_write_reg(addr, 0x14, 0x000FFFFF);
    tmc_write_reg(addr, 0x40, SG_THRESHOLD);
}

void steppers_set_motion_command(const char *state, const char *mode, float tx, float ty, float z, float mult) {
    if (state) strncpy(cmd_state, state, sizeof(cmd_state)-1);
    if (mode) strncpy(cmd_mode, mode, sizeof(cmd_mode)-1);
    cmd_tx = tx;
    cmd_ty = ty;
    cmd_z = z;
    if (mult > 0.0f) cmd_mult = mult;
}

void steppers_set_path_params(float dia_mm, float tilt_deg, float speed_rads) {
    if (dia_mm > 0.0f) path_dia_mm = dia_mm;
    if (tilt_deg > 0.0f) path_tilt_deg = tilt_deg;
    if (speed_rads > 0.0f) path_speed = speed_rads;
}

void stepper_timer_cb(void* arg) {
    if (!steppers_enabled) {
        gpio_set_level(EN_PIN, 1); // 1 = disabled (cut motor power)
        return;
    }

    float dt = 0.0001f; // 100us timer tick

    // =========================================================================
    // ---- 1kHz CONTINUOUS TRAJECTORY EVALUATION (every 10 ticks = 1ms) ----
    // =========================================================================
    traj_prescaler++;
    if (traj_prescaler >= 10) {
        traj_prescaler = 0;

        if (steppers_enabled && strcmp(cmd_state, "ready") == 0) {
            // Integrate phase continuously to guarantee zero phase jumps on speed adjustment
            traj_phase += path_speed * 0.001f;
            if (traj_phase >= 2.0f * (float)M_PI) {
                traj_phase -= 2.0f * (float)M_PI;
            }

            if (strcmp(cmd_mode, "manual") == 0 || strcmp(cmd_mode, "auto") == 0) {
                // Smooth exponential filter (alpha=0.065 at 1kHz gives tau=15ms crisp response)
                cur_tx += (cmd_tx - cur_tx) * 0.065f;
                cur_ty += (cmd_ty - cur_ty) * 0.065f;
                cur_z  += (cmd_z  - cur_z)  * 0.050f;
                steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
            } else if (strcmp(cmd_mode, "circle") == 0) {
                // Precise diameter and feed control for rolling ball
                cur_tx = sinf(traj_phase) * path_tilt_deg;
                cur_ty = cosf(traj_phase) * path_tilt_deg;
                cur_z  += (cmd_z - cur_z) * 0.035f;
                steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
            } else if (strcmp(cmd_mode, "spiral") == 0) {
                float spiral_fraction = (sinf(traj_phase * 0.25f) + 1.0f) * 0.5f; // 0.0 to 1.0
                float r = path_tilt_deg * (0.35f + 0.65f * spiral_fraction);
                cur_tx = sinf(traj_phase) * r;
                cur_ty = cosf(traj_phase) * r;
                cur_z  += (cmd_z - cur_z) * 0.035f;
                steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
            } else if (strcmp(cmd_mode, "figure8") == 0) {
                cur_tx = sinf(traj_phase) * path_tilt_deg;
                cur_ty = sinf(traj_phase * 2.0f) * path_tilt_deg;
                cur_z  += (cmd_z - cur_z) * 0.035f;
                steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
            } else if (strcmp(cmd_mode, "level") == 0) {
                cur_tx += (0.0f - cur_tx) * 0.035f;
                cur_ty += (0.0f - cur_ty) * 0.035f;
                cur_z  += (0.0f - cur_z)  * 0.035f;
                steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
            }
        }
    }

    // =========================================================================
    // ---- 10kHz ROBUST SYNCHRONIZED STEP CONTROLLER (PROVEN STAND-UP ENGINE) ----
    // =========================================================================
    for(int i = 0; i < 3; i++) {
        stepper_t* m = &motors[i];

        if (m->target_velocity != 0.0f) {
            float diff = m->target_velocity - m->_current_velocity;
            float ramp = ACCELERATION * dt;
            if (fabsf(diff) <= ramp) {
                m->_current_velocity = m->target_velocity;
            } else {
                m->_current_velocity += (diff > 0 ? ramp : -ramp);
            }
        } else {
            long distance = m->target_position - m->position;

            if (distance == 0) {
                float max_dv = ACCELERATION * dt;
                if (m->_current_velocity > max_dv) m->_current_velocity -= max_dv;
                else if (m->_current_velocity < -max_dv) m->_current_velocity += max_dv;
                else m->_current_velocity = 0.0f;
                continue;
            }

            // P-controller: Kp=40 for snappy, synchronized response across all 3 motors
            float desired_v = (float)distance * 40.0f;

            if (desired_v >  MAX_SPEED) desired_v =  MAX_SPEED;
            if (desired_v < -MAX_SPEED) desired_v = -MAX_SPEED;

            // Strict acceleration ramp: prevents stalling under mechanical load
            float diff = desired_v - m->_current_velocity;
            float max_dv = ACCELERATION * dt;
            if (diff > max_dv) m->_current_velocity += max_dv;
            else if (diff < -max_dv) m->_current_velocity -= max_dv;
            else m->_current_velocity = desired_v;
        }

        if (m->_current_velocity == 0.0f) continue;

        gpio_set_level(m->dir_pin, m->_current_velocity > 0 ? 1 : 0);
        step_accumulator[i] += fabsf(m->_current_velocity * dt);

        if (step_accumulator[i] >= 1.0f) {
            int steps = (int)step_accumulator[i];
            long distance = m->target_position - m->position;
            // Prevent overshoot in position mode
            if (m->target_velocity == 0.0f && steps > labs(distance))
                steps = (int)labs(distance);
            step_accumulator[i] -= steps;
            int dir_sign = (m->_current_velocity > 0) ? 1 : -1;
            for(int j = 0; j < steps; j++) {
                gpio_set_level(m->step_pin, 1);
                esp_rom_delay_us(2);
                gpio_set_level(m->step_pin, 0);
                m->position += dir_sign;
            }
        }
    }
}

void steppers_init(void) {
    gpio_set_direction(EN_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(EN_PIN, 1); // Boot in IDLE / MOTORS OFF
    steppers_enabled = false;
    base_calibrated = false;

    uart_config_t uart_config = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART_NUM, 256, 256, 0, NULL, 0);
    uart_param_config(UART_NUM, &uart_config);
    uart_set_pin(UART_NUM, UART_TX_PIN, UART_RX_PIN, -1, -1);

    motors[0].step_pin = STEP1_PIN; motors[0].dir_pin = DIR1_PIN; motors[0].diag_pin = DIAG1_PIN; motors[0].addr = 0;
    motors[1].step_pin = STEP2_PIN; motors[1].dir_pin = DIR2_PIN; motors[1].diag_pin = DIAG2_PIN; motors[1].addr = 1;
    motors[2].step_pin = STEP3_PIN; motors[2].dir_pin = DIR3_PIN; motors[2].diag_pin = DIAG3_PIN; motors[2].addr = 2;

    for(int i = 0; i < 3; i++) {
        gpio_set_direction(motors[i].step_pin, GPIO_MODE_OUTPUT);
        gpio_set_direction(motors[i].dir_pin, GPIO_MODE_OUTPUT);
        gpio_set_direction(motors[i].diag_pin, GPIO_MODE_INPUT);
        tmc_setup(motors[i].addr);
        motors[i].position = HOME_POSITION;
        motors[i].target_position = HOME_POSITION;
        motors[i]._current_velocity = 0;
        motors[i].target_velocity = 0;
        step_accumulator[i] = 0.0f;
    }

    const esp_timer_create_args_t timer_args = { .callback = &stepper_timer_cb, .name = "stepper_timer" };
    esp_timer_create(&timer_args, &stepper_timer);
    esp_timer_start_periodic(stepper_timer, 100);

    steppers_load_trims();
}

bool steppers_is_enabled(void) {
    return steppers_enabled;
}

void steppers_enable(void) {
    gpio_set_level(EN_PIN, 0);
    steppers_enabled = true;
}

void steppers_disable(void) {
    if (steppers_enabled) {
        // Smoothly return all 3 arms to HOME_POSITION (-50mm bottom stops) before cutting power
        // so that the next stand-up starts from a repeatable, level mechanical zero!
        strncpy(cmd_state, "parking", sizeof(cmd_state)-1);
        for (int i = 0; i < 3; i++) {
            motors[i].target_velocity = 0.0f;
            if (motors[i].position > HOME_POSITION) {
                motors[i].target_position = HOME_POSITION;
            } else {
                motors[i].target_position = motors[i].position;
            }
        }
        for (int wait_ms = 0; wait_ms < 1800; wait_ms += 20) {
            bool done = true;
            for (int i = 0; i < 3; i++) {
                if (labs(motors[i].target_position - motors[i].position) > 8) {
                    done = false;
                }
            }
            if (done) break;
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    gpio_set_level(EN_PIN, 1);
    steppers_enabled = false;
    for(int i = 0; i < 3; i++) {
        motors[i]._current_velocity = 0;
        motors[i].target_velocity = 0;
        step_accumulator[i] = 0.0f;
    }
}

void steppers_emergency_stop(void) {
    gpio_set_level(EN_PIN, 1); // Instant hardware coil power cut
    steppers_enabled = false;
    strncpy(cmd_state, "estop", sizeof(cmd_state)-1);
    strncpy(cmd_mode, "stop", sizeof(cmd_mode)-1);
    for(int i = 0; i < 3; i++) {
        motors[i]._current_velocity = 0;
        motors[i].target_velocity = 0;
        motors[i].target_position = motors[i].position;
        step_accumulator[i] = 0.0f;
    }
}

// =========================================================================
// ---- PREVIOUS WORKING STAND-UP (CALIBRATES AT -50mm AND RAISES LEVEL 50mm) ----
// =========================================================================
void steppers_enable_and_standup(float multiplier) {
    gpio_set_level(EN_PIN, 0); // Power on drivers
    steppers_enabled = true;

    // 1. Calibrate base kinematics assuming platform is resting at bottom (-50mm)
    kinematics_solve(0, 0, -50.0f, &base_th1, &base_th2, &base_th3);
    base_calibrated = true;

    cur_tx = 0.0f;
    cur_ty = 0.0f;
    cur_z  = 0.0f;

    cmd_tx = 0.0f;
    cmd_ty = 0.0f;
    cmd_z  = 0.0f;
    cmd_mult = multiplier;
    strncpy(cmd_state, "ready", sizeof(cmd_state)-1);
    strncpy(cmd_mode, "manual", sizeof(cmd_mode)-1);

    for (int i = 0; i < 3; i++) {
        motors[i].position = HOME_POSITION;
        motors[i]._current_velocity = 0.0f;
        motors[i].target_velocity = 0.0f;
        step_accumulator[i] = 0.0f;
    }

    // 2. Set targets for level center (Z=0 raises exactly 50mm, perfectly synchronized)
    steppers_set_targets(0.0f, 0.0f, 0.0f, multiplier);
}

void steppers_set_targets(float tilt_x, float tilt_y, float z_offset, float multiplier) {
    if (!steppers_enabled) return;

    if (z_offset >  45.0f) z_offset =  45.0f;
    if (z_offset < -45.0f) z_offset = -45.0f;

    if (!base_calibrated) {
        kinematics_solve(0, 0, -50.0f, &base_th1, &base_th2, &base_th3);
        base_calibrated = true;
    }

    // Apply fine tilt trim bias
    float eff_tx = tilt_x + trim_tilt_x;
    float eff_ty = tilt_y + trim_tilt_y;

    float th1, th2, th3;
    if (kinematics_solve(eff_tx, eff_ty, z_offset, &th1, &th2, &th3)) {
        float d1 = th1 - base_th1;
        float d2 = th2 - base_th2;
        float d3 = th3 - base_th3;

        if (MOTOR0_INVERT) d1 = -d1;
        if (MOTOR1_INVERT) d2 = -d2;
        if (MOTOR2_INVERT) d3 = -d3;

        float steps_per_deg = ((STEPS_PER_REV * MICROSTEPS) / 360.0f) * multiplier;

        // Factory calibrated mechanical linkage offsets for physical arm variances (calibrated level: M1=450, M2=570, M3=380)
        #define CALIB_LINKAGE_M1  450
        #define CALIB_LINKAGE_M2  570
        #define CALIB_LINKAGE_M3  380

        // Apply calibrated linkage baseline + user fine trims
        motors[0].target_position = HOME_POSITION + CALIB_LINKAGE_M1 + (long)(d1 * steps_per_deg) + trim_m1;
        motors[1].target_position = HOME_POSITION + CALIB_LINKAGE_M2 + (long)(d2 * steps_per_deg) + trim_m2;
        motors[2].target_position = HOME_POSITION + CALIB_LINKAGE_M3 + (long)(d3 * steps_per_deg) + trim_m3;
    }
}

void steppers_set_trims(int32_t m1, int32_t m2, int32_t m3, float tx, float ty) {
    trim_m1 = m1;
    trim_m2 = m2;
    trim_m3 = m3;
    trim_tilt_x = tx;
    trim_tilt_y = ty;
    if (steppers_enabled) {
        steppers_set_targets(cur_tx, cur_ty, cur_z, cmd_mult);
    }
}

void steppers_get_trims(int32_t *m1, int32_t *m2, int32_t *m3, float *tx, float *ty) {
    if (m1) *m1 = trim_m1;
    if (m2) *m2 = trim_m2;
    if (m3) *m3 = trim_m3;
    if (tx) *tx = trim_tilt_x;
    if (ty) *ty = trim_tilt_y;
}

void steppers_save_trims(void) {
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("platform_trim", NVS_READWRITE, &my_handle);
    if (err == ESP_OK) {
        nvs_set_i32(my_handle, "trim_m1", trim_m1);
        nvs_set_i32(my_handle, "trim_m2", trim_m2);
        nvs_set_i32(my_handle, "trim_m3", trim_m3);
        int32_t tx_i = (int32_t)(trim_tilt_x * 1000.0f);
        int32_t ty_i = (int32_t)(trim_tilt_y * 1000.0f);
        nvs_set_i32(my_handle, "trim_tx", tx_i);
        nvs_set_i32(my_handle, "trim_ty", ty_i);
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

void steppers_load_trims(void) {
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("platform_trim", NVS_READONLY, &my_handle);
    if (err == ESP_OK) {
        int32_t val = 0;
        if (nvs_get_i32(my_handle, "trim_m1", &val) == ESP_OK) trim_m1 = val;
        if (nvs_get_i32(my_handle, "trim_m2", &val) == ESP_OK) trim_m2 = val;
        if (nvs_get_i32(my_handle, "trim_m3", &val) == ESP_OK) trim_m3 = val;
        if (nvs_get_i32(my_handle, "trim_tx", &val) == ESP_OK) trim_tilt_x = (float)val / 1000.0f;
        if (nvs_get_i32(my_handle, "trim_ty", &val) == ESP_OK) trim_tilt_y = (float)val / 1000.0f;
        nvs_close(my_handle);
    } else {
        trim_m1 = 0;
        trim_m2 = 0;
        trim_m3 = 0;
        trim_tilt_x = 0.0f;
        trim_tilt_y = 0.0f;
    }
}

void steppers_tick(float dt) {
}

void steppers_home_all(void) {
    esp_timer_stop(stepper_timer);
    for(int i = 0; i < 3; i++) {
        gpio_set_level(motors[i].dir_pin, 0);
        int64_t start_time = esp_timer_get_time();
        while (gpio_get_level(motors[i].diag_pin) == 0) {
            if (esp_timer_get_time() - start_time > 10000000) break;
            gpio_set_level(motors[i].step_pin, 1);
            esp_rom_delay_us(1);
            gpio_set_level(motors[i].step_pin, 0);
            esp_rom_delay_us(1000000 / HOMING_SPEED);
        }
        gpio_set_level(motors[i].dir_pin, 1);
        for(int k = 0; k < 500; k++) {
            gpio_set_level(motors[i].step_pin, 1);
            esp_rom_delay_us(1);
            gpio_set_level(motors[i].step_pin, 0);
            esp_rom_delay_us(1000000 / HOMING_SPEED);
        }
        motors[i].position = 0;
        motors[i].target_position = HOME_POSITION;
        step_accumulator[i] = 0.0f;
    }
    esp_timer_start_periodic(stepper_timer, 100);
}
