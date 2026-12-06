#include "robot_logic.h"
#include "steppers.h"
#include "pid.h"
#include "vision_math.h"
#include "webpage_gz.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "cJSON.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
// DEFAULT TUNING PARAMETERS (Millimeter & Physical Velocity Units)
// ============================================================================
#define PID_KP_DEF        0.026f
#define PID_KI_DEF        0.0035f
#define PID_KD_DEF        0.038f
#define PID_MAX_TILT_DEF  1.65f
#define PID_INTEGRAL_MAX  80.0f  // mm*s

static uint8_t *preview_bmp_buf = NULL;
static const size_t preview_bmp_size = 54 + PREVIEW_W * PREVIEW_H * 3;

static uint8_t *latest_jpeg_buf = NULL;
static size_t latest_jpeg_size = 0;
static SemaphoreHandle_t jpeg_lock = NULL;

// Controller parameters
static float pid_kp = PID_KP_DEF;
static float pid_ki = PID_KI_DEF;
static float pid_kd = PID_KD_DEF;
static float pid_max_tilt = PID_MAX_TILT_DEF;
static bool invert_x = false;
static bool invert_y = false;
static bool swap_xy = true; // Swap X and Y coordinates to match physical camera mount
static int cam_rotation = 0; // 0, 90, 180, 270 degrees

// Machine State
static char system_state[16] = "idle";
static char current_mode[16] = "manual";
static float manual_tilt_x = 0.0f;
static float manual_tilt_y = 0.0f;
static float auto_tilt_x = 0.0f;
static float auto_tilt_y = 0.0f;
float camera_pan_x = 0.0f;
float camera_pan_y = 0.0f;
float z_height_offset = 0.0f;
float step_mult = 30.0f;

// Vision detection buffers & state
static SemaphoreHandle_t vision_lock = NULL;
static color_range_t active_color = {0, 24, 125, 255, 70, 255, 55}; // Anti-fragmentation orange ball default
static detection_t current_ball = {0};
static uint8_t sample_buf[PREVIEW_BYTES] __attribute__((aligned(64)));
static int64_t last_frame_time = 0;
static unsigned total_frames = 0;
static unsigned cam_track_fps = 45;

// Ball tracking in physical mm
static float ball_pos_x = 0.0f; // mm (robot coordinates)
static float ball_pos_y = 0.0f; // mm (robot coordinates)
static float ball_raw_x = 0.0f; // normalized camera [-1.0, 1.0]
static float ball_raw_y = 0.0f; // normalized camera [-1.0, 1.0]
static float ball_vel_x = 0.0f; // mm/s
static float ball_vel_y = 0.0f; // mm/s
static float prev_ball_x = 0.0f;
static float prev_ball_y = 0.0f;
static bool prev_ball_valid = false;

// Autonomous Setpoint & Path Generator
static char current_path[16] = "center"; // "center", "circle", "triangle", "square", "figure8", "free"
static float target_x_mm = 0.0f;
static float target_y_mm = 0.0f;
static float path_radius_mm = 28.0f;
static float path_speed_factor = 1.0f;

// Integrator state (DEGREES of tilt). Removes any remaining steady-state error.
// Whatever it learns while the ball is held still is transferred into the
// persistent plate-level map below, so the same error is not repeated.
static float integral_err_x = 0.0f;
static float integral_err_y = 0.0f;

// Camera -> plate calibration.
// plate_cx/plate_cy: normalized camera coords [-1,1] of the PHYSICAL plate center
// (set with the "Set Plate Center" button while the ball sits at the true center).
// Square sensor pixels => same mm-per-pixel on both axes:
//   x_mm = (nx - plate_cx) * CAM_MM_PER_NX ,  y_mm = -(ny - plate_cy) * CAM_MM_PER_NY
static float plate_cx = 0.00f;
static float plate_cy = -0.08f;
static int   plate_shape = 1;                    // 1 = Square platform, 0 = Round platform (default square)
static float plate_width_mm = 160.0f;            // Physical platform width in mm
static float cam_px_per_mm = 1.20f;              // Camera pixels per mm
static float cam_mm_per_ny = 100.0f;             // 120 px / px_per_mm
static float cam_mm_per_nx = 133.333f;           // 160 px / px_per_mm
#define CAM_MM_PER_NY  cam_mm_per_ny
#define CAM_MM_PER_NX  cam_mm_per_nx


// Learned plate-level map bookkeeping
static uint32_t level_map_updates = 0;
static bool level_map_dirty = false;

// Path generator phase and waypoints
static float path_time = 0.0f;
static int path_wp_idx = 0;
static volatile bool path_needs_sync = true;

// Calibration & Machine Learning System Identification State Machine
typedef enum {
    CALIB_IDLE = 0,
    CALIB_START,
    CALIB_PULSE_X,
    CALIB_SETTLE_X,
    CALIB_PULSE_Y,
    CALIB_SETTLE_Y,
    CALIB_EVALUATE,
    CALIB_TEST_TILT
} calib_state_t;

static calib_state_t calib_state = CALIB_IDLE;
static int64_t calib_timer = 0;
static float calib_start_x = 0.0f;
static float calib_start_y = 0.0f;
static float calib_dx_x = 0.0f;
static float calib_dy_x = 0.0f;
static char calib_status_msg[64] = "READY";
static float test_tilt_tx = 0.0f;
static float test_tilt_ty = 0.0f;

const uint8_t *robot_logic_get_sample_buf(void) {
    return sample_buf;
}

int current_width = 800;
int current_height = 1280;
uint32_t current_format = 0;

static void save_cam_config_nvs(void) {
    nvs_handle_t my_handle;
    if (nvs_open("robot_cam", NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_i32(my_handle, "rot", cam_rotation);
        nvs_set_i32(my_handle, "inv_x", invert_x ? 1 : 0);
        nvs_set_i32(my_handle, "inv_y", invert_y ? 1 : 0);
        nvs_set_i32(my_handle, "swap_xy", swap_xy ? 1 : 0);
        nvs_set_i32(my_handle, "pcx", (int32_t)(plate_cx * 10000.0f));
        nvs_set_i32(my_handle, "pcy", (int32_t)(plate_cy * 10000.0f));
        nvs_set_i32(my_handle, "shape", plate_shape);
        nvs_set_i32(my_handle, "pw_mm", (int32_t)(plate_width_mm * 10.0f));
        nvs_set_i32(my_handle, "pxmm", (int32_t)(cam_px_per_mm * 1000.0f));
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

static void load_cam_config_nvs(void) {
    invert_x = false;
    invert_y = false;
    swap_xy = false;
    cam_rotation = 0;
    plate_shape = 1; // Default square platform
    plate_width_mm = 160.0f;
    cam_px_per_mm = 1.20f;
    cam_mm_per_ny = 100.0f;
    cam_mm_per_nx = 133.333f;
    nvs_handle_t my_handle;
    if (nvs_open("robot_cam", NVS_READWRITE, &my_handle) == ESP_OK) {
        int32_t val = 0;
        if (nvs_get_i32(my_handle, "inv_x", &val) == ESP_OK) invert_x = (val != 0);
        if (nvs_get_i32(my_handle, "inv_y", &val) == ESP_OK) invert_y = (val != 0);
        if (nvs_get_i32(my_handle, "swap_xy", &val) == ESP_OK) swap_xy = (val != 0);
        if (nvs_get_i32(my_handle, "rot", &val) == ESP_OK) cam_rotation = val;
        if (nvs_get_i32(my_handle, "pcx", &val) == ESP_OK && val > -6000 && val < 6000) plate_cx = (float)val / 10000.0f;
        if (nvs_get_i32(my_handle, "pcy", &val) == ESP_OK && val > -6000 && val < 6000) plate_cy = (float)val / 10000.0f;
        if (nvs_get_i32(my_handle, "shape", &val) == ESP_OK) plate_shape = (val != 0) ? 1 : 0;
        if (nvs_get_i32(my_handle, "pw_mm", &val) == ESP_OK && val > 300) plate_width_mm = (float)val / 10.0f;
        if (nvs_get_i32(my_handle, "pxmm", &val) == ESP_OK && val > 100) {
            cam_px_per_mm = (float)val / 1000.0f;
            cam_mm_per_ny = 120.0f / cam_px_per_mm;
            cam_mm_per_nx = 160.0f / cam_px_per_mm;
        }
        nvs_close(my_handle);
    }
}

static void save_color_config_nvs(void) {
    nvs_handle_t my_handle;
    if (nvs_open("robot_color", NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_blob(my_handle, "color", &active_color, sizeof(active_color));
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

static void load_color_config_nvs(void) {
    active_color = (color_range_t){0, 24, 125, 255, 70, 255, 55};
    nvs_handle_t my_handle;
    if (nvs_open("robot_color", NVS_READWRITE, &my_handle) == ESP_OK) {
        size_t len = sizeof(active_color);
        if (nvs_get_blob(my_handle, "color", &active_color, &len) == ESP_OK) {
            // Prevent narrow fragmentation thresholds that split the ball into 11-45px slivers
            if (active_color.h1 < 22) active_color.h1 = 24;
            if (active_color.s0 > 130) active_color.s0 = 125;
            if (active_color.v0 > 75) active_color.v0 = 70;
            if (active_color.min_area < 55) active_color.min_area = 55;
        }
        nvs_set_blob(my_handle, "color", &active_color, sizeof(active_color));
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

// CONTINUOUS ONLINE SYSTEM IDENTIFICATION & DIRECT ADAPTIVE CONTROL ENGINE
// Physically constrained Orthogonal Manifold (Guaranteed Non-Singular det > 14000)
// =========================================================================
typedef struct {
    float theta_rad;         // Learned camera mounting rotation angle (radians)
    float gain_G;            // Physical acceleration gain (~122 mm/s^2 per deg)
    float g_bias[2];         // Table gravity bias [mm/s^2]
    float lr_theta;          // Learning rate for rotation angle (~0.04)
    float lr_gain;           // Learning rate for gain (~0.02)
    float lr_g;              // Learning rate for table slope (~0.025)
    bool  enabled;
    float last_u[2];         // Commanded tilt at step k-1 [deg]
    float last_v[2];         // Filtered velocity at step k-1 [mm/s]
    bool  has_last_obs;
    float pred_err[2];       // Innovation error [mm/s^2]
    uint32_t samples_learned;// Total online learning iterations
} adaptive_model_t;

static adaptive_model_t ml_model = {
    .theta_rad = 0.0f, // Pure 0.0 deg physical kinematic alignment (no cross-axis rotation)
    .gain_G = 122.0f,
    .g_bias = {0.0f, 0.0f},
    .lr_theta = 0.0f,
    .lr_gain = 0.020f,
    .lr_g = 0.025f,
    .enabled = true,
    .last_u = {0.0f, 0.0f},
    .last_v = {0.0f, 0.0f},
    .has_last_obs = false,
    .pred_err = {0.0f, 0.0f},
    .samples_learned = 0
};

static bool adaptive_mode = true; // true = Adaptive ML Mode, false = Classic PID Mode

// =========================================================================
// 9-SECTOR SPATIAL GRID MEMORY & EPISODIC MISTAKE LEARNING ENGINE
// =========================================================================
typedef struct {
    float bias_tx;           // Learned equilibrium leveling tilt in X (degrees)
    float bias_ty;           // Learned equilibrium leveling tilt in Y (degrees)
    float max_approach_spd;  // Learned safe approach speed limit (mm/s, default 26.0)
    float brake_gain_mult;   // Learned dynamic braking multiplier (default 1.0, up to 2.4)
    uint16_t trials;         // Total trials starting in this sector
    uint16_t successes;      // Successful centering trials
    uint16_t mistakes;       // Overshoots / runaways corrected
    uint32_t samples;        // Settled samples count for equilibrium leveling
} spatial_sector_t;

static spatial_sector_t spatial_sectors[9] = {0};
static int current_spatial_sector = 0;

static uint32_t total_trials_count = 0;
static uint32_t total_mistakes_count = 0;
static uint32_t total_success_count = 0;
static char ml_last_lesson_msg[128] = "System Ready (Kalman-LQR Active)";

static int get_spatial_sector(float x, float y) {
    float r = sqrtf(x * x + y * y);
    if (r <= 18.0f) return 0; // Sector 0: Center Hub
    float angle = atan2f(y, x);
    if (angle < 0.0f) angle += 2.0f * (float)M_PI;
    // 8 outer sectors (E, NE, N, NW, W, SW, S, SE)
    int octant = (int)roundf(angle / (float)(M_PI / 4.0f)) % 8;
    return 1 + octant; // 1 to 8
}

// =========================================================================
// LEARNED PLATE-LEVEL MAP
// Each of the 9 cells stores the extra tilt (deg) needed to hold the ball still
// at that part of the plate (warp, uneven mounting, camera offset...).
// Cells are blended smoothly by ball position (no jumps at cell borders):
//   center weight fades out from r=0 to r=45mm, outer weight is interpolated
//   between the two nearest compass directions.
// =========================================================================
#define LEVEL_MAP_LIMIT_DEG 0.85f
#define OUTER_SECTOR_WARP_LIMIT_DEG 0.25f

static const float NOMINAL_SEC_TX[9] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static const float NOMINAL_SEC_TY[9] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

static void level_map_weights(float x, float y, float w[9]) {
    for (int i = 0; i < 9; i++) w[i] = 0.0f;
    float r = sqrtf(x * x + y * y);
    float wc = 1.0f - r / 52.0f;
    if (wc < 0.0f) wc = 0.0f;
    if (wc > 1.0f) wc = 1.0f;
    w[0] = wc;
    if (wc < 1.0f) {
        float a = atan2f(y, x);
        if (a < 0.0f) a += 2.0f * (float)M_PI;
        float f = a / (float)(M_PI / 4.0f);      // 0..8, integer = direction center
        int i0 = ((int)floorf(f)) % 8;
        int i1 = (i0 + 1) % 8;
        float t = f - floorf(f);
        w[1 + i0] += (1.0f - wc) * (1.0f - t);
        w[1 + i1] += (1.0f - wc) * t;
    }
}

static float smoothstep_f(float edge0, float edge1, float x) {
    if (edge1 <= edge0) return (x >= edge0) ? 1.0f : 0.0f;
    float t = (x - edge0) / (edge1 - edge0);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

static void level_map_eval(float x, float y, float *lx, float *ly) {
    float w[9];
    level_map_weights(x, y, w);
    float sx = 0.0f, sy = 0.0f;
    for (int i = 0; i < 9; i++) {
        sx += w[i] * spatial_sectors[i].bias_tx;
        sy += w[i] * spatial_sectors[i].bias_ty;
    }
    *lx = sx;
    *ly = sy;
}

static float learned_breakaway_deg = 0.28f; // Calibrated acrylic static friction breakaway tilt (deg)

static void level_map_eval_params(float x, float y, float *lx, float *ly, float *brk_mult, float *max_spd) {
    float w[9];
    level_map_weights(x, y, w);
    float sx = 0.0f, sy = 0.0f, sbrk = 0.0f, sspd = 0.0f;
    for (int i = 0; i < 9; i++) {
        sx   += w[i] * spatial_sectors[i].bias_tx;
        sy   += w[i] * spatial_sectors[i].bias_ty;
        sbrk += w[i] * spatial_sectors[i].brake_gain_mult;
        sspd += w[i] * spatial_sectors[i].max_approach_spd;
    }
    if (lx) *lx = sx;
    if (ly) *ly = sy;
    if (brk_mult) *brk_mult = (sbrk < 0.95f) ? 1.0f : ((sbrk > 1.30f) ? 1.30f : sbrk);
    if (max_spd)  *max_spd  = (sspd < 26.0f) ? 26.0f : ((sspd > 58.0f) ? 58.0f : sspd);
}

static void level_map_regularize_sectors(void) {
    if (spatial_sectors[0].bias_tx >  LEVEL_MAP_LIMIT_DEG) spatial_sectors[0].bias_tx =  LEVEL_MAP_LIMIT_DEG;
    if (spatial_sectors[0].bias_tx < -LEVEL_MAP_LIMIT_DEG) spatial_sectors[0].bias_tx = -LEVEL_MAP_LIMIT_DEG;
    if (spatial_sectors[0].bias_ty >  LEVEL_MAP_LIMIT_DEG) spatial_sectors[0].bias_ty =  LEVEL_MAP_LIMIT_DEG;
    if (spatial_sectors[0].bias_ty < -LEVEL_MAP_LIMIT_DEG) spatial_sectors[0].bias_ty = -LEVEL_MAP_LIMIT_DEG;

    float c_tx = spatial_sectors[0].bias_tx;
    float c_ty = spatial_sectors[0].bias_ty;
    for (int i = 1; i < 9; i++) {
        if (spatial_sectors[i].bias_tx > c_tx + OUTER_SECTOR_WARP_LIMIT_DEG)
            spatial_sectors[i].bias_tx = c_tx + OUTER_SECTOR_WARP_LIMIT_DEG;
        if (spatial_sectors[i].bias_tx < c_tx - OUTER_SECTOR_WARP_LIMIT_DEG)
            spatial_sectors[i].bias_tx = c_tx - OUTER_SECTOR_WARP_LIMIT_DEG;
        if (spatial_sectors[i].bias_ty > c_ty + OUTER_SECTOR_WARP_LIMIT_DEG)
            spatial_sectors[i].bias_ty = c_ty + OUTER_SECTOR_WARP_LIMIT_DEG;
        if (spatial_sectors[i].bias_ty < c_ty - OUTER_SECTOR_WARP_LIMIT_DEG)
            spatial_sectors[i].bias_ty = c_ty - OUTER_SECTOR_WARP_LIMIT_DEG;
    }
}

// Teach the map that at (x,y) an extra (dx,dy) degrees is needed.
// Coherently updates the rigid plane (Sector 0) and local sector warp within +-0.10 deg
// so outer sectors can never diverge into an anti-bowl catapult.
static void level_map_absorb(float x, float y, float dx, float dy, float *applied_x, float *applied_y) {
    float w[9];
    level_map_weights(x, y, w);
    float s2 = 0.0f;
    for (int i = 0; i < 9; i++) s2 += w[i] * w[i];
    float bx0, by0;
    level_map_eval(x, y, &bx0, &by0);
    // Always feed global rigid-plane shift into Center Hub (Sector 0)
    spatial_sectors[0].bias_tx += 0.62f * dx;
    spatial_sectors[0].bias_ty += 0.62f * dy;
    if (s2 > 1e-6f) {
        for (int i = 0; i < 9; i++) {
            float k = w[i] / s2;
            spatial_sectors[i].bias_tx += 0.38f * k * dx;
            spatial_sectors[i].bias_ty += 0.38f * k * dy;
        }
    }
    level_map_regularize_sectors();
    float bx1, by1;
    level_map_eval(x, y, &bx1, &by1);
    *applied_x = bx1 - bx0;
    *applied_y = by1 - by0;
}

static void spatial_sectors_save_nvs(void) {
    nvs_handle_t my_handle;
    if (nvs_open("robot_spatial", NVS_READWRITE, &my_handle) == ESP_OK) {
        for (int i = 0; i < 9; i++) {
            char kx[16], ky[16], kspd[16], kbrk[16], kt[16], ks[16], km[16];
            snprintf(kx, sizeof(kx), "s%d_x", i);
            snprintf(ky, sizeof(ky), "s%d_y", i);
            snprintf(kspd, sizeof(kspd), "s%d_sp", i);
            snprintf(kbrk, sizeof(kbrk), "s%d_bk", i);
            snprintf(kt, sizeof(kt), "s%d_tr", i);
            snprintf(ks, sizeof(ks), "s%d_sc", i);
            snprintf(km, sizeof(km), "s%d_ms", i);

            nvs_set_i32(my_handle, kx, (int32_t)(spatial_sectors[i].bias_tx * 1000.0f));
            nvs_set_i32(my_handle, ky, (int32_t)(spatial_sectors[i].bias_ty * 1000.0f));
            nvs_set_i32(my_handle, kspd, (int32_t)(spatial_sectors[i].max_approach_spd * 1000.0f));
            nvs_set_i32(my_handle, kbrk, (int32_t)(spatial_sectors[i].brake_gain_mult * 1000.0f));
            nvs_set_u32(my_handle, kt, (uint32_t)spatial_sectors[i].trials);
            nvs_set_u32(my_handle, ks, (uint32_t)spatial_sectors[i].successes);
            nvs_set_u32(my_handle, km, (uint32_t)spatial_sectors[i].mistakes);
        }
        nvs_set_i32(my_handle, "auto_kd", (int32_t)(pid_kd * 10000.0f));
        nvs_set_i32(my_handle, "auto_kp", (int32_t)(pid_kp * 10000.0f));
        nvs_set_i32(my_handle, "brk_deg", (int32_t)(learned_breakaway_deg * 1000.0f));
        nvs_set_u32(my_handle, "lvl_upd", level_map_updates);
        nvs_set_i32(my_handle, "map_ver", 15);
        nvs_commit(my_handle);
        nvs_close(my_handle);
        ESP_LOGI("ROBOT_SPATIAL", "Spatial grid & mistake memory saved to NVS (Kd=%.3f, brkAway=%.2f, updates=%lu)",
                 pid_kd, learned_breakaway_deg, (unsigned long)level_map_updates);
    }
}

static void spatial_sectors_reset(void);

static void spatial_sectors_load_nvs(void) {
    total_trials_count = 0;
    total_success_count = 0;
    total_mistakes_count = 0;
    pid_kd = PID_KD_DEF;
    pid_kp = PID_KP_DEF;
    pid_ki = PID_KI_DEF;
    pid_max_tilt = PID_MAX_TILT_DEF;
    learned_breakaway_deg = 0.28f;
    for (int i = 0; i < 9; i++) {
        spatial_sectors[i].bias_tx = NOMINAL_SEC_TX[i];
        spatial_sectors[i].bias_ty = NOMINAL_SEC_TY[i];
        spatial_sectors[i].max_approach_spd = 42.0f;
        spatial_sectors[i].brake_gain_mult = 1.00f;
    }
    nvs_handle_t my_handle;
    if (nvs_open("robot_spatial", NVS_READONLY, &my_handle) == ESP_OK) {
        int32_t mver = 0;
        nvs_get_i32(my_handle, "map_ver", &mver);
        uint32_t lupd = 0;
        if (nvs_get_u32(my_handle, "lvl_upd", &lupd) == ESP_OK) level_map_updates = lupd;

        int32_t akd = 0, akp = 0, bdeg = 0;
        if (nvs_get_i32(my_handle, "auto_kd", &akd) == ESP_OK && akd >= 200 && akd <= 550) {
            pid_kd = (float)akd / 10000.0f;
        }
        if (nvs_get_i32(my_handle, "auto_kp", &akp) == ESP_OK && akp >= 180 && akp <= 650) {
            pid_kp = (float)akp / 10000.0f;
        }
        if (nvs_get_i32(my_handle, "brk_deg", &bdeg) == ESP_OK && bdeg >= 150 && bdeg <= 500) {
            learned_breakaway_deg = (float)bdeg / 1000.0f;
        }
        for (int i = 0; i < 9; i++) {
            char kx[16], ky[16], kspd[16], kbrk[16], kt[16], ks[16], km[16];
            snprintf(kx, sizeof(kx), "s%d_x", i);
            snprintf(ky, sizeof(ky), "s%d_y", i);
            snprintf(kspd, sizeof(kspd), "s%d_sp", i);
            snprintf(kbrk, sizeof(kbrk), "s%d_bk", i);
            snprintf(kt, sizeof(kt), "s%d_tr", i);
            snprintf(ks, sizeof(ks), "s%d_sc", i);
            snprintf(km, sizeof(km), "s%d_ms", i);

            int32_t vx = (int32_t)(NOMINAL_SEC_TX[i] * 1000.0f);
            int32_t vy = (int32_t)(NOMINAL_SEC_TY[i] * 1000.0f);
            int32_t vspd = 42000, vbrk = 1000;
            uint32_t nt = 0, ns = 0, nm = 0;
            if (nvs_get_i32(my_handle, kx, &vx) == ESP_OK) spatial_sectors[i].bias_tx = (float)vx / 1000.0f;
            if (nvs_get_i32(my_handle, ky, &vy) == ESP_OK) spatial_sectors[i].bias_ty = (float)vy / 1000.0f;
            if (nvs_get_i32(my_handle, kspd, &vspd) == ESP_OK) spatial_sectors[i].max_approach_spd = (float)vspd / 1000.0f;
            if (nvs_get_i32(my_handle, kbrk, &vbrk) == ESP_OK) spatial_sectors[i].brake_gain_mult = (float)vbrk / 1000.0f;
            if (nvs_get_u32(my_handle, kt, &nt) == ESP_OK) spatial_sectors[i].trials = (uint16_t)nt;
            if (nvs_get_u32(my_handle, ks, &ns) == ESP_OK) spatial_sectors[i].successes = (uint16_t)ns;
            if (nvs_get_u32(my_handle, km, &nm) == ESP_OK) spatial_sectors[i].mistakes = (uint16_t)nm;

            if (spatial_sectors[i].max_approach_spd < 26.0f || spatial_sectors[i].max_approach_spd > 58.0f) {
                spatial_sectors[i].max_approach_spd = 42.0f;
            }
            if (spatial_sectors[i].brake_gain_mult < 0.95f || spatial_sectors[i].brake_gain_mult > 1.30f) {
                spatial_sectors[i].brake_gain_mult = 1.00f;
            }
            if (mver < 15) {
                spatial_sectors[i].bias_tx = NOMINAL_SEC_TX[i];
                spatial_sectors[i].bias_ty = NOMINAL_SEC_TY[i];
                spatial_sectors[i].max_approach_spd = 36.0f;
                spatial_sectors[i].brake_gain_mult = 1.02f;
                spatial_sectors[i].trials = 0;
                spatial_sectors[i].successes = 0;
                spatial_sectors[i].mistakes = 0;
            }
            total_trials_count += spatial_sectors[i].trials;
            total_success_count += spatial_sectors[i].successes;
            total_mistakes_count += spatial_sectors[i].mistakes;
        }
        level_map_regularize_sectors();
        nvs_close(my_handle);
        if (mver < 15) {
            pid_kp = PID_KP_DEF;
            pid_kd = PID_KD_DEF;
            pid_ki = PID_KI_DEF;
            pid_max_tilt = PID_MAX_TILT_DEF;
            learned_breakaway_deg = 0.28f;
            ml_model.theta_rad = 0.0f;
            spatial_sectors_save_nvs();
        }
        ESP_LOGI("ROBOT_SPATIAL", "Loaded persistent spatial sectors: %lu trials, %lu successes, %lu mistakes, Kp=%.3f, Kd=%.3f",
                 (unsigned long)total_trials_count, (unsigned long)total_success_count, (unsigned long)total_mistakes_count, pid_kp, pid_kd);
    }
}

static void spatial_sectors_reset(void) {
    learned_breakaway_deg = 0.28f;
    pid_kp = PID_KP_DEF;
    pid_kd = PID_KD_DEF;
    pid_ki = PID_KI_DEF;
    pid_max_tilt = PID_MAX_TILT_DEF;
    for (int i = 0; i < 9; i++) {
        spatial_sectors[i].bias_tx = NOMINAL_SEC_TX[i];
        spatial_sectors[i].bias_ty = NOMINAL_SEC_TY[i];
        spatial_sectors[i].max_approach_spd = 42.0f;
        spatial_sectors[i].brake_gain_mult = 1.00f;
        spatial_sectors[i].trials = 0;
        spatial_sectors[i].successes = 0;
        spatial_sectors[i].mistakes = 0;
    }
    total_trials_count = 0;
    total_mistakes_count = 0;
    total_success_count = 0;
    snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg), "AI Learning Memory reset to Pro Balancer baseline");
    spatial_sectors_save_nvs();
    ESP_LOGI("ROBOT_SPATIAL", "Reset spatial grid memory to Pro Balancer baseline");
}


static void ml_model_save_nvs(void) {
    nvs_handle_t my_handle;
    if (nvs_open("robot_ml", NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_i32(my_handle, "th_mrad", (int32_t)(ml_model.theta_rad * 1000.0f));
        nvs_set_i32(my_handle, "gain",    (int32_t)(ml_model.gain_G * 1000.0f));
        nvs_set_i32(my_handle, "gx",      (int32_t)(ml_model.g_bias[0] * 1000.0f));
        nvs_set_i32(my_handle, "gy",      (int32_t)(ml_model.g_bias[1] * 1000.0f));
        nvs_commit(my_handle);
        nvs_close(my_handle);
        ESP_LOGI("ROBOT_ML", "Learned model saved to NVS: Rot=%.1f deg, G=%.1f",
                 ml_model.theta_rad * 180.0f / (float)M_PI, ml_model.gain_G);
    }
    spatial_sectors_save_nvs();
}

static void ml_model_load_nvs(void) {
    nvs_handle_t my_handle;
    if (nvs_open("robot_ml", NVS_READONLY, &my_handle) == ESP_OK) {
        int32_t th=0, g=0, gx=0, gy=0;
        if (nvs_get_i32(my_handle, "th_mrad", &th) == ESP_OK &&
            nvs_get_i32(my_handle, "gain", &g) == ESP_OK) {
            float f_th = (float)th / 1000.0f;
            float f_g  = (float)g / 1000.0f;
            if (f_g >= 60.0f && f_g <= 220.0f) {
                ml_model.theta_rad = f_th;
                ml_model.gain_G = f_g;
                if (nvs_get_i32(my_handle, "gx", &gx) == ESP_OK) ml_model.g_bias[0] = (float)gx / 1000.0f;
                if (nvs_get_i32(my_handle, "gy", &gy) == ESP_OK) ml_model.g_bias[1] = (float)gy / 1000.0f;
                ESP_LOGI("ROBOT_ML", "Loaded learned model from NVS: Rot=%.1f deg, G=%.1f",
                         ml_model.theta_rad * 180.0f / (float)M_PI, ml_model.gain_G);
            }
        }
        nvs_close(my_handle);
    }
}

static void ml_model_reset(void) {
    ml_model.theta_rad = 0.0f; // Pure 0.0 deg physical kinematic alignment (no cross-axis rotation)
    ml_model.gain_G = 122.0f;
    ml_model.g_bias[0] = 0.0f;
    ml_model.g_bias[1] = 0.0f;
    ml_model.samples_learned = 0;
    ml_model.has_last_obs = false;
    invert_x = false;
    invert_y = false;
    cam_rotation = 0;
    save_cam_config_nvs();
    ml_model_save_nvs();
    spatial_sectors_reset();
    ESP_LOGI("ROBOT_ML", "Learned model & spatial grid reset to nominal");
}

static esp_err_t telemetry_handler(httpd_req_t *req) {
    int32_t tm1 = 0, tm2 = 0, tm3 = 0;
    float ttx = 0.0f, tty = 0.0f;
    steppers_get_trims(&tm1, &tm2, &tm3, &ttx, &tty);

    detection_t b = {0};
    int64_t f_time = 0;
    if (vision_lock) {
        xSemaphoreTake(vision_lock, portMAX_DELAY);
        b = current_ball;
        f_time = last_frame_time;
        xSemaphoreGive(vision_lock);
    }
    bool fresh_camera = (f_time != 0) && (esp_timer_get_time() - f_time < 2000000);

        char json[2200];
    int sec_id = current_spatial_sector;
    if (sec_id < 0 || sec_id > 8) sec_id = 0;
    float lvl_here_x = 0.0f, lvl_here_y = 0.0f;
    level_map_eval(ball_pos_x, ball_pos_y, &lvl_here_x, &lvl_here_y);

    int off = snprintf(json, sizeof(json),
        "{\"type\":\"update\",\"state\":\"%s\",\"enabled\":%s,\"mode\":\"%s\",\"path\":\"%s\","
        "\"ctrl_mode\":\"%s\","
        "\"tilt_x\":%.2f,\"tilt_y\":%.2f,\"z_height\":%.1f,"
        "\"motor_pos\":[%ld,%ld,%ld],"
        "\"trims\":{\"m1\":%ld,\"m2\":%ld,\"m3\":%ld,\"tx\":%.3f,\"ty\":%.3f},"
        "\"cam\":{\"ok\":%s,\"fps\":%u,\"track_fps\":%u,\"w\":%d,\"h\":%d},"
        "\"ball\":{\"found\":%s,\"x\":%.1f,\"y\":%.1f,\"raw_x\":%.3f,\"raw_y\":%.3f,\"vx\":%.1f,\"vy\":%.1f,\"area\":%d},"
        "\"target\":{\"x\":%.1f,\"y\":%.1f},"
        "\"pid\":{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,\"max_tilt\":%.1f,\"inv_x\":%s,\"inv_y\":%s,\"swap_xy\":%s,\"rot\":%d},"
        "\"ml\":{\"t\":[[%.1f,%.1f],[%.1f,%.1f]],\"bias\":[%.2f,%.2f],\"integ\":[%.2f,%.2f],\"rot\":%.1f,\"det\":%.0f,\"samples\":%lu,\"active\":%s,"
        "\"trials\":%lu,\"mistakes\":%lu,\"successes\":%lu,\"lesson\":\"%s\","
        "\"sector\":%d,\"sec_bias\":[%.2f,%.2f],\"sec_spd\":%.1f,\"sec_brk\":%.2f,\"sectors\":[",
        system_state,
        steppers_is_enabled() ? "true" : "false",
        current_mode,
        current_path,
        adaptive_mode ? "adaptive" : "classic",
        (strcmp(current_mode, "auto") == 0) ? auto_tilt_x : manual_tilt_x,
        (strcmp(current_mode, "auto") == 0) ? auto_tilt_y : manual_tilt_y,
        z_height_offset,
        (long)motors[0].position, (long)motors[1].position, (long)motors[2].position,
        (long)tm1, (long)tm2, (long)tm3, ttx, tty,
        fresh_camera ? "true" : "false", total_frames, cam_track_fps, current_width, current_height,
        (fresh_camera && b.found) ? "true" : "false", ball_pos_x, ball_pos_y, ball_raw_x, ball_raw_y, ball_vel_x, ball_vel_y, b.area,
        target_x_mm, target_y_mm,
        pid_kp, pid_ki, pid_kd, pid_max_tilt,
        invert_x ? "true" : "false", invert_y ? "true" : "false", swap_xy ? "true" : "false", cam_rotation,
        ml_model.gain_G * cosf(ml_model.theta_rad), -ml_model.gain_G * sinf(ml_model.theta_rad),
        ml_model.gain_G * sinf(ml_model.theta_rad),  ml_model.gain_G * cosf(ml_model.theta_rad),
        lvl_here_x, lvl_here_y,
        integral_err_x, integral_err_y,
        ml_model.theta_rad * 180.0f / (float)M_PI, ml_model.gain_G * ml_model.gain_G,
        (unsigned long)level_map_updates,
        ml_model.enabled ? "true" : "false",
        (unsigned long)total_trials_count, (unsigned long)total_mistakes_count, (unsigned long)total_success_count,
        ml_last_lesson_msg,
        sec_id, spatial_sectors[sec_id].bias_tx, spatial_sectors[sec_id].bias_ty,
        spatial_sectors[sec_id].max_approach_spd, spatial_sectors[sec_id].brake_gain_mult
    );

    // Append 9 sectors compactly: [tx, ty, spd, brk, trials, succ]
    for (int i = 0; i < 9; i++) {
        off += snprintf(json + off, sizeof(json) - off,
            "[%.2f,%.2f,%.0f,%.2f,%u,%u]%s",
            spatial_sectors[i].bias_tx, spatial_sectors[i].bias_ty,
            spatial_sectors[i].max_approach_spd, spatial_sectors[i].brake_gain_mult,
            spatial_sectors[i].trials, spatial_sectors[i].successes,
            (i < 8) ? "," : ""
        );
    }

    snprintf(json + off, sizeof(json) - off,
        "]},\"calib\":{\"status\":\"%s\"},"
        "\"plate\":{\"cx\":%.4f,\"cy\":%.4f,\"pxmm\":%.3f,\"shape\":\"%s\",\"width_mm\":%.1f},"
        "\"path_params\":{\"radius\":%.1f,\"speed\":%.2f},"
        "\"color\":[%d,%d,%d,%d,%d,%d,%d]}",
        calib_status_msg,
        plate_cx, plate_cy, cam_px_per_mm, plate_shape ? "square" : "round", plate_width_mm,
        path_radius_mm, path_speed_factor,
        active_color.h0, active_color.h1, active_color.s0, active_color.s1,
        active_color.v0, active_color.v1, active_color.min_area
    );
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t robot_ui_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");

    const char *p = (const char *)INDEX_HTML_GZ;
    size_t remaining = sizeof(INDEX_HTML_GZ);
    while (remaining > 0) {
        size_t chunk = (remaining > 2048) ? 2048 : remaining;
        esp_err_t err = httpd_resp_send_chunk(req, p, chunk);
        if (err != ESP_OK) return err;
        p += chunk;
        remaining -= chunk;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static void restart_worker_task(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(250));
    esp_restart();
    vTaskDelete(NULL);
}

static void put32(uint8_t *p, uint32_t v) {
    for(int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF;
}

static uint8_t *send_jpeg_buf = NULL;
static volatile int64_t last_preview_req_time = 0;
static volatile int64_t last_preview_enc_time = 0;
static volatile bool encode_preview_this_frame = false;

bool robot_logic_should_encode_preview(void) {
    return encode_preview_this_frame;
}

void robot_logic_update_jpeg(const uint8_t *data, size_t size) {
    if (!data || size == 0) return;
    if (jpeg_lock) {
        if (xSemaphoreTake(jpeg_lock, 0) == pdTRUE) {
            if (!latest_jpeg_buf) {
                latest_jpeg_buf = (uint8_t *)heap_caps_malloc(64 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            }
            if (latest_jpeg_buf && size <= 64 * 1024) {
                memcpy(latest_jpeg_buf, data, size);
                latest_jpeg_size = size;
                last_preview_enc_time = esp_timer_get_time();
            }
            xSemaphoreGive(jpeg_lock);
        }
    }
}

static esp_err_t preview_handler(httpd_req_t *req) {
    last_preview_req_time = esp_timer_get_time();
    size_t send_size = 0;
    if (jpeg_lock) {
        if (xSemaphoreTake(jpeg_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (latest_jpeg_buf && latest_jpeg_size > 0) {
                if (!send_jpeg_buf) {
                    send_jpeg_buf = (uint8_t *)heap_caps_malloc(64 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                }
                if (send_jpeg_buf && latest_jpeg_size <= 64 * 1024) {
                    memcpy(send_jpeg_buf, latest_jpeg_buf, latest_jpeg_size);
                    send_size = latest_jpeg_size;
                }
            }
            xSemaphoreGive(jpeg_lock);
        }
    }

    if (send_size > 0 && send_jpeg_buf) {
        httpd_resp_set_type(req, "image/jpeg");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        httpd_resp_set_hdr(req, "Connection", "close");
        return httpd_resp_send(req, (const char *)send_jpeg_buf, send_size);
    }

    if (!preview_bmp_buf) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_send(req, "No buffer", HTTPD_RESP_USE_STRLEN);
    }

    bool fresh = (last_frame_time != 0) && (esp_timer_get_time() - last_frame_time < 3000000);
    if (!fresh) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_send(req, "No camera frame", HTTPD_RESP_USE_STRLEN);
    }

    httpd_resp_set_type(req, "image/bmp");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, (const char *)preview_bmp_buf, preview_bmp_size);
}

static esp_err_t joystick_handler(httpd_req_t *req) {
    char buf[300];
    int ret = httpd_req_recv(req, buf, MIN(req->content_len, sizeof(buf)-1));
    if (ret <= 0) return ESP_FAIL;
    buf[ret] = 0;
    cJSON *json = cJSON_Parse(buf);
    if (json) {
        cJSON *type = cJSON_GetObjectItem(json, "type");
        if (type && type->valuestring) {
            // 1. EMERGENCY STOP: Immediately kill motor power
            if (strcmp(type->valuestring, "estop") == 0) {
                steppers_emergency_stop();
                strncpy(system_state, "estop", sizeof(system_state)-1);
                strncpy(current_mode, "stop", sizeof(current_mode)-1);
                calib_state = CALIB_IDLE;
                steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
            }
            // 2. ENABLE & STAND UP: Power on motor drivers & raise platform 50mm to center
            // Preserve learned persistent spatial level map from NVS!
            else if (strcmp(type->valuestring, "enable_standup") == 0) {
                steppers_enable_and_standup(step_mult);
                strncpy(system_state, "ready", sizeof(system_state)-1);
                strncpy(current_mode, "manual", sizeof(current_mode)-1);
                z_height_offset = 0.0f;
                manual_tilt_x = 0.0f;
                manual_tilt_y = 0.0f;
                auto_tilt_x = spatial_sectors[0].bias_tx;
                auto_tilt_y = spatial_sectors[0].bias_ty;
                target_x_mm = 0.0f;
                target_y_mm = 0.0f;
                integral_err_x = 0.0f;
                integral_err_y = 0.0f;
                ml_model.g_bias[0] = spatial_sectors[0].bias_tx;
                ml_model.g_bias[1] = spatial_sectors[0].bias_ty;
                ball_vel_x = 0.0f;
                ball_vel_y = 0.0f;
                prev_ball_valid = false;
                calib_state = CALIB_IDLE;
                strncpy(current_path, "center", sizeof(current_path)-1);
                path_needs_sync = true;
                steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
            }
            // 3. DISABLE MOTORS: Smoothly park to HOME_POSITION (-50mm) then cut coil current
            else if (strcmp(type->valuestring, "disable") == 0) {
                if (level_map_dirty) {
                    level_map_dirty = false;
                    ml_model_save_nvs();
                }
                strncpy(system_state, "idle", sizeof(system_state)-1);
                strncpy(current_mode, "manual", sizeof(current_mode)-1);
                calib_state = CALIB_IDLE;
                steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
                steppers_disable();
            }
            // 4. REBOOT / RESTART CONTROLLER: Smoothly park platform to bottom before rebooting!
            else if (strcmp(type->valuestring, "restart") == 0) {
                if (level_map_dirty) {
                    level_map_dirty = false;
                    ml_model_save_nvs();
                }
                strncpy(system_state, "restarting", sizeof(system_state)-1);
                steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
                steppers_disable();
                xTaskCreate(restart_worker_task, "restart_worker", 2048, NULL, 5, NULL);
            }
            // 5. PLATFORM LEVELING & TRIM CALIBRATION
            else if (strcmp(type->valuestring, "trim_adjust") == 0) {
                cJSON *m1 = cJSON_GetObjectItem(json, "m1");
                cJSON *m2 = cJSON_GetObjectItem(json, "m2");
                cJSON *m3 = cJSON_GetObjectItem(json, "m3");
                cJSON *tx = cJSON_GetObjectItem(json, "tx");
                cJSON *ty = cJSON_GetObjectItem(json, "ty");
                int32_t v1 = m1 ? (int32_t)m1->valuedouble : 0;
                int32_t v2 = m2 ? (int32_t)m2->valuedouble : 0;
                int32_t v3 = m3 ? (int32_t)m3->valuedouble : 0;
                float vtx = tx ? (float)tx->valuedouble : 0.0f;
                float vty = ty ? (float)ty->valuedouble : 0.0f;
                steppers_set_trims(v1, v2, v3, vtx, vty);
            }
            else if (strcmp(type->valuestring, "trim_save") == 0) {
                steppers_save_trims();
            }
            else if (strcmp(type->valuestring, "trim_reset") == 0) {
                steppers_set_trims(0, 0, 0, 0.0f, 0.0f);
                steppers_save_trims();
            }
            // 5B. CONTROLLER ARCHITECTURE MODE (ADAPTIVE ML VS CLASSIC PID)
            else if (strcmp(type->valuestring, "ctrl_mode") == 0) {
                cJSON *m = cJSON_GetObjectItem(json, "mode");
                if (m && m->valuestring) {
                    adaptive_mode = (strcmp(m->valuestring, "adaptive") == 0);
                    ESP_LOGI("ROBOT_CTRL", "Controller mode switched to: %s", adaptive_mode ? "ADAPTIVE ML" : "CLASSIC PID");
                }
            }
            // 6. PID & VELOCITY DAMPING CONTROLLER TUNING
            else if (strcmp(type->valuestring, "pid_params") == 0) {
                cJSON *kp = cJSON_GetObjectItem(json, "kp");
                cJSON *ki = cJSON_GetObjectItem(json, "ki");
                cJSON *kd = cJSON_GetObjectItem(json, "kd");
                cJSON *mt = cJSON_GetObjectItem(json, "max_tilt");
                cJSON *ix = cJSON_GetObjectItem(json, "inv_x");
                cJSON *iy = cJSON_GetObjectItem(json, "inv_y");
                cJSON *rot = cJSON_GetObjectItem(json, "rot");
                cJSON *sxy = cJSON_GetObjectItem(json, "swap_xy");
                if (kp) pid_kp = (float)kp->valuedouble;
                if (ki) pid_ki = (float)ki->valuedouble;
                if (kd) pid_kd = (float)kd->valuedouble;
                if (mt) pid_max_tilt = (float)mt->valuedouble;
                if (ix) invert_x = cJSON_IsTrue(ix);
                if (iy) invert_y = cJSON_IsTrue(iy);
                if (sxy) swap_xy = cJSON_IsTrue(sxy);
                if (rot) cam_rotation = rot->valueint;
                save_cam_config_nvs();
            }
            // 7. CAMERA ORIENTATION & AXIS INVERSION
            else if (strcmp(type->valuestring, "cam_orient") == 0) {
                cJSON *rot = cJSON_GetObjectItem(json, "rot");
                cJSON *ix = cJSON_GetObjectItem(json, "inv_x");
                cJSON *iy = cJSON_GetObjectItem(json, "inv_y");
                cJSON *sxy = cJSON_GetObjectItem(json, "swap_xy");
                if (rot) cam_rotation = rot->valueint;
                if (ix) invert_x = cJSON_IsTrue(ix);
                if (iy) invert_y = cJSON_IsTrue(iy);
                if (sxy) swap_xy = cJSON_IsTrue(sxy);
                save_cam_config_nvs();
            }

            // 8. MACHINE LEARNING: AUTO-LEARN ALIGNMENT ROUTINE
            else if (strcmp(type->valuestring, "learn_alignment") == 0) {
                if (strcmp(system_state, "ready") == 0) {
                    calib_state = CALIB_START;
                    calib_timer = esp_timer_get_time();
                    strncpy(calib_status_msg, "Calibrating alignment...", sizeof(calib_status_msg)-1);
                }
            }
            // 9. SMART AUTO-LEVEL (Measure & Save Neutral Surface Equilibrium)
            else if (strcmp(type->valuestring, "smart_level") == 0) {
                if (strcmp(system_state, "ready") == 0) {
                    int32_t tm1=0, tm2=0, tm3=0;
                    float ttx=0.0f, tty=0.0f;
                    steppers_get_trims(&tm1, &tm2, &tm3, &ttx, &tty);
                    // Only fold the learned equilibrium bias (NEVER instantaneous dynamic PD auto_tilt!)
                    float eq_dx = spatial_sectors[0].bias_tx;
                    float eq_dy = spatial_sectors[0].bias_ty;
                    for (int i = 0; i < 9; i++) {
                        spatial_sectors[i].bias_tx -= eq_dx;
                        spatial_sectors[i].bias_ty -= eq_dy;
                    }
                    float new_tx = ttx + eq_dx;
                    float new_ty = tty + eq_dy;
                    steppers_set_trims(tm1, tm2, tm3, new_tx, new_ty);
                    steppers_save_trims();
                    ml_model.g_bias[0] = spatial_sectors[0].bias_tx;
                    ml_model.g_bias[1] = spatial_sectors[0].bias_ty;
                    auto_tilt_x = spatial_sectors[0].bias_tx;
                    auto_tilt_y = spatial_sectors[0].bias_ty;
                    integral_err_x = 0.0f;
                    integral_err_y = 0.0f;
                    snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg), "Smart Auto-Level locked to learned equilibrium");
                    snprintf(calib_status_msg, sizeof(calib_status_msg), "Auto-Leveled (tx=%.2f, ty=%.2f)", new_tx, new_ty);
                    spatial_sectors_save_nvs();
                    ml_model_save_nvs();
                }
            }
            else if (strcmp(type->valuestring, "ml_save") == 0) {
                ml_model_save_nvs();
                spatial_sectors_save_nvs();
            }
            else if (strcmp(type->valuestring, "ml_reset") == 0) {
                ml_model_reset();
            }
            // 10. MANUAL DIRECTIONAL TILT TEST (Visual Verification)
            else if (strcmp(type->valuestring, "test_tilt") == 0) {
                cJSON *dir = cJSON_GetObjectItem(json, "dir");
                if (dir && dir->valuestring && strcmp(system_state, "ready") == 0) {
                    test_tilt_tx = 0.0f;
                    test_tilt_ty = 0.0f;
                    if (strcmp(dir->valuestring, "right") == 0) test_tilt_tx = +2.5f;
                    else if (strcmp(dir->valuestring, "left") == 0) test_tilt_tx = -2.5f;
                    else if (strcmp(dir->valuestring, "rear") == 0) test_tilt_ty = +2.5f;
                    else if (strcmp(dir->valuestring, "front") == 0) test_tilt_ty = -2.5f;

                    calib_state = CALIB_TEST_TILT;
                    calib_timer = esp_timer_get_time();
                    snprintf(calib_status_msg, sizeof(calib_status_msg), "Testing %s tilt...", dir->valuestring);
                }
            }
            // 11. AUTONOMOUS PATH SELECTION (Keep Center, Circle, Triangle, Square, Figure-8, Star, Spiral)
            // Keep learned integral/level equilibrium intact so orbits never drift off-center!
            else if (strcmp(type->valuestring, "auto_path") == 0 || strcmp(type->valuestring, "path") == 0) {
                cJSON *p = cJSON_GetObjectItem(json, "path");
                cJSON *r = cJSON_GetObjectItem(json, "radius");
                cJSON *s = cJSON_GetObjectItem(json, "speed");
                if (p && p->valuestring) {
                    if (strcmp(current_path, p->valuestring) != 0) {
                        strncpy(current_path, p->valuestring, sizeof(current_path)-1);
                        path_needs_sync = true;
                        path_wp_idx = 0;
                    }
                    if (strcmp(current_path, "center") == 0) {
                        target_x_mm = 0.0f;
                        target_y_mm = 0.0f;
                    }
                }
                if (r && r->valuedouble > 5.0) path_radius_mm = (float)r->valuedouble;
                if (s && s->valuedouble > 0.1) path_speed_factor = (float)s->valuedouble;
            }
            // 12. CONTROLLER MODE (Adaptive ML vs Classic PID)
            else if (strcmp(type->valuestring, "ctrl_mode") == 0) {
                cJSON *m = cJSON_GetObjectItem(json, "mode");
                if (m && m->valuestring) {
                    adaptive_mode = (strcmp(m->valuestring, "adaptive") == 0);
                }
            }
            // 13. SET COLOR RANGE (Ball Detection Thresholds)
            else if (strcmp(type->valuestring, "set_color") == 0 || strcmp(type->valuestring, "color_range") == 0) {
                cJSON *h0 = cJSON_GetObjectItem(json, "h0");
                cJSON *h1 = cJSON_GetObjectItem(json, "h1");
                cJSON *s0 = cJSON_GetObjectItem(json, "s0");
                cJSON *s1 = cJSON_GetObjectItem(json, "s1");
                cJSON *v0 = cJSON_GetObjectItem(json, "v0");
                cJSON *v1 = cJSON_GetObjectItem(json, "v1");
                cJSON *ma = cJSON_GetObjectItem(json, "min_area");
                if (h0) active_color.h0 = h0->valueint;
                if (h1) active_color.h1 = h1->valueint;
                if (s0) active_color.s0 = s0->valueint;
                if (s1) active_color.s1 = s1->valueint;
                if (v0) active_color.v0 = v0->valueint;
                if (v1) active_color.v1 = v1->valueint;
                if (ma) active_color.min_area = ma->valueint;
                save_color_config_nvs();
            }
            // 14. MANUAL STEERING (Virtual Joystick Tilt & Z-height)
            else if (strcmp(type->valuestring, "manual_move") == 0) {
                cJSON *tx = cJSON_GetObjectItem(json, "tx");
                cJSON *ty = cJSON_GetObjectItem(json, "ty");
                cJSON *z  = cJSON_GetObjectItem(json, "z");
                if (tx) manual_tilt_x = (float)tx->valuedouble;
                if (ty) manual_tilt_y = (float)ty->valuedouble;
                if (z)  z_height_offset = (float)z->valuedouble;
                if (strcmp(current_mode, "manual") == 0) {
                    steppers_set_motion_command(system_state, current_mode, manual_tilt_x, manual_tilt_y, z_height_offset, step_mult);
                }
            }
            // 15. OPERATING MODE SWITCH (Manual, Auto Balance, and Closed-Loop Trick Shortcuts)
            else if (strcmp(type->valuestring, "mode_switch") == 0 || strcmp(type->valuestring, "mode") == 0) {
                cJSON *m = cJSON_GetObjectItem(json, "mode");
                if (!m) m = cJSON_GetObjectItem(json, "value");
                if (m && m->valuestring) {
                    if (strcmp(m->valuestring, "level") == 0) {
                        strncpy(current_mode, "manual", sizeof(current_mode)-1);
                        manual_tilt_x = 0.0f;
                        manual_tilt_y = 0.0f;
                        auto_tilt_x = 0.0f;
                        auto_tilt_y = 0.0f;
                        z_height_offset = 0.0f;
                        steppers_set_motion_command(system_state, current_mode, 0.0f, 0.0f, 0.0f, step_mult);
                    } else if (strcmp(m->valuestring, "circle") == 0 ||
                               strcmp(m->valuestring, "spiral") == 0 ||
                               strcmp(m->valuestring, "figure8") == 0 ||
                               strcmp(m->valuestring, "square") == 0 ||
                               strcmp(m->valuestring, "triangle") == 0 ||
                               strcmp(m->valuestring, "star") == 0) {
                        // Route top-panel trick buttons directly into closed-loop vision-guided trick tracking!
                        strncpy(current_mode, "auto", sizeof(current_mode)-1);
                        strncpy(current_path, m->valuestring, sizeof(current_path)-1);
                        path_needs_sync = true;
                        path_wp_idx = 0;
                        steppers_set_motion_command(system_state, current_mode, auto_tilt_x, auto_tilt_y, z_height_offset, step_mult);
                    } else {
                        strncpy(current_mode, m->valuestring, sizeof(current_mode)-1);
                        if (strcmp(current_mode, "auto") == 0) {
                            path_needs_sync = true;
                            path_wp_idx = 0;
                            steppers_set_motion_command(system_state, current_mode, auto_tilt_x, auto_tilt_y, z_height_offset, step_mult);
                        } else {
                            prev_ball_valid = false;
                            auto_tilt_x = 0.0f;
                            auto_tilt_y = 0.0f;
                            steppers_set_motion_command(system_state, current_mode, manual_tilt_x, manual_tilt_y, z_height_offset, step_mult);
                        }
                    }
                    ESP_LOGI("ROBOT_CTRL", "Mode changed to: %s (path=%s)", current_mode, current_path);
                }
            }
            // 16. Z-HEIGHT DIRECT COMMAND
            else if (strcmp(type->valuestring, "z_height") == 0) {
                cJSON *v = cJSON_GetObjectItem(json, "value");
                if (!v) v = cJSON_GetObjectItem(json, "z");
                if (v) z_height_offset = (float)v->valuedouble;
                steppers_set_motion_command(system_state, current_mode,
                    (strcmp(current_mode, "auto") == 0) ? auto_tilt_x : manual_tilt_x,
                    (strcmp(current_mode, "auto") == 0) ? auto_tilt_y : manual_tilt_y,
                    z_height_offset, step_mult);
            }
            // 17. STEP MULTIPLIER DIRECT COMMAND
            else if (strcmp(type->valuestring, "step_mult") == 0) {
                cJSON *v = cJSON_GetObjectItem(json, "value");
                if (v && v->valuedouble > 0.0f) step_mult = (float)v->valuedouble;
            }
            // 18. SETPOINT TARGET POSITION
            else if (strcmp(type->valuestring, "setpoint") == 0) {
                cJSON *x = cJSON_GetObjectItem(json, "x");
                cJSON *y = cJSON_GetObjectItem(json, "y");
                if (x) target_x_mm = (float)x->valuedouble;
                if (y) target_y_mm = (float)y->valuedouble;
                // Hold this point. (Previously the path stayed "center" and the
                // control loop overwrote the clicked target with (0,0) every cycle.)
                strncpy(current_path, "free", sizeof(current_path) - 1);
                ESP_LOGI("ROBOT_CTRL", "Setpoint -> (%.1f, %.1f) mm", target_x_mm, target_y_mm);
            }
            // 18b. CALIBRATE PLATE CENTER: ball is resting at the PHYSICAL center
            else if (strcmp(type->valuestring, "calib_center") == 0) {
                if (current_ball.found) {
                    plate_cx = ball_raw_x;
                    plate_cy = ball_raw_y;
                    save_cam_config_nvs();
                    integral_err_x = 0.0f;
                    integral_err_y = 0.0f;
                    prev_ball_valid = false;
                    snprintf(calib_status_msg, sizeof(calib_status_msg), "Plate center set (%.3f, %.3f)", plate_cx, plate_cy);
                    snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg), "Plate center calibrated at camera (%.3f, %.3f)", plate_cx, plate_cy);
                    ESP_LOGI("ROBOT_CAL", "Plate center calibrated: nx=%.4f ny=%.4f", plate_cx, plate_cy);
                } else {
                    snprintf(calib_status_msg, sizeof(calib_status_msg), "Center calib failed: ball not visible");
                }
            }
            // 18c. SET PLATE BOUNDS & SHAPE (Square or Round calibration from Live View)
            else if (strcmp(type->valuestring, "set_plate_bounds") == 0) {
                cJSON *j_cx = cJSON_GetObjectItem(json, "cx");
                cJSON *j_cy = cJSON_GetObjectItem(json, "cy");
                cJSON *j_shape = cJSON_GetObjectItem(json, "shape");
                cJSON *j_width = cJSON_GetObjectItem(json, "width_mm");
                cJSON *j_pxmm = cJSON_GetObjectItem(json, "px_per_mm");

                if (j_cx) plate_cx = (float)j_cx->valuedouble;
                if (j_cy) plate_cy = (float)j_cy->valuedouble;
                if (j_shape && j_shape->valuestring) {
                    if (strcmp(j_shape->valuestring, "square") == 0) plate_shape = 1;
                    else plate_shape = 0;
                }
                if (j_width && j_width->valuedouble > 30.0) {
                    plate_width_mm = (float)j_width->valuedouble;
                }
                if (j_pxmm && j_pxmm->valuedouble > 0.1) {
                    cam_px_per_mm = (float)j_pxmm->valuedouble;
                    cam_mm_per_ny = 120.0f / cam_px_per_mm;
                    cam_mm_per_nx = 160.0f / cam_px_per_mm;
                }
                save_cam_config_nvs();
                integral_err_x = 0.0f;
                integral_err_y = 0.0f;
                prev_ball_valid = false;
                snprintf(calib_status_msg, sizeof(calib_status_msg), "%s plate saved (%.3f, %.3f)",
                         plate_shape ? "Square" : "Round", plate_cx, plate_cy);
                snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg), "Platform edges calibrated (%s %.0fmm)",
                         plate_shape ? "Square" : "Round", plate_width_mm);
                ESP_LOGI("ROBOT_CAL", "Plate bounds set: shape=%d cx=%.4f cy=%.4f w=%.1f pxmm=%.3f",
                         plate_shape, plate_cx, plate_cy, plate_width_mm, cam_px_per_mm);
            }
            // 19. PATH PARAMETERS (Diameter & Speed)
            else if (strcmp(type->valuestring, "path_params") == 0) {
                cJSON *dia = cJSON_GetObjectItem(json, "dia");
                cJSON *spd = cJSON_GetObjectItem(json, "speed");
                if (dia) path_radius_mm = (float)dia->valuedouble / 2.0f;
                if (spd) path_speed_factor = (float)spd->valuedouble;
            }
            // 20. SET KINEMATIC DECOUPLING COUPLING ANGLE
            else if (strcmp(type->valuestring, "set_rot") == 0 || strcmp(type->valuestring, "coupling_angle") == 0) {
                cJSON *rot = cJSON_GetObjectItem(json, "rot");
                if (!rot) rot = cJSON_GetObjectItem(json, "angle");
                if (rot) {
                    ml_model.theta_rad = (float)rot->valuedouble * (float)M_PI / 180.0f;
                    ml_model_save_nvs();
                    ESP_LOGI("ROBOT_ML", "Coupling angle set to: %.1f deg", rot->valuedouble);
                }
            }
        }
        cJSON_Delete(json);
    }
    return httpd_resp_sendstr(req, "OK");
}

void process_vision_frame(const uint8_t *fb, size_t len, int width, int height, uint32_t format) {
    if (!fb || width <= 1 || height <= 1) return;
    current_width = width;
    current_height = height;
    current_format = format;

    int64_t now = esp_timer_get_time();
    // Fast direct (x,y) extraction from sensor buffer without copying 153KB preview buffers!
    color_range_t c = active_color;
    detection_t d = detect_ball_direct(fb, width, height, c);

    // In 'auto' mode, throttle preview encoding to 1 FPS max so 98%+ of CPU & Wi-Fi goes to 45Hz (x,y) tracking!
    int64_t min_enc_interval = (strcmp(current_mode, "auto") == 0) ? 1000000 : 220000;
    bool want_preview = (latest_jpeg_size == 0) ||
                        ((now - last_preview_req_time < 1200000) && (now - last_preview_enc_time >= min_enc_interval));
    encode_preview_this_frame = want_preview;
    if (want_preview) {
        for(int y = 0; y < PREVIEW_H; y++) {
            size_t src_y = (size_t)y * height / PREVIEW_H;
            size_t src_row = src_y * width;
            int dst_row = y * PREVIEW_W;
            for(int x = 0; x < PREVIEW_W; x++) {
                size_t src_x = (size_t)x * width / PREVIEW_W;
                size_t src = (src_row + src_x) * 2;
                int dst = (dst_row + x) * 2;
                sample_buf[dst]     = fb[src];
                sample_buf[dst + 1] = fb[src + 1];
            }
        }
    }

    static int64_t fps_window_start = 0;
    static unsigned fps_window_count = 0;
    fps_window_count++;
    if (fps_window_start == 0) fps_window_start = now;
    else if (now - fps_window_start >= 1000000) {
        cam_track_fps = (unsigned)((fps_window_count * 1000000ULL) / (uint64_t)(now - fps_window_start));
        fps_window_count = 0;
        fps_window_start = now;
    }

    if (vision_lock) {
        xSemaphoreTake(vision_lock, portMAX_DELAY);
        current_ball = d;
        if (d.found) {
            ball_raw_x = d.x;
            ball_raw_y = d.y;
        }
        last_frame_time = now;
        total_frames++;
        xSemaphoreGive(vision_lock);
    }
}

// ============================================================================
// ON-CHIP 2-AXIS LAG-COMPENSATED KALMAN FILTER + UNFLATNESS OBSERVER
// Trained on 1,388 live hardware frames (G_eff = 95.0 mm/s^2/deg, tau_act = 85ms).
// Eliminates multi-frame innovation velocity windup and actuator-lag bias drift.
// ============================================================================
typedef struct {
    float p;             // Filtered ball position (mm)
    float v;             // Filtered ball velocity (mm/s)
    float p_anchor;      // 0.28s macro position anchor (mm, immune to 1px jitter & tilt parallax)
    float vm;            // True macro displacement velocity (mm/s)
    float last_z;        // Previous camera position measurement (mm)
    float phys_tilt;     // Lag-compensated physical plate tilt (deg)
    float a_est;         // Filtered actual ball acceleration (mm/s^2)
    float a_unflat;      // Residual acceleration due to platform unflatness (mm/s^2)
    float last_a_model;  // Model-predicted acceleration (mm/s^2)
    bool  initialized;
} kalman_state_t;

static kalman_state_t kf_x = {0};
static kalman_state_t kf_y = {0};

static void kalman_reset(kalman_state_t *kf, float p0) {
    kf->p = p0;
    kf->v = 0.0f;
    kf->p_anchor = p0;
    kf->vm = 0.0f;
    kf->last_z = p0;
    kf->phys_tilt = 0.0f;
    kf->a_est = 0.0f;
    kf->a_unflat = 0.0f;
    kf->last_a_model = 0.0f;
    kf->initialized = true;
}

static void kalman_predict(kalman_state_t *kf, float eff_tilt_deg, float dt, bool dead_reckon) {
    if (!kf->initialized) return;
    if (dt <= 0.001f || dt > 0.2f) dt = 0.020f;

    // Track physical stepper platform tilt (tau_act = 35ms with analytical braking servo)
    float alpha_act = dt / (0.035f + dt);
    kf->phys_tilt += alpha_act * (eff_tilt_deg - kf->phys_tilt);

    const float G = 93.0f;
    const float c = 0.25f;
    float coul = (fabsf(kf->v) > 3.0f) ? (-0.15f * G * ((kf->v > 0.0f) ? 1.0f : -1.0f)) : 0.0f;
    kf->last_a_model = G * kf->phys_tilt + coul - c * kf->v;

    if (dead_reckon) {
        kf->p += kf->v * dt;
        kf->v *= 0.94f;
    } else {
        kf->v *= 0.995f;
    }
    if (kf->v >  350.0f) kf->v =  350.0f;
    if (kf->v < -350.0f) kf->v = -350.0f;

    // 0.25s macro position anchor & macro velocity
    float alpha_anc = dt / (0.25f + dt);
    kf->p_anchor += alpha_anc * (kf->p - kf->p_anchor);
    kf->vm = (kf->p - kf->p_anchor) / 0.25f;
}

static void kalman_update(kalman_state_t *kf, float z_meas, float dt_cam, float eff_tilt_deg) {
    if (!kf->initialized) {
        kalman_reset(kf, z_meas);
        return;
    }
    if (dt_cam < 0.015f) dt_cam = 0.015f;
    if (dt_cam > 0.200f) dt_cam = 0.200f;

    // Sub-pixel refined camera position -> linear, zero-deadband optical velocity
    float dz = z_meas - kf->last_z;
    kf->last_z = z_meas;
    float v_opt = dz / dt_cam;
    if (v_opt >  320.0f) v_opt =  320.0f;
    if (v_opt < -320.0f) v_opt = -320.0f;

    float v_prev = kf->v;
    float alpha_v = dt_cam / (0.022f + dt_cam);
    float alpha_p = dt_cam / (0.005f + dt_cam);
    kf->v = (1.0f - alpha_v) * kf->v + alpha_v * v_opt;
    kf->p = (1.0f - alpha_p) * kf->p + alpha_p * z_meas;

    if (kf->v >  320.0f) kf->v =  320.0f;
    if (kf->v < -320.0f) kf->v = -320.0f;

    float a_obs = (kf->v - v_prev) / dt_cam;
    if (a_obs >  400.0f) a_obs =  400.0f;
    if (a_obs < -400.0f) a_obs = -400.0f;
    kf->a_est += 0.35f * (a_obs - kf->a_est);

    if (fabsf(eff_tilt_deg - kf->phys_tilt) < 0.30f && fabsf(kf->vm) >= 3.5f && fabsf(kf->v) < 85.0f) {
        kf->a_unflat += 0.25f * ((kf->a_est - kf->last_a_model) - kf->a_unflat);
    } else {
        kf->a_unflat *= 0.85f;
    }
}

// ============================================================================
// CONTINUOUS C1/C2 PARAMETRIC & QUADRATIC-BEZIER TRICK TRAJECTORY ENGINE
// Matches exact geometric overlays rendered in Web UI while guaranteeing
// physically feasible parabolic turns at polygon/pentagram corners.
// ============================================================================
static void eval_trick_curve(const char *path, float s, float R,
                             float *px, float *py, float *period_out, float *ds_dt_base) {
    if (strcmp(path, "circle") == 0) {
        *period_out = 2.0f * (float)M_PI;
        *ds_dt_base = 0.88f;
        *px = R * cosf(s);
        *py = R * sinf(s);
    } else if (strcmp(path, "figure8") == 0) {
        // Exact Bernoulli Lemniscate matching Web UI overlay
        *period_out = 2.0f * (float)M_PI;
        *ds_dt_base = 0.72f;
        float cs = cosf(s);
        float sn = sinf(s);
        float denom = 1.0f + cs * cs;
        *px = (R * 1.15f) * sn / denom;
        *py = (R * 1.30f) * sn * cs / denom;
    } else if (strcmp(path, "spiral") == 0) {
        // Exact 7*pi Breathing Spiral matching Web UI overlay
        *period_out = 7.0f * (float)M_PI;
        float r_frac = 0.26f + 0.74f * (0.5f - 0.5f * cosf(s * (2.0f / 7.0f)));
        float r = R * r_frac;
        *ds_dt_base = 0.92f / (0.55f + 0.50f * r_frac);
        *px = r * cosf(s);
        *py = r * sinf(s);
    } else {
        // C1 Quadratic-Bezier Rounded Polygon / Pentagram Star (square, triangle, star)
        int N = 4;
        float vx[5], vy[5];
        float c = 0.20f;
        float v_straight = 26.0f;

        if (strcmp(path, "triangle") == 0) {
            N = 3;
            vx[0] = 0.0f;            vy[0] = R;
            vx[1] = -0.8660254f * R; vy[1] = -0.5f * R;
            vx[2] =  0.8660254f * R; vy[2] = -0.5f * R;
            c = 0.20f;
            v_straight = 25.0f;
        } else if (strcmp(path, "star") == 0) {
            N = 5;
            static const int STAR_ORDER[5] = {0, 2, 4, 1, 3};
            for (int k = 0; k < 5; k++) {
                float ang = 0.5f * (float)M_PI + (float)STAR_ORDER[k] * (2.0f * (float)M_PI / 5.0f);
                vx[k] = R * cosf(ang);
                vy[k] = R * sinf(ang);
            }
            c = 0.18f;
            v_straight = 26.0f;
        } else {
            // Default "square"
            N = 4;
            float L = R * 0.90f;
            vx[0] = -L; vy[0] = -L;
            vx[1] =  L; vy[1] = -L;
            vx[2] =  L; vy[2] =  L;
            vx[3] = -L; vy[3] =  L;
            c = 0.20f;
            v_straight = 26.0f;
        }

        *period_out = (float)N;
        float edge_dx = vx[1] - vx[0];
        float edge_dy = vy[1] - vy[0];
        float edge_len = fmaxf(12.0f, sqrtf(edge_dx * edge_dx + edge_dy * edge_dy));
        *ds_dt_base = v_straight / edge_len;

        float sw = fmodf(s, (float)N);
        if (sw < 0.0f) sw += (float)N;
        int k = (int)floorf(sw);
        if (k >= N) k = N - 1;
        float u = sw - (float)k;

        int k1 = (k + 1) % N;
        int k2 = (k + 2) % N;

        float ax = (1.0f - c) * vx[k]  + c * vx[k1];
        float ay = (1.0f - c) * vy[k]  + c * vy[k1];
        float bx = c * vx[k]  + (1.0f - c) * vx[k1];
        float by = c * vy[k]  + (1.0f - c) * vy[k1];
        float nx = (1.0f - c) * vx[k1] + c * vx[k2];
        float ny = (1.0f - c) * vy[k1] + c * vy[k2];

        float straight_u = 1.0f - 2.0f * c;
        if (u < straight_u) {
            float f = u / straight_u;
            *px = ax + f * (bx - ax);
            *py = ay + f * (by - ay);
        } else {
            float t = (u - straight_u) / (2.0f * c);
            float omt = 1.0f - t;
            *px = omt * omt * bx + 2.0f * omt * t * vx[k1] + t * t * nx;
            *py = omt * omt * by + 2.0f * omt * t * vy[k1] + t * t * ny;
        }
    }
}

static void control_task(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_time = esp_timer_get_time();

    static float prev_eff_tx = 0.0f, prev_eff_ty = 0.0f;
    static float prev_a_obs_x = 0.0f, prev_a_obs_y = 0.0f;

    while (1) {
        int64_t now = esp_timer_get_time();
        float dt = (now - last_time) / 1000000.0f;
        if (dt <= 0.001f || dt > 0.5f) dt = 0.020f;
        last_time = now;

        // 1. Effective tilt for physics prediction (tilt relative to learned equilibrium)
        float cur_lvl_x = 0.0f, cur_lvl_y = 0.0f;
        float dir_brk_mult = 1.00f, dir_max_spd = 42.0f;
        if (adaptive_mode) {
            level_map_eval_params(ball_pos_x, ball_pos_y, &cur_lvl_x, &cur_lvl_y, &dir_brk_mult, &dir_max_spd);
        }
        float eff_tilt_x = (strcmp(current_mode, "auto") == 0) ? (auto_tilt_x - cur_lvl_x) : manual_tilt_x;
        float eff_tilt_y = (strcmp(current_mode, "auto") == 0) ? (auto_tilt_y - cur_lvl_y) : manual_tilt_y;

        detection_t b = {0};
        int64_t f_time = 0;
        if (vision_lock) {
            xSemaphoreTake(vision_lock, portMAX_DELAY);
            b = current_ball;
            f_time = last_frame_time;
            xSemaphoreGive(vision_lock);
        }
        bool fresh = (f_time != 0) && (now - f_time < 500000); // 500ms timeout
        static int64_t last_f_time_fused = 0;
        bool is_new_frame = (f_time != 0) && (f_time != last_f_time_fused);
        float dt_cam = dt;
        if (is_new_frame) {
            if (last_f_time_fused != 0) {
                dt_cam = (float)(f_time - last_f_time_fused) / 1000000.0f;
            }
            last_f_time_fused = f_time;
        }

        static int outlier_count = 0;
        static int drop_count = 0;

        float rx = 0.0f, ry = 0.0f;
        if (fresh && b.found) {
            ball_raw_x = b.x;
            ball_raw_y = b.y;

            float cx = (b.x - plate_cx) * CAM_MM_PER_NX;
            float cy = -(b.y - plate_cy) * CAM_MM_PER_NY;

            if (invert_x) cx = -cx;
            if (invert_y) cy = -cy;

            if (swap_xy) {
                float tmp = cx;
                cx = cy;
                cy = tmp;
            }

            rx = cx;
            ry = cy;
            if (cam_rotation == 90) {
                rx = -cy;
                ry =  cx;
            } else if (cam_rotation == 180) {
                rx = -cx;
                ry = -cy;
            } else if (cam_rotation == 270) {
                rx =  cy;
                ry = -cx;
            }

            if (adaptive_mode && fabsf(ml_model.theta_rad) > 0.001f) {
                float cos_th = cosf(-ml_model.theta_rad);
                float sin_th = sinf(-ml_model.theta_rad);
                float dec_x = cos_th * rx - sin_th * ry;
                float dec_y = sin_th * rx + cos_th * ry;
                rx = dec_x;
                ry = dec_y;
            }

            // Reject detections outside the physical acrylic plate boundary
            float plate_bound = fmaxf(84.0f, plate_width_mm * 0.54f);
            if (fabsf(rx) > plate_bound || fabsf(ry) > plate_bound) {
                b.found = false;
            }
        }

        if (fresh && b.found) {
            drop_count = 0;
            if (!kf_x.initialized || !kf_y.initialized) {
                kalman_reset(&kf_x, rx);
                kalman_reset(&kf_y, ry);
                outlier_count = 0;
            } else if (is_new_frame) {
                float dist_jump = sqrtf(powf(rx - kf_x.last_z, 2) + powf(ry - kf_y.last_z, 2));
                if (dist_jump > 115.0f) {
                    outlier_count++;
                    if (outlier_count < 2) {
                        rx = kf_x.last_z;
                        ry = kf_y.last_z;
                    } else {
                        kf_x.p = rx;
                        kf_y.p = ry;
                        kf_x.last_z = rx;
                        kf_y.last_z = ry;
                        outlier_count = 0;
                    }
                } else {
                    outlier_count = 0;
                }
            }

            kalman_predict(&kf_x, eff_tilt_x, dt, false);
            kalman_predict(&kf_y, eff_tilt_y, dt, false);

            if (is_new_frame) {
                kalman_update(&kf_x, rx, dt_cam, eff_tilt_x);
                kalman_update(&kf_y, ry, dt_cam, eff_tilt_y);
            }

            prev_ball_x = kf_x.p;
            prev_ball_y = kf_y.p;
            prev_ball_valid = true;
            ball_pos_x = kf_x.p;
            ball_pos_y = kf_y.p;
            ball_vel_x = kf_x.v;
            ball_vel_y = kf_y.v;
            current_spatial_sector = get_spatial_sector(kf_x.p, kf_y.p);
        } else {
            drop_count++;
            if (drop_count <= 12 && kf_x.initialized && kf_y.initialized) {
                kalman_predict(&kf_x, eff_tilt_x, dt, true);
                kalman_predict(&kf_y, eff_tilt_y, dt, true);
                ball_pos_x = kf_x.p;
                ball_pos_y = kf_y.p;
                ball_vel_x = kf_x.v;
                ball_vel_y = kf_y.v;
            } else {
                prev_ball_valid = false;
                kf_x.initialized = false;
                kf_y.initialized = false;
                ball_vel_x = 0.0f;
                ball_vel_y = 0.0f;
            }
        }

        if (strcmp(system_state, "ready") == 0) {
            if (calib_state != CALIB_IDLE) {
                if (calib_state == CALIB_START) {
                    auto_tilt_x = spatial_sectors[0].bias_tx;
                    auto_tilt_y = spatial_sectors[0].bias_ty;
                    if (now - calib_timer > 400000) {
                        calib_start_x = ball_pos_x; calib_start_y = ball_pos_y;
                        calib_state = CALIB_PULSE_X;
                        calib_timer = now;
                    }
                } else if (calib_state == CALIB_PULSE_X) {
                    auto_tilt_x = spatial_sectors[0].bias_tx + 1.8f;
                    auto_tilt_y = spatial_sectors[0].bias_ty;
                    if (now - calib_timer > 550000) {
                        calib_dx_x = ball_pos_x - calib_start_x;
                        calib_dy_x = ball_pos_y - calib_start_y;
                        auto_tilt_x = spatial_sectors[0].bias_tx;
                        auto_tilt_y = spatial_sectors[0].bias_ty;
                        calib_state = CALIB_SETTLE_X;
                        calib_timer = now;
                    }
                } else if (calib_state == CALIB_SETTLE_X) {
                    auto_tilt_x = spatial_sectors[0].bias_tx;
                    auto_tilt_y = spatial_sectors[0].bias_ty;
                    if (now - calib_timer > 500000) {
                        calib_state = CALIB_EVALUATE;
                    }
                } else if (calib_state == CALIB_EVALUATE) {
                    auto_tilt_x = spatial_sectors[0].bias_tx;
                    auto_tilt_y = spatial_sectors[0].bias_ty;
                    float move_dist = sqrtf(calib_dx_x * calib_dx_x + calib_dy_x * calib_dy_x);
                    if (move_dist > 5.0f) {
                        float angle_rad = atan2f(calib_dy_x, calib_dx_x);
                        ml_model.theta_rad += angle_rad;
                        if (ml_model.theta_rad >  0.35f) ml_model.theta_rad =  0.35f;
                        if (ml_model.theta_rad < -0.35f) ml_model.theta_rad = -0.35f;
                        ml_model_save_nvs();
                        snprintf(calib_status_msg, sizeof(calib_status_msg), "Learned Coupling: %.1f deg (dist=%.1fmm)", ml_model.theta_rad * 180.0f / (float)M_PI, move_dist);
                        ESP_LOGI("ROBOT_ML", "Learned coupling angle: %.1f deg (%.3f rad)", ml_model.theta_rad * 180.0f / (float)M_PI, ml_model.theta_rad);
                    } else {
                        snprintf(calib_status_msg, sizeof(calib_status_msg), "Calib failed: ball didn't move (dist=%.1fmm)", move_dist);
                    }
                    calib_state = CALIB_IDLE;
                } else if (calib_state == CALIB_TEST_TILT) {
                    auto_tilt_x = test_tilt_tx;
                    auto_tilt_y = test_tilt_ty;
                    if (now - calib_timer > 1200000) {
                        auto_tilt_x = 0.0f; auto_tilt_y = 0.0f;
                        calib_state = CALIB_IDLE;
                        strncpy(calib_status_msg, "Test tilt completed", sizeof(calib_status_msg)-1);
                    }
                }
                steppers_set_motion_command(system_state, "auto", auto_tilt_x, auto_tilt_y, z_height_offset, step_mult);
            }
            // =================================================================
            // CLOSED-LOOP AUTO BALANCE & CONTINUOUS CONTOUR TRICK CONTROLLER
            // =================================================================
            else if (strcmp(current_mode, "auto") == 0) {
                static int64_t last_ball_seen_us = 0;
                if (fresh && b.found) {
                    last_ball_seen_us = now;
                    float r_center = sqrtf(ball_pos_x * ball_pos_x + ball_pos_y * ball_pos_y);
                    float speed = sqrtf(ball_vel_x * ball_vel_x + ball_vel_y * ball_vel_y);
                    float slew_gap = sqrtf(powf(eff_tilt_x - kf_x.phys_tilt, 2) + powf(eff_tilt_y - kf_y.phys_tilt, 2));

                    // 0. Online Bias-Invariant Camera Rotation Decoupling Learner
                    if (adaptive_mode && is_new_frame) {
                        float ax_obs = kf_x.a_est + 0.25f * ball_vel_x;
                        float ay_obs = kf_y.a_est + 0.25f * ball_vel_y;
                        float du_x = kf_x.phys_tilt - prev_eff_tx;
                        float du_y = kf_y.phys_tilt - prev_eff_ty;
                        float da_x = ax_obs - prev_a_obs_x;
                        float da_y = ay_obs - prev_a_obs_y;
                        float du_mag = sqrtf(du_x * du_x + du_y * du_y);
                        if (du_mag > 0.15f && du_mag < 0.80f && slew_gap < 0.20f && r_center < 50.0f && speed < 55.0f) {
                            float cross = (du_x * da_y - du_y * da_x) / (93.0f * fmaxf(0.05f, du_mag * du_mag));
                            if (cross >  0.20f) cross =  0.20f;
                            if (cross < -0.20f) cross = -0.20f;
                            ml_model.theta_rad += 0.012f * cross * dt_cam;
                            if (ml_model.theta_rad >  0.10f) ml_model.theta_rad =  0.10f;
                            if (ml_model.theta_rad < -0.10f) ml_model.theta_rad = -0.10f;
                        }
                        prev_eff_tx = kf_x.phys_tilt;
                        prev_eff_ty = kf_y.phys_tilt;
                        prev_a_obs_x = ax_obs;
                        prev_a_obs_y = ay_obs;
                    }

                    // 1. Continuous Autonomous Trajectory Generation with Nearest-Point Phase Sync
                    static float path_gate = 1.0f;
                    static float ramp_radius_scale = 1.0f;
                    static char prev_ctrl_path[16] = "";
                    bool is_smooth_orbit = (strcmp(current_path, "circle") == 0 ||
                                            strcmp(current_path, "square") == 0 ||
                                            strcmp(current_path, "triangle") == 0 ||
                                            strcmp(current_path, "star") == 0 ||
                                            strcmp(current_path, "figure8") == 0 ||
                                            strcmp(current_path, "spiral") == 0);

                    float safe_r_cap = (plate_shape == 1) ? fminf(42.0f, plate_width_mm * 0.5f - 34.0f) : 45.0f;
                    if (safe_r_cap < 22.0f) safe_r_cap = 22.0f;
                    float base_orbit_r = fminf(fmaxf(16.0f, path_radius_mm), safe_r_cap);

                    if (path_needs_sync || strcmp(current_path, prev_ctrl_path) != 0) {
                        path_needs_sync = false;
                        strncpy(prev_ctrl_path, current_path, sizeof(prev_ctrl_path) - 1);
                        path_gate = 0.65f;
                        if (is_smooth_orbit) {
                            ramp_radius_scale = fmaxf(0.45f, fminf(1.0f, r_center / base_orbit_r));
                            // Find closest point on the parametric curve to current ball position (zero startup jump!)
                            float period = 2.0f * (float)M_PI, dummy_rate = 1.0f;
                            float tx0 = 0.0f, ty0 = 0.0f;
                            eval_trick_curve(current_path, 0.0f, base_orbit_r * ramp_radius_scale, &tx0, &ty0, &period, &dummy_rate);
                            float best_s = 0.0f;
                            float best_d2 = 1e12f;
                            const int N_SYNC = 64;
                            for (int ks = 0; ks < N_SYNC; ks++) {
                                float cand_s = period * ((float)ks / (float)N_SYNC);
                                float cx_p = 0.0f, cy_p = 0.0f;
                                eval_trick_curve(current_path, cand_s, base_orbit_r * ramp_radius_scale, &cx_p, &cy_p, &period, &dummy_rate);
                                float d2 = (cx_p - ball_pos_x) * (cx_p - ball_pos_x) + (cy_p - ball_pos_y) * (cy_p - ball_pos_y);
                                if (d2 < best_d2) {
                                    best_d2 = d2;
                                    best_s = cand_s;
                                }
                            }
                            path_time = best_s;
                        } else {
                            ramp_radius_scale = 1.0f;
                        }
                    }

                    if (is_smooth_orbit) {
                        if (ramp_radius_scale < 1.0f) {
                            ramp_radius_scale += dt * 0.70f;
                            if (ramp_radius_scale > 1.0f) ramp_radius_scale = 1.0f;
                        }
                    } else {
                        ramp_radius_scale = 1.0f;
                    }

                    float eff_radius_mm = base_orbit_r * ramp_radius_scale;
                    float target_vx = 0.0f, target_vy = 0.0f;
                    float target_ax = 0.0f, target_ay = 0.0f;

                    if (strcmp(current_path, "center") == 0) {
                        target_x_mm = 0.0f;
                        target_y_mm = 0.0f;
                    } else if (strcmp(current_path, "free") == 0) {
                        target_vx = 0.0f;
                        target_vy = 0.0f;
                        target_ax = 0.0f;
                        target_ay = 0.0f;
                    } else if (is_smooth_orbit) {
                        float period = 2.0f * (float)M_PI;
                        float ds_dt_base = 0.85f;
                        float px0 = 0.0f, py0 = 0.0f;
                        eval_trick_curve(current_path, path_time, eff_radius_mm, &px0, &py0, &period, &ds_dt_base);

                        float rate = ds_dt_base * path_speed_factor * path_gate;
                        path_time += dt * rate;
                        if (path_time >= period || path_time < 0.0f) {
                            path_time = fmodf(path_time, period);
                            if (path_time < 0.0f) path_time += period;
                        }

                        // Exact central finite-difference velocity & curvature acceleration along curve
                        float eps = 0.004f * period / (2.0f * (float)M_PI);
                        if (eps < 0.0015f) eps = 0.0015f;
                        float px_m = 0.0f, py_m = 0.0f, px_c = 0.0f, py_c = 0.0f, px_p = 0.0f, py_p = 0.0f, d_p = 0.0f, d_r = 0.0f;
                        eval_trick_curve(current_path, path_time - eps, eff_radius_mm, &px_m, &py_m, &d_p, &d_r);
                        eval_trick_curve(current_path, path_time,       eff_radius_mm, &px_c, &py_c, &d_p, &d_r);
                        eval_trick_curve(current_path, path_time + eps, eff_radius_mm, &px_p, &py_p, &d_p, &d_r);

                        float dx_ds  = (px_p - px_m) / (2.0f * eps);
                        float dy_ds  = (py_p - py_m) / (2.0f * eps);
                        float d2x_ds = (px_p - 2.0f * px_c + px_m) / (eps * eps);
                        float d2y_ds = (py_p - 2.0f * py_c + py_m) / (eps * eps);

                        target_x_mm = px_c;
                        target_y_mm = py_c;
                        target_vx   = dx_ds * rate;
                        target_vy   = dy_ds * rate;
                        target_ax   = d2x_ds * (rate * rate);
                        target_ay   = d2y_ds * (rate * rate);
                    }

                    // 2. Position & relative velocity errors + adaptive rabbit pacing
                    float err_x = ball_pos_x - target_x_mm;
                    float err_y = ball_pos_y - target_y_mm;
                    float dist  = sqrtf(err_x * err_x + err_y * err_y);
                    {
                        // Adaptive contour pacing: virtual rabbit waits right ahead if ball lags > 14mm
                        float want = is_smooth_orbit ? (0.14f + 0.86f * (1.0f - smoothstep_f(14.0f, 34.0f, dist))) : 1.0f;
                        path_gate += 0.18f * (want - path_gate);
                    }
                    float evx       = ball_vel_x - target_vx;
                    float evy       = ball_vel_y - target_vy;
                    float rel_speed = sqrtf(evx * evx + evy * evy);

                    // Exact Physics Feedforward: Curve Banking (a_d / G) + Viscous Drag (mu * v_d / G) + Rolling Friction Drive
                    const float G_PHYS = 93.0f;
                    const float MU_DRAG = 0.25f;
                    float tgt_speed = sqrtf(target_vx * target_vx + target_vy * target_vy);
                    float ux = (tgt_speed > 0.8f) ? (target_vx / tgt_speed) : 0.0f;
                    float uy = (tgt_speed > 0.8f) ? (target_vy / tgt_speed) : 0.0f;
                    float roll_drive = is_smooth_orbit ? (0.16f * smoothstep_f(1.5f, 9.0f, tgt_speed)) : 0.0f;
                    float ff_tx = (target_ax + MU_DRAG * target_vx) / G_PHYS + roll_drive * ux;
                    float ff_ty = (target_ay + MU_DRAG * target_vy) / G_PHYS + roll_drive * uy;

                    // Orthogonal Frenet Cross-Track Confinement (locks ball onto geometric contour)
                    float cross_tx = 0.0f, cross_ty = 0.0f;
                    if (is_smooth_orbit && tgt_speed > 1.0f) {
                        float e_perp  = err_x * (-uy) + err_y * ux;
                        float ev_perp = evx   * (-uy) + evy   * ux;
                        float cross_restore = -0.022f * e_perp - 0.022f * ev_perp;
                        if (cross_restore >  0.65f) cross_restore =  0.65f;
                        if (cross_restore < -0.65f) cross_restore = -0.65f;
                        cross_tx = cross_restore * (-uy);
                        cross_ty = cross_restore * ux;
                    }

                    // Episode / learning state
                    static int trial_start_sector = 0;
                    static bool trial_in_progress = false;
                    static bool trial_came_close = false;
                    static bool trial_overshot = false;
                    static int64_t settled_start_time = 0;
                    static int64_t last_map_save_time = 0;
                    static int64_t last_edge_mistake_time = 0;
                    static const char *DIR_NAMES[9] = {"center", "E", "NE", "N", "NW", "W", "SW", "S", "SE"};

                    float v_outward = (r_center > 0.1f) ? ((ball_pos_x * ball_vel_x + ball_pos_y * ball_vel_y) / r_center) : 0.0f;

                    // Perimeter Inward Soft Containment Wall
                    float rim_tx = 0.0f, rim_ty = 0.0f;
                    if (r_center > 56.0f && v_outward > -2.0f) {
                        float rim_repel = 0.022f * (r_center - 56.0f) + 0.014f * fmaxf(0.0f, v_outward);
                        if (rim_repel > 0.70f) rim_repel = 0.70f;
                        float urx = ball_pos_x / r_center;
                        float ury = ball_pos_y / r_center;
                        rim_tx = -rim_repel * urx;
                        rim_ty = -rim_repel * ury;
                    }

                    float vm_x = kf_x.vm;
                    float vm_y = kf_y.vm;
                    float macro_spd = sqrtf(vm_x * vm_x + vm_y * vm_y);
                    float half_w = (plate_shape == 1) ? (plate_width_mm * 0.5f) : 78.0f;

                    // 3. Fast, Bounded Interior Level-Map Learner (persists true horizontal equilibrium!)
                    if (adaptive_mode) {
                        if (!is_smooth_orbit && dist < 28.0f && r_center < 48.0f &&
                            speed < 14.0f && macro_spd < 10.0f && slew_gap < 0.20f) {
                            float dlx = 0.35f * integral_err_x * dt;
                            float dly = 0.35f * integral_err_y * dt;
                            if (fabsf(dlx) > 1e-6f || fabsf(dly) > 1e-6f) {
                                float app_sx = 0.0f, app_sy = 0.0f;
                                level_map_absorb(ball_pos_x, ball_pos_y, dlx, dly, &app_sx, &app_sy);
                                integral_err_x -= app_sx;
                                integral_err_y -= app_sy;
                                ml_model.g_bias[0] = spatial_sectors[0].bias_tx;
                                ml_model.g_bias[1] = spatial_sectors[0].bias_ty;
                                level_map_updates++;
                                level_map_dirty = true;
                            }
                        }
                    }

                    float blend_u = smoothstep_f(6.0f, 16.0f, dist);
                    float eval_x = target_x_mm + (ball_pos_x - target_x_mm) * blend_u;
                    float eval_y = target_y_mm + (ball_pos_y - target_y_mm) * blend_u;
                    float lvl_x = 0.0f, lvl_y = 0.0f;
                    if (adaptive_mode) {
                        level_map_eval_params(eval_x, eval_y, &lvl_x, &lvl_y, &dir_brk_mult, &dir_max_spd);
                    }

                    // 4. Critically-Damped Lead-Compensated PD + Independent Per-Axis Stiction Breakaway
                    float lead_t = 0.048f;
                    float pred_err_x = err_x + lead_t * evx;
                    float pred_err_y = err_y + lead_t * evy;

                    float kp_eff  = (pid_kp < 0.015f) ? 0.015f : ((pid_kp > 0.085f) ? 0.085f : pid_kp);
                    float kd_base = (pid_kd < 0.015f) ? 0.015f : ((pid_kd > 0.065f) ? 0.065f : pid_kd);

                    float v_raw_x = -(kp_eff / kd_base) * pred_err_x;
                    float v_raw_y = -(kp_eff / kd_base) * pred_err_y;
                    float v_raw_mag = sqrtf(v_raw_x * v_raw_x + v_raw_y * v_raw_y);
                    float learned_v_max = adaptive_mode ? (dir_max_spd * 1.15f) : 48.0f;
                    float v_max = is_smooth_orbit ? fmaxf(46.0f, 38.0f * path_speed_factor) : learned_v_max;
                    float scale = (v_raw_mag > 0.1f) ? (v_max * tanhf(v_raw_mag / v_max) / v_raw_mag) : 1.0f;
                    float v_des_x = v_raw_x * scale;
                    float v_des_y = v_raw_y * scale;

                    float rim_x   = (ball_pos_x * ball_vel_x > 0.0f) ? smoothstep_f(35.0f, 68.0f, fabsf(ball_pos_x)) : 0.0f;
                    float rim_y   = (ball_pos_y * ball_vel_y > 0.0f) ? smoothstep_f(35.0f, 68.0f, fabsf(ball_pos_y)) : 0.0f;
                    float fast_x  = smoothstep_f(45.0f, 130.0f, fabsf(evx));
                    float fast_y  = smoothstep_f(45.0f, 130.0f, fabsf(evy));
                    float sec_brk = adaptive_mode ? dir_brk_mult : 1.0f;
                    float kd_x    = kd_base * sec_brk * (1.0f + 0.30f * fmaxf(rim_x, fast_x));
                    float kd_y    = kd_base * sec_brk * (1.0f + 0.30f * fmaxf(rim_y, fast_y));

                    float pd_x = kd_x * (v_des_x - evx);
                    float pd_y = kd_y * (v_des_y - evy);

                    // Independent Per-Axis Approach-Aware Stiction Breakaway + Adaptive Stall Ramp:
                    // 1) Immediate small stiction kick (0.28 deg) on any stalled axis.
                    // 2) If ball remains stuck (speed < 5 mm/s, dist > 12 mm) due to un-homed platform tilt
                    //    or table slope, smoothly ramp extra recovery tilt (up to 2.2 deg) until it rolls!
                    static float stall_ramp_deg = 0.0f;
                    if (!is_smooth_orbit && dist > 12.0f && speed < 5.0f && macro_spd < 4.0f) {
                        stall_ramp_deg = fminf(2.20f, stall_ramp_deg + 1.40f * dt);
                    } else if (speed > 12.0f || dist < 6.0f) {
                        stall_ramp_deg = fmaxf(0.0f, stall_ramp_deg - 4.50f * dt);
                    } else {
                        stall_ramp_deg = fmaxf(0.0f, stall_ramp_deg - 1.50f * dt);
                    }

                    float brk_tx = 0.0f, brk_ty = 0.0f;
                    float v_toward_x = (fabsf(err_x) > 0.5f) ? (-copysignf(1.0f, err_x) * evx) : 10.0f;
                    float v_toward_y = (fabsf(err_y) > 0.5f) ? (-copysignf(1.0f, err_y) * evy) : 10.0f;
                    if (fabsf(err_x) > 1.4f && v_toward_x < 5.5f) {
                        float sf_x = 1.0f - smoothstep_f(0.8f, 5.5f, fmaxf(0.0f, v_toward_x));
                        float ef_x = smoothstep_f(1.2f, 6.5f, fabsf(err_x));
                        float mag_x = fminf(0.28f, 0.85f * learned_breakaway_deg * sf_x * ef_x);
                        brk_tx = -mag_x * copysignf(1.0f, err_x);
                    }
                    if (fabsf(err_y) > 1.4f && v_toward_y < 5.5f) {
                        float sf_y = 1.0f - smoothstep_f(0.8f, 5.5f, fmaxf(0.0f, v_toward_y));
                        float ef_y = smoothstep_f(1.2f, 6.5f, fabsf(err_y));
                        float mag_y = fminf(0.28f, 0.85f * learned_breakaway_deg * sf_y * ef_y);
                        brk_ty = -mag_y * copysignf(1.0f, err_y);
                    }
                    if (stall_ramp_deg > 0.01f && dist > 1.0f) {
                        brk_tx -= stall_ramp_deg * (err_x / dist);
                        brk_ty -= stall_ramp_deg * (err_y / dist);
                    }
                    if (adaptive_mode && !is_smooth_orbit && dist > 5.0f && speed < 1.8f && macro_spd < 1.2f) {
                        learned_breakaway_deg = fminf(0.42f, learned_breakaway_deg + 0.012f * dt);
                    }

                    // 5. Full-Plate Anti-Overshoot & Orbital Centering Gravity Integrator
                    {
                        float clamp_ex = (err_x > 22.0f) ? 22.0f : ((err_x < -22.0f) ? -22.0f : err_x);
                        float clamp_ey = (err_y > 22.0f) ? 22.0f : ((err_y < -22.0f) ? -22.0f : err_y);
                        if (is_smooth_orbit) {
                            // Gently center the mean orbit against any residual table slope (never zeroed!)
                            integral_err_x -= 0.012f * clamp_ex * dt;
                            integral_err_y -= 0.012f * clamp_ey * dt;
                            integral_err_x *= (1.0f - 0.12f * dt);
                            integral_err_y *= (1.0f - 0.12f * dt);
                        } else {
                            if (fabsf(err_x) > 0.8f && fabsf(evx) < 22.0f) {
                                integral_err_x -= 0.042f * clamp_ex * dt;
                            }
                            if (fabsf(err_y) > 0.8f && fabsf(evy) < 22.0f) {
                                integral_err_y -= 0.042f * clamp_ey * dt;
                            }
                            // Fast zero-crossing & high-speed approach bleed prevents windup overshoot
                            if (err_x * integral_err_x > 0.0f && fabsf(err_x) > 1.8f) {
                                integral_err_x *= (1.0f - 8.0f * dt);
                            } else if (v_toward_x > 24.0f) {
                                integral_err_x *= (1.0f - 4.0f * dt);
                            }
                            if (err_y * integral_err_y > 0.0f && fabsf(err_y) > 1.8f) {
                                integral_err_y *= (1.0f - 8.0f * dt);
                            } else if (v_toward_y > 24.0f) {
                                integral_err_y *= (1.0f - 4.0f * dt);
                            }
                        }
                        float max_int = 0.65f;
                        if (integral_err_x >  max_int) integral_err_x =  max_int;
                        if (integral_err_x < -max_int) integral_err_x = -max_int;
                        if (integral_err_y >  max_int) integral_err_y =  max_int;
                        if (integral_err_y < -max_int) integral_err_y = -max_int;
                    }

                    // 6. Episodic Mistake & Settling Learner (only during static target hold)
                    if (adaptive_mode && !is_smooth_orbit) {
                        if (!trial_in_progress && dist > 18.0f) {
                            trial_in_progress = true;
                            trial_came_close = false;
                            trial_overshot = false;
                            settled_start_time = 0;
                            trial_start_sector = get_spatial_sector(err_x, err_y);
                            spatial_sectors[trial_start_sector].trials++;
                            total_trials_count++;
                            level_map_dirty = true;
                        }
                        if (trial_in_progress) {
                            if (dist < 10.0f) trial_came_close = true;
                            if (trial_came_close && !trial_overshot && dist > 20.0f) {
                                trial_overshot = true;
                                spatial_sectors[trial_start_sector].mistakes++;
                                total_mistakes_count++;
                                float *m = &spatial_sectors[trial_start_sector].brake_gain_mult;
                                *m = fminf(1.28f, *m + 0.025f);
                                float *sp = &spatial_sectors[trial_start_sector].max_approach_spd;
                                *sp = fmaxf(28.0f, *sp - 1.2f);
                                learned_breakaway_deg = fmaxf(0.18f, learned_breakaway_deg - 0.015f);
                                level_map_dirty = true;
                                snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg),
                                         "Overshoot from %s -> brk %.2fx, safeSpd %.0fmm/s learned",
                                         DIR_NAMES[trial_start_sector], *m, *sp);
                            }
                            if (trial_overshot && dist > 28.0f) trial_in_progress = false;
                        }

                        bool edge_runaway = (r_center > (half_w - 12.0f) && v_outward > 25.0f);
                        if (edge_runaway && (now - last_edge_mistake_time > 1500000)) {
                            last_edge_mistake_time = now;
                            int edge_sec = get_spatial_sector(ball_pos_x, ball_pos_y);
                            spatial_sectors[edge_sec].mistakes++;
                            total_mistakes_count++;
                            spatial_sectors[edge_sec].brake_gain_mult = fminf(1.28f, spatial_sectors[edge_sec].brake_gain_mult + 0.025f);
                            spatial_sectors[edge_sec].max_approach_spd = fmaxf(28.0f, spatial_sectors[edge_sec].max_approach_spd - 1.2f);
                            level_map_dirty = true;
                            snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg),
                                     "Fast edge catch at %s (%.0fmm/s) -> brk %.2fx, safeSpd %.0fmm/s",
                                     DIR_NAMES[edge_sec], speed, spatial_sectors[edge_sec].brake_gain_mult, spatial_sectors[edge_sec].max_approach_spd);
                        }

                        if (dist <= 7.5f && rel_speed < 8.0f) {
                            if (settled_start_time == 0) {
                                settled_start_time = now;
                            } else if (trial_in_progress && now - settled_start_time > 350000) {
                                trial_in_progress = false;
                                spatial_sectors[trial_start_sector].successes++;
                                total_success_count++;
                                if (!trial_overshot && rel_speed < 4.0f) {
                                    float *m = &spatial_sectors[trial_start_sector].brake_gain_mult;
                                    *m = fmaxf(1.00f, *m - 0.01f);
                                    float *sp = &spatial_sectors[trial_start_sector].max_approach_spd;
                                    *sp = fminf(48.0f, *sp + 0.6f);
                                }
                                level_map_dirty = true;
                                uint32_t tot = total_success_count + total_mistakes_count;
                                unsigned acc = tot ? (unsigned)(total_success_count * 100 / tot) : 100;
                                snprintf(ml_last_lesson_msg, sizeof(ml_last_lesson_msg),
                                         "Anchored from %s (lvl %.2f,%.2f | brk %.2f deg). Score %u%%",
                                         DIR_NAMES[trial_start_sector], spatial_sectors[0].bias_tx, spatial_sectors[0].bias_ty, learned_breakaway_deg, acc);
                            }
                        } else {
                            settled_start_time = 0;
                        }

                        if (level_map_dirty && now - last_map_save_time > 4000000) {
                            last_map_save_time = now;
                            level_map_dirty = false;
                            ml_model_save_nvs();
                            spatial_sectors_save_nvs();
                        }
                    }

                    // 7. Crisp 2D Vector Tilt Envelope & Fast Zero-Overshoot Slew Controller
                    float dyn_tx = ff_tx + pd_x + cross_tx + rim_tx + brk_tx + integral_err_x;
                    float dyn_ty = ff_ty + pd_y + cross_ty + rim_ty + brk_ty + integral_err_y;

                    bool brk_x = (fabsf(ball_vel_x) > 25.0f && dyn_tx * ball_vel_x < 0.0f);
                    bool brk_y = (fabsf(ball_vel_y) > 25.0f && dyn_ty * ball_vel_y < 0.0f);
                    bool is_braking = (brk_x || brk_y);

                    float user_max = (pid_max_tilt < 1.35f) ? 1.35f : ((pid_max_tilt > 2.40f) ? 2.40f : pid_max_tilt);
                    float max_tilt_mag = is_braking ? fminf(1.90f, user_max * 1.10f) : fminf(1.65f, user_max);
                    if (stall_ramp_deg > 0.05f) {
                        max_tilt_mag = fmaxf(max_tilt_mag, fminf(3.30f, 1.65f + stall_ramp_deg));
                    }
                    float dyn_mag = sqrtf(dyn_tx * dyn_tx + dyn_ty * dyn_ty);
                    if (dyn_mag > max_tilt_mag && dyn_mag > 0.001f) {
                        float s = max_tilt_mag / dyn_mag;
                        dyn_tx *= s;
                        dyn_ty *= s;
                    }

                    // Prevent any outward downhill push near outer rim
                    if (r_center > 58.0f) {
                        float rad_dot = (dyn_tx * ball_pos_x + dyn_ty * ball_pos_y) / (r_center * r_center);
                        if (rad_dot > 0.0f) {
                            dyn_tx -= rad_dot * ball_pos_x;
                            dyn_ty -= rad_dot * ball_pos_y;
                        }
                    }

                    float tx_des = lvl_x + dyn_tx;
                    float ty_des = lvl_y + dyn_ty;

                    float slew_rate = is_braking ? 32.0f : 24.0f;
                    float max_step = slew_rate * dt;
                    float dtx = tx_des - auto_tilt_x;
                    float dty = ty_des - auto_tilt_y;
                    float d_mag = sqrtf(dtx * dtx + dty * dty);
                    if (d_mag < 0.002f) {
                        auto_tilt_x = tx_des;
                        auto_tilt_y = ty_des;
                    } else {
                        if (d_mag > max_step) {
                            float s = max_step / d_mag;
                            dtx *= s;
                            dty *= s;
                        }
                        auto_tilt_x += dtx;
                        auto_tilt_y += dty;
                    }
                } else {
                    prev_ball_valid = false;
                    kf_x.initialized = false;
                    kf_y.initialized = false;
                    ball_vel_x = 0.0f;
                    ball_vel_y = 0.0f;
                    // Preserve learned level + gentle recovery inward if ball briefly hit outer corner
                    float flat_x = adaptive_mode ? spatial_sectors[0].bias_tx : 0.0f;
                    float flat_y = adaptive_mode ? spatial_sectors[0].bias_ty : 0.0f;
                    float r_last = sqrtf(ball_pos_x * ball_pos_x + ball_pos_y * ball_pos_y);
                    if (r_last > 52.0f && (now - last_ball_seen_us) < 2500000) {
                        flat_x -= 0.85f * (ball_pos_x / r_last);
                        flat_y -= 0.85f * (ball_pos_y / r_last);
                    }
                    auto_tilt_x += (flat_x - auto_tilt_x) * 0.16f;
                    auto_tilt_y += (flat_y - auto_tilt_y) * 0.16f;
                }

                steppers_set_motion_command(system_state, current_mode, auto_tilt_x, auto_tilt_y, z_height_offset, step_mult);
            } else {
                steppers_set_motion_command(system_state, current_mode, manual_tilt_x, manual_tilt_y, z_height_offset, step_mult);
            }
        } else {
            steppers_set_motion_command(system_state, current_mode, 0.0f, 0.0f, z_height_offset, step_mult);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20)); // 50 Hz closed loop
    }
}

void robot_logic_init(void) {
    preview_bmp_buf = (uint8_t *)heap_caps_malloc(preview_bmp_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!preview_bmp_buf) {
        preview_bmp_buf = (uint8_t *)malloc(preview_bmp_size);
    }
    if (preview_bmp_buf) {
        memset(preview_bmp_buf, 0, 54);
        preview_bmp_buf[0] = 'B'; preview_bmp_buf[1] = 'M';
        put32(preview_bmp_buf + 2, preview_bmp_size);
        put32(preview_bmp_buf + 10, 54);
        put32(preview_bmp_buf + 14, 40);
        put32(preview_bmp_buf + 18, PREVIEW_W);
        put32(preview_bmp_buf + 22, PREVIEW_H);
        preview_bmp_buf[26] = 1; preview_bmp_buf[28] = 24;
    }

    vision_lock = xSemaphoreCreateMutex();
    configASSERT(vision_lock);

    jpeg_lock = xSemaphoreCreateMutex();
    configASSERT(jpeg_lock);

    load_cam_config_nvs();
    ml_model_load_nvs();
    spatial_sectors_load_nvs();
    load_color_config_nvs();

    strncpy(system_state, "idle", sizeof(system_state)-1);
    strncpy(current_mode, "manual", sizeof(current_mode)-1);
    strncpy(current_path, "center", sizeof(current_path)-1);

    steppers_init();
    steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);

    xTaskCreatePinnedToCore(control_task, "control_task", 4096, NULL, 5, NULL, 1);
}

static esp_err_t ota_status_handler(httpd_req_t *req) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state = ESP_OTA_IMG_UNDEFINED;
    if (running) {
        esp_ota_get_state_partition(running, &ota_state);
    }
    const char *state_str = (ota_state == ESP_OTA_IMG_VALID) ? "VALID" :
                            (ota_state == ESP_OTA_IMG_PENDING_VERIFY) ? "PENDING_VERIFY" : "OTHER";
    const esp_app_desc_t *app = esp_app_get_description();

    char resp[384];
    snprintf(resp, sizeof(resp),
        "{\"partition\":\"%s\",\"offset\":\"0x%lx\",\"size\":%lu,\"state\":\"%s\","
        "\"version\":\"%s\",\"date\":\"%s\",\"time\":\"%s\","
        "\"free_heap\":%lu,\"free_psram\":%lu}",
        running ? running->label : "unknown",
        running ? (unsigned long)running->address : 0UL,
        running ? (unsigned long)running->size : 0UL,
        state_str,
        app ? app->version : "1.0",
        app ? app->date : "",
        app ? app->time : "",
        (unsigned long)esp_get_free_heap_size(),
        (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM)
    );
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_ota_handle_t s_ota_handle = 0;
static const esp_partition_t *s_ota_part = NULL;
static size_t s_ota_written = 0;

static esp_err_t ota_begin_handler(httpd_req_t *req) {
    char query[64] = {0};
    size_t total_size = 0;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char val[24] = {0};
        if (httpd_query_key_value(query, "size", val, sizeof(val)) == ESP_OK) {
            total_size = (size_t)strtoul(val, NULL, 10);
        }
    }

    if (s_ota_handle) {
        esp_ota_abort(s_ota_handle);
        s_ota_handle = 0;
        s_ota_part = NULL;
    }

    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (!update_part) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"No OTA partition found\"}");
    }
    if (total_size > update_part->size) {
        httpd_resp_set_status(req, "413 Payload Too Large");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Firmware exceeds OTA partition size\"}");
    }

    // Safely park & disable stepper motors before touching flash
    if (level_map_dirty) {
        level_map_dirty = false;
        ml_model_save_nvs();
    }
    strncpy(system_state, "ota", sizeof(system_state)-1);
    strncpy(current_mode, "manual", sizeof(current_mode)-1);
    calib_state = CALIB_IDLE;
    steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
    steppers_disable();

    esp_err_t err = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &s_ota_handle);
    if (err != ESP_OK) {
        s_ota_handle = 0;
        ESP_LOGE("ROBOT_OTA", "esp_ota_begin failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"esp_ota_begin failed\"}");
    }
    s_ota_part = update_part;
    s_ota_written = 0;
    ESP_LOGI("ROBOT_OTA", "Chunked Wi-Fi OTA started (%u bytes) -> '%s'", (unsigned)total_size, update_part->label);

    char resp[128];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"partition\":\"%s\",\"chunk_size\":1024}", update_part->label);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t ota_chunk_handler(httpd_req_t *req) {
    if (!s_ota_handle || !s_ota_part) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"OTA not started\"}");
    }
    if (req->content_len <= 0 || req->content_len > 8192) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Invalid chunk size (1..8192)\"}");
    }

    uint8_t *buf = (uint8_t *)malloc((size_t)req->content_len);
    if (!buf) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Out of memory\"}");
    }

    size_t remaining = (size_t)req->content_len;
    size_t off = 0;
    while (remaining > 0) {
        int r = httpd_req_recv(req, (char *)(buf + off), remaining);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) {
            free(buf);
            httpd_resp_set_status(req, "500 Internal Server Error");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Chunk recv failed\"}");
        }
        off += (size_t)r;
        remaining -= (size_t)r;
    }

    esp_err_t err = esp_ota_write(s_ota_handle, buf, off);
    free(buf);
    if (err != ESP_OK) {
        ESP_LOGE("ROBOT_OTA", "esp_ota_write failed: %s", esp_err_to_name(err));
        esp_ota_abort(s_ota_handle);
        s_ota_handle = 0;
        s_ota_part = NULL;
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Flash write failed\"}");
    }
    s_ota_written += off;

    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"written\":%u}", (unsigned)s_ota_written);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t ota_end_handler(httpd_req_t *req) {
    if (!s_ota_handle || !s_ota_part) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"OTA not started\"}");
    }

    esp_err_t err = esp_ota_end(s_ota_handle);
    s_ota_handle = 0;
    if (err != ESP_OK) {
        s_ota_part = NULL;
        ESP_LOGE("ROBOT_OTA", "esp_ota_end failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Invalid firmware image\"}");
    }

    err = esp_ota_set_boot_partition(s_ota_part);
    if (err != ESP_OK) {
        s_ota_part = NULL;
        ESP_LOGE("ROBOT_OTA", "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Failed to set boot partition\"}");
    }

    ESP_LOGI("ROBOT_OTA", "Wi-Fi OTA succeeded (%u bytes -> %s). Rebooting...", (unsigned)s_ota_written, s_ota_part->label);
    char resp[192];
    snprintf(resp, sizeof(resp),
        "{\"ok\":true,\"partition\":\"%s\",\"bytes\":%u,\"msg\":\"OTA complete, rebooting...\"}",
        s_ota_part->label, (unsigned)s_ota_written);
    s_ota_part = NULL;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);

    xTaskCreate(restart_worker_task, "ota_restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t ota_upload_handler(httpd_req_t *req) {
    if (req->content_len <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Empty firmware body\"}");
    }

    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (!update_part) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"No OTA partition found (flash OTA table via USB once)\"}");
    }
    if ((size_t)req->content_len > update_part->size) {
        httpd_resp_set_status(req, "413 Payload Too Large");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Firmware exceeds OTA partition size\"}");
    }

    // Safely park & disable stepper motors before touching flash
    if (level_map_dirty) {
        level_map_dirty = false;
        ml_model_save_nvs();
    }
    strncpy(system_state, "ota", sizeof(system_state)-1);
    strncpy(current_mode, "manual", sizeof(current_mode)-1);
    calib_state = CALIB_IDLE;
    steppers_set_motion_command(system_state, current_mode, 0, 0, 0, step_mult);
    steppers_disable();

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE("ROBOT_OTA", "esp_ota_begin failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"esp_ota_begin failed\"}");
    }

    uint8_t *buf = (uint8_t *)malloc(4096);
    if (!buf) {
        esp_ota_abort(ota_handle);
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Out of memory\"}");
    }

    size_t remaining = (size_t)req->content_len;
    size_t received = 0;
    ESP_LOGI("ROBOT_OTA", "Starting Wi-Fi OTA (%u bytes) -> partition '%s'", (unsigned)remaining, update_part->label);

    while (remaining > 0) {
        size_t to_read = (remaining > 4096) ? 4096 : remaining;
        int r = httpd_req_recv(req, (char *)buf, to_read);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            ESP_LOGE("ROBOT_OTA", "OTA socket receive failed (%d)", r);
            free(buf);
            esp_ota_abort(ota_handle);
            httpd_resp_set_status(req, "500 Internal Server Error");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Socket receive interrupted\"}");
        }
        err = esp_ota_write(ota_handle, buf, r);
        if (err != ESP_OK) {
            ESP_LOGE("ROBOT_OTA", "esp_ota_write failed: %s", esp_err_to_name(err));
            free(buf);
            esp_ota_abort(ota_handle);
            httpd_resp_set_status(req, "500 Internal Server Error");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Flash write failed\"}");
        }
        remaining -= (size_t)r;
        received += (size_t)r;
    }
    free(buf);

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE("ROBOT_OTA", "esp_ota_end failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Invalid firmware image\"}");
    }

    err = esp_ota_set_boot_partition(update_part);
    if (err != ESP_OK) {
        ESP_LOGE("ROBOT_OTA", "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Failed to set boot partition\"}");
    }

    ESP_LOGI("ROBOT_OTA", "Wi-Fi OTA succeeded (%u bytes -> %s). Rebooting...", (unsigned)received, update_part->label);
    char resp[192];
    snprintf(resp, sizeof(resp),
        "{\"ok\":true,\"partition\":\"%s\",\"bytes\":%u,\"msg\":\"OTA complete, rebooting...\"}",
        update_part->label, (unsigned)received);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);

    xTaskCreate(restart_worker_task, "ota_restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

void robot_logic_register_http_handlers(httpd_handle_t stream_httpd) {
    // Confirm newly booted OTA firmware is healthy (cancels bootloader auto-rollback)
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state = ESP_OTA_IMG_UNDEFINED;
    if (running && esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
        if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI("ROBOT_OTA", "OTA firmware verified healthy on '%s' (rollback cancelled)", running->label);
        }
    }

    httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = robot_ui_handler, .user_ctx = NULL };
    httpd_uri_t joystick_uri = { .uri = "/joystick", .method = HTTP_POST, .handler = joystick_handler, .user_ctx = NULL };
    httpd_uri_t telemetry_uri = { .uri = "/telemetry", .method = HTTP_GET, .handler = telemetry_handler, .user_ctx = NULL };
    httpd_uri_t preview_uri = { .uri = "/api/preview", .method = HTTP_GET, .handler = preview_handler, .user_ctx = NULL };
    httpd_uri_t ota_get_uri = { .uri = "/api/ota", .method = HTTP_GET, .handler = ota_status_handler, .user_ctx = NULL };
    httpd_uri_t ota_post_uri = { .uri = "/api/ota", .method = HTTP_POST, .handler = ota_upload_handler, .user_ctx = NULL };
    httpd_uri_t ota_begin_uri = { .uri = "/api/ota/begin", .method = HTTP_POST, .handler = ota_begin_handler, .user_ctx = NULL };
    httpd_uri_t ota_chunk_uri = { .uri = "/api/ota/chunk", .method = HTTP_POST, .handler = ota_chunk_handler, .user_ctx = NULL };
    httpd_uri_t ota_end_uri = { .uri = "/api/ota/end", .method = HTTP_POST, .handler = ota_end_handler, .user_ctx = NULL };

    httpd_register_uri_handler(stream_httpd, &index_uri);
    httpd_register_uri_handler(stream_httpd, &joystick_uri);
    httpd_register_uri_handler(stream_httpd, &telemetry_uri);
    httpd_register_uri_handler(stream_httpd, &preview_uri);
    httpd_register_uri_handler(stream_httpd, &ota_get_uri);
    httpd_register_uri_handler(stream_httpd, &ota_post_uri);
    httpd_register_uri_handler(stream_httpd, &ota_begin_uri);
    httpd_register_uri_handler(stream_httpd, &ota_chunk_uri);
    httpd_register_uri_handler(stream_httpd, &ota_end_uri);
}

void robot_camera_error(const char *msg) {
    ESP_LOGE("ROBOT", "Camera Error: %s", msg);
}
