#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

// 底盘可调参数：运行时可由 ROS 2 参数服务修改，并保存到 NVS（flash）。
// Tunable chassis parameters. They can be changed at run time through the ROS 2 parameter
// server and are persisted in NVS (flash), so they survive a reboot.
//
// Readers (motor and estimator tasks) read the fields of `g_params` directly; single float
// writes are atomic on the ESP32-S3. Readers that cache derived values watch
// Params_Version(), which changes after every modification.

#define PARAMS_WHEELS 4

typedef struct {
    // Wheel speed loop (incremental PID on encoder counts per 10 ms, output in PWM ticks)
    float motor_kp;
    float motor_ki;
    float motor_kd;
    // Per-wheel feedforward, motor order M1 front-left, M2 rear-left, M3 front-right,
    // M4 rear-right: pwm = sign(v) * offset + gain * v (v in m/s), scaled by the battery
    // compensation. gain = 0 disables the feedforward for that wheel.
    float motor_ff_gain[PARAMS_WHEELS];   // PWM ticks per m/s
    float motor_ff_offset[PARAMS_WHEELS]; // PWM ticks
    float motor_max_speed;                // m/s, per-wheel limit (all wheels scaled together)
    float battery_v_nominal;              // V, feedforward reference voltage, 0 = no compensation

    // Body kinematics calibration. Encoder body velocity v_enc -> true body velocity:
    //   vx = scale_x * vx_enc + x_per_y * vy_enc
    //   vy = y_per_x * vx_enc + scale_y * vy_enc
    //   wz = scale_yaw * wz_enc
    // Odometry uses this matrix, commands use its inverse.
    float kin_scale_x;
    float kin_scale_y;
    float kin_y_per_x;
    float kin_x_per_y;
    float kin_scale_yaw;

    float motion_accel_limit; // m/s^2 on the linear command, 0 = off

    float heading_kp;
    float heading_ki;

    float imu_gyro_scale; // multiplies the raw gyro z

    int32_t debug_motor_hz; // motor_state publish rate, 0 = off
} chassis_params_t;

typedef enum {
    PARAM_TYPE_DOUBLE = 0,
    PARAM_TYPE_INT,
} param_type_t;

typedef struct {
    const char *name;        // ROS parameter name
    param_type_t type;
    size_t offset;           // into chassis_params_t; the field is float or int32_t
    double min;
    double max;
    const char *description; // < 50 characters (rclc string limit)
} param_info_t;

extern chassis_params_t g_params;

void Params_Defaults(chassis_params_t *p);

// Table of all parameters
const param_info_t *Params_Table(size_t *count);
const param_info_t *Params_Find(const char *name);
double Params_Get(const param_info_t *info);
// Range checked; returns false (and leaves the value unchanged) when out of range.
bool Params_Set(const param_info_t *info, double value);

// Increments after every change.
uint32_t Params_Version(void);

// Initialise NVS and load stored values over the defaults. *from_nvs reports whether a
// stored set was found. Call once at boot before the motor and estimator start.
esp_err_t Params_Init(bool *from_nvs);
esp_err_t Params_Save(void);
// Restore defaults in RAM and erase the stored set.
esp_err_t Params_Reset(void);

#ifdef __cplusplus
}
#endif
