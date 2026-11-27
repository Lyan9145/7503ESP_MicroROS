#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include "ekf.h"

// 估计器运行频率 Estimator rate
#define ESTIMATOR_PERIOD_MS 10

// IMU 相对 base_footprint 的安装位置（FLU，m）
// IMU mounting position relative to base_footprint (FLU, m)
#define ESTIMATOR_IMU_POS_X (-0.047f)

// 每个 100 Hz 周期的一份完整数据，由 micro-ROS 任务取出并发布。
// One complete 100 Hz sample, drained and published by the micro-ROS task.
typedef struct {
    int64_t t_us; // esp_timer time of the IMU read

    bool imu_ok;
    float accel_g[3];  // raw, IMU sensor frame
    float gyro_dps[3]; // raw, IMU sensor frame

    // Encoder-only dead reckoning: x, y, yaw, vx, vy, wz
    float wheel[6];

    float ekf_x[EKF_N];
    float ekf_var[EKF_N];
    float ekf_wz; // bias-corrected yaw rate
    bool stationary;

    bool heading_hold_active;
    float heading_ref;
    float wz_correction;

    uint32_t slam_accepted;
    uint32_t slam_rejected;
} estimator_sample_t;

/**
 * Calibrate the gyro bias and IMU level for about one second (keep the robot still),
 * then start the 100 Hz estimator task. Call after Motor_Init() and Imu_Init().
 * With imu_available=false the estimator falls back to wheel odometry only.
 */
esp_err_t Estimator_Init(bool imu_available);

// 取出一份样本；队列满时丢弃最旧的。Take one sample; the oldest is dropped when full.
bool Estimator_Receive(estimator_sample_t *sample, TickType_t wait);

// cmd_vel 输入（base_footprint，FLU）。估计器任务以 100 Hz 下发到电机。
// cmd_vel input (base_footprint, FLU); the estimator task forwards it to the motors at 100 Hz.
void Estimator_Set_Cmd(float vx, float vy, float wz);

void Estimator_Set_Heading_Hold(bool enable);

// 当前（含加速度限幅后的）运动指令是否为零，用于在静止时才写 flash。
// True while the (acceleration limited) motion command is zero; used to write flash only
// when the robot is not being driven.
bool Estimator_Is_Stopped(void);

// SLAM 位姿量测；t_us 为对应的 esp_timer 时间，用于延迟补偿。
// SLAM pose measurement; t_us is the matching esp_timer time used for delay compensation.
void Estimator_Slam_Pose(int64_t t_us, float x, float y, float yaw,
                         float var_x, float var_y, float var_yaw);

#ifdef __cplusplus
}
#endif
