#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

// 平面 IMU + 轮速 EKF，纯 C 实现，不依赖 ESP-IDF，便于主机单元测试。
// Planar IMU + wheel EKF in plain C (no ESP-IDF dependency) so it can be unit tested on the host.
//
// State, all expressed for base_footprint (FLU):
//   px, py   position in the estimator frame (m)
//   yaw      heading (rad, wrapped to [-pi, pi])
//   vx, vy   body-frame velocity (m/s)
//   bg       gyro z bias (rad/s)
//   bax, bay body-frame accelerometer bias (m/s^2)
//
// Inputs to predict(): gyro z and lever-arm compensated body acceleration.
// Measurements: wheel velocity, zero angular rate (standstill) and absolute pose (SLAM).

#define EKF_N 8

enum {
    EKF_PX = 0,
    EKF_PY,
    EKF_YAW,
    EKF_VX,
    EKF_VY,
    EKF_BG,
    EKF_BAX,
    EKF_BAY,
};

typedef struct {
    // Continuous-time process noise densities (sqrt of PSD).
    float pos_noise;        // m/sqrt(s), model error of the planar kinematics
    float gyro_noise;       // rad/s/sqrt(Hz), angle random walk incl. vibration
    float gyro_scale_noise; // fraction of |wz|, covers gyro scale-factor error
    float accel_noise;      // m/s^2/sqrt(Hz), incl. vibration and floor tilt
    float gyro_bias_walk;   // rad/s/sqrt(s)
    float accel_bias_walk;  // m/s^2/sqrt(s)
} ekf_params_t;

typedef struct {
    float x[EKF_N];
    float P[EKF_N][EKF_N];
    ekf_params_t params;
} ekf_t;

void ekf_default_params(ekf_params_t *params);

// 以原点、零速初始化；gyro_bias 来自启动静止标定。
// Start at the origin at rest; gyro_bias comes from the start-up standstill calibration.
void ekf_init(ekf_t *ekf, const ekf_params_t *params, float gyro_bias, float gyro_bias_var);

// gz: measured yaw rate (rad/s); ax, ay: body acceleration at base_footprint (m/s^2).
void ekf_predict(ekf_t *ekf, float gz, float ax, float ay, float dt);

// Wheel odometry body velocity; var_* are measurement variances.
void ekf_update_wheel_velocity(ekf_t *ekf, float vx, float vy, float var_vx, float var_vy);

// Standstill: true yaw rate is zero, so the measured gyro z equals the bias.
void ekf_update_zero_rate(ekf_t *ekf, float gz, float var);

// 绝对位姿量测（已补偿到当前时刻）。返回马氏距离平方；超过 gate 时拒绝并返回 false。
// Absolute pose measurement already propagated to the current time. *mahalanobis2
// receives the squared Mahalanobis distance; the update is rejected when it exceeds gate.
bool ekf_update_pose(ekf_t *ekf, const float z[3], const float var[3], float gate,
                     float *mahalanobis2);

// 直接把位姿重置为 z（例如首次 SLAM 定位或坐标系切换），保留速度和偏置。
// Hard-reset the pose to z (first SLAM fix or frame change), keeping velocity and biases.
void ekf_reset_pose(ekf_t *ekf, const float z[3], const float var[3]);

float ekf_wrap_angle(float a);

#ifdef __cplusplus
}
#endif
