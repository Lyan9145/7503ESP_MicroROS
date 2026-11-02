#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

// 航向保持控制器：把 cmd_vel 的 angular.z 积分成参考航向，用 EKF 航向做 PI 反馈修正。
// Heading-hold controller: integrates cmd_vel angular.z into a reference heading and adds
// a PI correction on the EKF heading error, so wheel slip and motor mismatch do not make
// the robot veer on long runs. Plain C so it can be unit tested on the host.

typedef struct {
    float kp;             // 1/s
    float ki;             // 1/s^2
    float max_error;      // rad, reference is dragged along beyond this (anti-windup)
    float max_correction; // rad/s, limit of the added angular velocity
    float max_integral;   // rad*s
} heading_ctrl_params_t;

typedef struct {
    heading_ctrl_params_t params;
    bool active;
    float yaw_ref;
    float integral;
    float correction;
} heading_ctrl_t;

void heading_ctrl_default_params(heading_ctrl_params_t *params);
void heading_ctrl_init(heading_ctrl_t *ctrl, const heading_ctrl_params_t *params);

// 返回修正后的角速度指令。机器人停止（指令全零）或 enabled=false 时直接透传并复位。
// 停止后不再修正：电机速度环在低速时有静摩擦死区，小角度原地修正转不动底盘。
// Returns the corrected angular velocity command. With a zero command or enabled=false the
// command passes through unchanged and the controller resets. There is no correction after
// a stop: the wheel speed loop cannot break static friction for small in-place corrections.
float heading_ctrl_update(heading_ctrl_t *ctrl, bool enabled, float vx_cmd, float vy_cmd,
                          float wz_cmd, float yaw, float dt);

// 估计器坐标系跳变（例如 SLAM 重定位）时平移参考航向，避免机器人追随跳变原地转动。
// Shift the reference when the estimator frame jumps (e.g. a SLAM relocalisation), so the
// robot does not turn to chase the jump.
void heading_ctrl_shift(heading_ctrl_t *ctrl, float delta_yaw);

#ifdef __cplusplus
}
#endif
