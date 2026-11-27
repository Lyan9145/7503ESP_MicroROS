#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "stdbool.h"
#include "stdint.h"
#include "pwm_motor.h"

// 电机数量
#define MOTOR_MAX_NUM                   (4)
// 电机转动一圈产生的脉冲数量：13*20*4
#define MOTOR_ENCODER_CIRCLE            (1040)
// 轮子周长，单位：mm。实测轮径 63 mm（原值 150.8 对应 48 mm，使所有距离和速度少算 31 %）。
// 地面 2 m 实测 2.64 m / 编码器 2.004 m = 1.317，与 63/48 = 1.3125 一致；剩余误差由 kin.scale_* 标定。
// Wheel circumference in mm. Measured wheel diameter 63 mm (the old 150.8 = 48 mm made every
// distance and speed 31 % short). Ground check: 2.64 m true vs 2.004 m encoder = 1.317, matching
// 63/48 = 1.3125; the residual is calibrated with the kin.scale_* parameters.
#define MOTOR_WHEEL_CIRCLE              (197.92)
// PID算法计算周期，单位：ms
#define MOTOR_PID_PERIOD                (10)

// 速度环状态快照（调试/标定用），轮序 M1 前左、M2 后左、M3 前右、M4 后右
// Speed loop snapshot for tuning, wheel order M1 front-left, M2 rear-left, M3 front-right,
// M4 rear-right
typedef struct {
    float target[MOTOR_MAX_NUM];      // m/s, after limits and reach scaling
    float speed[MOTOR_MAX_NUM];       // m/s, measured over the last PID period
    float output[MOTOR_MAX_NUM];      // PWM ticks before the driver dead zone, ff + PID
    float feedforward[MOTOR_MAX_NUM]; // PWM ticks
    float battery_voltage;            // V, low-pass filtered
    float speed_scale;                // common scale applied so all wheels stay in reach
} motor_state_t;



void Motor_Init(void);
void Motor_Set_Speed(float speed_m1, float speed_m2, float speed_m3, float speed_m4);
void Motor_Get_Speed(float* speed_m1, float* speed_m2, float* speed_m3, float* speed_m4);
void Motor_Stop(bool brake);

void Motor_Get_State(motor_state_t *state);


#ifdef __cplusplus
}
#endif
