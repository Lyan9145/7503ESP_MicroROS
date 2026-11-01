#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>

// 直接引用原始 zip 工程中的外设头文件（不修改原始 zip 任何文件）
#include "car_motion.h"
#include "motor.h"
#include "pwm_motor.h"
#include "encoder.h"
#include "servo.h"
#include "imu.h"
#include "battery.h"

// ============================================================================
// 1. 硬件物理参数与多环 PID 控制宏定义 (DASE7503 Logistics Robot)
// ============================================================================

// 是否使用本文件自建的 10ms 四轮编码器增量式 PID 实时任务
#define USE_INTERNAL_10MS_WHEEL_PID      (1)

// 310 编码器电机与 65mm 麦克纳姆轮精确物理参数（源自 3. Group Projects Materials.pdf）
#define WHEEL_DIAMETER_MM                (65.0f)
#define WHEEL_CIRCLE_MM                  (204.2035f) // PI * 65mm
#define ENCODER_PULSES_PER_REV           (1040.0f)   // PPR(13) * 减速比(20) * 四倍频(4) = 1040
#define INNER_PID_PERIOD_MS              (10.0f)     // 内环电机编码器 PID 采样周期: 10ms (100Hz)
#define PULSE_TO_MPS_FACTOR              (WHEEL_CIRCLE_MM / ENCODER_PULSES_PER_REV / INNER_PID_PERIOD_MS)

// 货架总数与比赛限时参数（源自 1. DASE7503 Group Project & 2. QR Code and Gamefield.pdf）
#define TOTAL_CARGO_RACK_COUNT           (4)         // A, B, C, D 共 4 个货架
#define GAME_MAX_DURATION_MS             (180000ULL) // 比赛限时 3 分钟 (180,000 ms)
#define UNLOAD_BACKOFF_DURATION_MS       (800ULL)    // 终点放下货架后自动倒车退出货架底部时间 (ms)
#define UNLOAD_BACKOFF_SPEED_MPS         (-0.18f)    // 卸载后安全退出货架底部的倒车速度 (m/s)

// 定速巡航安全速度限幅 (空载 vs 搬起货架带载)
#define MAX_VX_UNLOADED_MPS              (0.45f)
#define MAX_VY_UNLOADED_MPS              (0.35f)
#define MAX_WZ_UNLOADED_RADPS            (2.00f)

#define MAX_VX_LOADED_MPS                (0.30f)
#define MAX_VY_LOADED_MPS                (0.20f)
#define MAX_WZ_LOADED_RADPS              (1.20f)

// 梯形加减速斜率限制（保护货架搬运平稳性，防止货架触地或撞墙扣分）
#define ACCEL_MAX_LINEAR_MPS2            (0.80f)
#define ACCEL_MAX_ANGULAR_RADPS2         (3.00f)

// 配合摄像头寻找并识别二维码的角度调整参数
#define QR_SEARCH_SWEEP_MAX_RAD          (0.45f)     // 自动寻码左右摆头扫描最大幅值 (~25.8度)
#define QR_SEARCH_SWEEP_STEP_RADPS       (0.35f)     // 自动寻码目标角度扫掠角速度 (rad/s)
#define QR_ALIGN_TOLERANCE_RAD           (0.025f)    // 二维码角度PID对准完成死区 (~1.4度)
#define QR_ALIGN_TOLERANCE_LAT_M         (0.010f)    // 二维码横向PID对准完成死区 (1cm)

// MG996 顶升机构舵机参数 (接 S1 接口 GPIO8)
#define LIFTER_SERVO_ID                  (SERVO_ID_S1)
#define LIFTER_ANGLE_DOWN_DEG            (50)        // 平台降下角度 (钻入货架底部 / 终点卸载)
#define LIFTER_ANGLE_UP_DEG              (90)        // 平台升起角度 (搬起货架离地)

// 通信看门狗超时时间 (ms)
#define CMD_WATCHDOG_TIMEOUT_MS          (600)

// ============================================================================
// 2. 通用 C 语言 PID 控制器结构体定义（支持位置式 PID 与增量式 PID）
// ============================================================================

typedef struct {
    float kp;
    float ki;
    float kd;

    float target;
    float measured;
    float err;
    float err_last;
    float err_prev;          // e(k-2)，用于增量式 PID 计算二阶差分

    float integral;
    float max_integral;      // 积分限幅 (Anti-windup)
    float integral_sep_thresh;// 积分分离阈值

    float d_filtered;
    float d_filter_alpha;    // 微分滤波系数 (0.0 ~ 1.0)

    float deadband;          // 误差死区
    float output;            // 当前 PID 总输出
    float max_output;        // 输出上限
    float min_output;        // 输出下限
} pid_controller_t;

// ============================================================================
// 3. 完整闭环任务状态枚举（覆盖：起点出发 -> A/B/C/D按序循环搬运 -> 返航回起点 -> 完成停机）
// ============================================================================

/**
 * @brief 按序搬运的货架编号枚举 (A -> B -> C -> D -> 全部完成)
 */
typedef enum {
    RACK_ID_A         = 0,   // 第1个目标：货架 A ("RACKA_XXXX")
    RACK_ID_B         = 1,   // 第2个目标：货架 B ("RACKB_XXXX")
    RACK_ID_C         = 2,   // 第3个目标：货架 C ("RACKC_XXXX")
    RACK_ID_D         = 3,   // 第4个目标：货架 D ("RACKD_XXXX")
    RACK_ALL_FINISHED = 4    // A, B, C, D 四个货架已全部搬运放置完毕
} cargo_rack_id_t;

/**
 * @brief 小车作业全流程八阶段主状态机枚举
 */
typedef enum {
    TASK_PHASE_0_START_WAIT_QR        = 0, // 阶段0: 起点配合摄像头扫描 "START" 二维码
    TASK_PHASE_1_CRUISE_TO_RACK       = 1, // 阶段1: 导航PID定速巡航去当前目标货架(A->B->C->D)
    TASK_PHASE_2_ARRIVED_RACK_STOP    = 2, // 阶段2: 到达当前货架指定位置停车
    TASK_PHASE_3_QR_SCAN_ALIGN        = 3, // 阶段3: 小车调整角度配合摄像头找到二维码并完成识别
    TASK_PHASE_4_LIFT_CARGO           = 4, // 阶段4: 搬起货架(舵机顶升托起货架离地)
    TASK_PHASE_5_DELIVER_TO_DEST      = 5, // 阶段5: 搬起货架后PID定速巡航前往终点区域
    TASK_PHASE_6_UNLOAD_AT_DEST       = 6, // 阶段6: 终点放下货架并判断：继续搬下一个(回阶段1) 或 返航(进阶段7)
    TASK_PHASE_7_RETURN_TO_START      = 7, // 阶段7: ABCD四个货架全部放置完毕，根据导航PID巡航返回起点
    TASK_PHASE_8_MISSION_COMPLETE     = 8  // 阶段8: 已回到起点，电磁刹停锁定，全部任务完成！
} robot_task_phase_t;

/**
 * @brief 阶段0/阶段3（配合摄像头寻找与识别二维码）子模式枚举
 */
typedef enum {
    QR_MODE_NONE_IDLE            = 0, // 未开启寻码
    QR_MODE_AUTO_SWEEP           = 1, // 子模式1: 摄像头未见码，角度PID跟踪往复扫描轨迹寻找二维码
    QR_MODE_VISUAL_ALIGN         = 2, // 子模式2: 摄像头见到码，视觉角度PID+横向PID闭环对准二维码中心
    QR_MODE_RECOGNIZED_DONE      = 3  // 子模式3: 二维码完成识别，刹停锁定当前角度
} qr_scan_submode_t;

/**
 * @brief 小车双闭环 PID 运动控制与多货架任务全局状态结构体
 */
typedef struct {
    // 1. 当前作业阶段、货架顺序进度与比赛计时
    robot_task_phase_t phase;
    qr_scan_submode_t  qr_submode;
    cargo_rack_id_t    current_rack_target;  // 当前正在搬运的货架编号: 0=A, 1=B, 2=C, 3=D, 4=全部完成
    uint8_t            delivered_rack_count; // 已成功放置到终点的货架数量 (0 ~ 4)
    uint8_t            delivered_rack_mask;  // 已完成货架位掩码 (bit0:A, bit1:B, bit2:C, bit3:D)
    bool               mission_completed;    // 全部4个货架放完且已返回起点标志
    uint64_t           game_start_time_ms;   // 扫描 START 二维码后的比赛开始时间戳
    uint64_t           unload_start_time_ms; // 终点放下货架瞬间的时间戳（用于控制倒车退出货架底部）
    bool               unload_backing_off;   // 是否正在执行卸载后倒车退出货架动作

    // 2. 内环：四个 310 编码器电机的 10ms 增量式定速 PID 控制器
    pid_controller_t   pid_wheel[MOTOR_MAX_NUM];
    bool               inner_pid_enabled;

    // 3. 外环A（巡航阶段）：底盘三自由度定速巡航 PID + 直线航向锁定 PID
    pid_controller_t   pid_cruise_vx;
    pid_controller_t   pid_cruise_vy;
    pid_controller_t   pid_cruise_wz;
    pid_controller_t   pid_heading_lock;
    float              heading_lock_ref;
    bool               heading_locked;

    // 4. 外环B（寻码阶段）：配合摄像头寻找/对准二维码的位置式角度 PID 与横向对准 PID
    pid_controller_t   pid_qr_angle;
    pid_controller_t   pid_qr_lateral;
    float              qr_sweep_center_yaw;
    float              qr_sweep_target_yaw;
    float              qr_sweep_dir;
    float              qr_visual_yaw_err;
    float              qr_visual_lat_err;
    bool               qr_recognized_flag;

    // 5. 上位机导航指令输入与平滑过渡值 (m/s, rad/s)
    float              nav_cmd_vx;
    float              nav_cmd_vy;
    float              nav_cmd_wz;
    bool               nav_arrived_flag;
    car_motion_t       smoothed_ref_vel;
    car_motion_t       outer_pid_out_vel;

    // 6. 传感器实测反馈与全局里程计 (m, rad, m/s, V)
    int32_t            encoder_counts[MOTOR_MAX_NUM];
    float              wheel_target_mps[MOTOR_MAX_NUM];
    float              wheel_measured_mps[MOTOR_MAX_NUM];
    car_motion_t       measured_vel;
    float              odom_x_m;
    float              odom_y_m;
    float              odom_yaw_rad;
    imu_data_t         imu;
    bool               imu_ready;
    float              battery_voltage_v;
    int8_t             servo_s1_deg;
    int8_t             servo_s2_deg;
    bool               cargo_lifted;
} robot_cruise_ctrl_t;

// ============================================================================
// 4. 对外 C 语言控制与 PID 接口声明
// ============================================================================

void PID_Init(pid_controller_t *pid,
              float kp, float ki, float kd,
              float max_integral, float integral_sep_thresh,
              float deadband, float min_out, float max_out);
void PID_Reset(pid_controller_t *pid);
float PID_Compute_Positional(pid_controller_t *pid, float target, float measured, float dt_sec);
float PID_Compute_Incremental(pid_controller_t *pid, float target, float measured);

esp_err_t Robot_Cruise_Ctrl_Init(void);
void motor_activate(int command);
void State_Machine(void);

void Robot_Cruise_On_Twist_Msg(const geometry_msgs__msg__Twist *msg);
void Robot_Cruise_On_Servo_S1_Msg(int32_t angle_deg);
void Robot_Cruise_On_Servo_S2_Msg(int32_t cmd_val);
void Robot_Cruise_Set_Phase(robot_task_phase_t new_phase, qr_scan_submode_t qr_mode);
void Robot_Cruise_Adjust_Angle_For_QR(qr_scan_submode_t submode, float yaw_err_rad, float lat_err_m);
void Robot_Cruise_Periodic_Update(float dt_sec);
const robot_cruise_ctrl_t* Robot_Cruise_Get_Context(void);

#ifdef __cplusplus
}
#endif