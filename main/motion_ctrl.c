#include "motion_ctrl.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "ROBOT_PID_CTRL";

// 货架名称字符串表（用于串口日志清晰打印当前目标：A -> B -> C -> D）
static const char *RACK_NAMES[5] = {"RACK_A", "RACK_B", "RACK_C", "RACK_D", "ALL_DONE_RETURN_START"};

// 全局双闭环 PID 运动控制上下文实例
static robot_cruise_ctrl_t g_ctx = {0};

// 最近一次收到上位机指令的时间戳 (ms)
static uint64_t g_last_cmd_ms = 0;

// ============================================================================
// 一、 基础数学与工具函数
// ============================================================================

static uint64_t get_time_ms(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

static float clamp_f(float val, float min_v, float max_v)
{
    if (val > max_v) return max_v;
    if (val < min_v) return min_v;
    return val;
}

static float normalize_pi(float angle_rad)
{
    while (angle_rad > (float)M_PI)  angle_rad -= 2.0f * (float)M_PI;
    while (angle_rad < -(float)M_PI) angle_rad += 2.0f * (float)M_PI;
    return angle_rad;
}

static float smooth_ramp(float current, float target, float max_rate, float dt)
{
    if (dt <= 0.0f || dt > 0.5f) return target;
    float max_step = max_rate * dt;
    float diff = target - current;
    if (diff > max_step)  return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

// ============================================================================
// 二、 完整 C 语言闭环 PID 算法实现（位置式 PID + 增量式 PID）
// ============================================================================

void PID_Init(pid_controller_t *pid,
              float kp, float ki, float kd,
              float max_integral, float integral_sep_thresh,
              float deadband, float min_out, float max_out)
{
    if (pid == NULL) return;
    memset(pid, 0, sizeof(pid_controller_t));
    pid->kp                  = kp;
    pid->ki                  = ki;
    pid->kd                  = kd;
    pid->max_integral        = max_integral;
    pid->integral_sep_thresh = integral_sep_thresh;
    pid->deadband            = deadband;
    pid->min_output          = min_out;
    pid->max_output          = max_out;
    pid->d_filter_alpha      = 0.7f;
}

void PID_Reset(pid_controller_t *pid)
{
    if (pid == NULL) return;
    pid->target     = 0.0f;
    pid->measured   = 0.0f;
    pid->err        = 0.0f;
    pid->err_last   = 0.0f;
    pid->err_prev   = 0.0f;
    pid->integral   = 0.0f;
    pid->d_filtered = 0.0f;
    pid->output     = 0.0f;
}

float PID_Compute_Positional(pid_controller_t *pid, float target, float measured, float dt_sec)
{
    if (pid == NULL || dt_sec <= 0.0001f || dt_sec > 1.0f) {
        return 0.0f;
    }

    pid->target   = target;
    pid->measured = measured;
    pid->err      = target - measured;

    if (fabsf(pid->err) < pid->deadband) {
        pid->err = 0.0f;
        pid->err_last = 0.0f;
        pid->output = 0.0f;
        return 0.0f;
    }

    float p_term = pid->kp * pid->err;

    if (pid->integral_sep_thresh <= 0.0f || fabsf(pid->err) <= pid->integral_sep_thresh) {
        pid->integral += pid->err * dt_sec;
        pid->integral = clamp_f(pid->integral, -pid->max_integral, pid->max_integral);
    } else {
        pid->integral = 0.0f;
    }
    float i_term = pid->ki * pid->integral;

    float raw_deriv = (pid->err - pid->err_last) / dt_sec;
    pid->d_filtered = pid->d_filter_alpha * raw_deriv + (1.0f - pid->d_filter_alpha) * pid->d_filtered;
    float d_term = pid->kd * pid->d_filtered;

    pid->err_prev = pid->err_last;
    pid->err_last = pid->err;

    pid->output = clamp_f(p_term + i_term + d_term, pid->min_output, pid->max_output);
    return pid->output;
}

float PID_Compute_Incremental(pid_controller_t *pid, float target, float measured)
{
    if (pid == NULL) {
        return 0.0f;
    }

    pid->target   = target;
    pid->measured = measured;
    pid->err      = target - measured;

    if (fabsf(target) < 0.05f && fabsf(measured) <= 1.0f) {
        PID_Reset(pid);
        return 0.0f;
    }

    float p_inc = pid->kp * (pid->err - pid->err_last);
    float i_inc = pid->ki * pid->err;
    float d_inc = pid->kd * (pid->err - 2.0f * pid->err_last + pid->err_prev);

    float delta_u = p_inc + i_inc + d_inc;
    if (pid->max_integral > 0.0f) {
        delta_u = clamp_f(delta_u, -pid->max_integral, pid->max_integral);
    }

    pid->output = clamp_f(pid->output + delta_u, pid->min_output, pid->max_output);

    pid->err_prev = pid->err_last;
    pid->err_last = pid->err;

    return pid->output;
}

// ============================================================================
// 三、 内环：10ms (100Hz) 四轮编码器电机增量式定速 PID 实时控制任务
// ============================================================================

#if USE_INTERNAL_10MS_WHEEL_PID
static void Robot_Inner_Wheel_PID_Step(void)
{
    static int32_t last_enc_count[MOTOR_MAX_NUM] = {0};

    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        int32_t cur_count = Encoder_Get_Count(ENCODER_ID_M1 + i);
        float delta_pulse = (float)(cur_count - last_enc_count[i]);
        last_enc_count[i] = cur_count;

        g_ctx.encoder_counts[i] = cur_count;
        g_ctx.wheel_measured_mps[i] = delta_pulse * PULSE_TO_MPS_FACTOR;

        if (g_ctx.inner_pid_enabled) {
            float target_pulse = g_ctx.wheel_target_mps[i] / PULSE_TO_MPS_FACTOR;
            float pwm_cmd = PID_Compute_Incremental(&g_ctx.pid_wheel[i], target_pulse, delta_pulse);
            PwmMotor_Set_Speed((motor_id_t)(MOTOR_ID_M1 + i), (int)lroundf(pwm_cmd));
        }
    }

    float v1 = g_ctx.wheel_measured_mps[0];
    float v2 = g_ctx.wheel_measured_mps[1];
    float v3 = g_ctx.wheel_measured_mps[2];
    float v4 = g_ctx.wheel_measured_mps[3];

    g_ctx.measured_vel.Vx = (v1 + v2 + v3 + v4) * 0.25f;
    g_ctx.measured_vel.Vy = (-v1 + v2 + v3 - v4) * 0.25f;
    g_ctx.measured_vel.Wz = (-v1 + v2 - v3 + v4) / (4.0f * (float)ROBOT_APB);

    if (fabsf(g_ctx.measured_vel.Vx) < 0.001f) g_ctx.measured_vel.Vx = 0.0f;
    if (fabsf(g_ctx.measured_vel.Vy) < 0.001f) g_ctx.measured_vel.Vy = 0.0f;
    if (fabsf(g_ctx.measured_vel.Wz) < 0.001f) g_ctx.measured_vel.Wz = 0.0f;
}

static void Robot_Inner_Wheel_PID_Task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "10ms 4-Wheel Incremental PID Task started on Core %d", xPortGetCoreID());

    vTaskDelay(pdMS_TO_TICKS(50));
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        Robot_Inner_Wheel_PID_Step();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS((int)INNER_PID_PERIOD_MS));
    }
}
#endif

static void set_mecanum_wheel_pid_targets(float vx_mps, float vy_mps, float wz_radps)
{
    float max_vx = g_ctx.cargo_lifted ? MAX_VX_LOADED_MPS   : MAX_VX_UNLOADED_MPS;
    float max_vy = g_ctx.cargo_lifted ? MAX_VY_LOADED_MPS   : MAX_VY_UNLOADED_MPS;
    float max_wz = g_ctx.cargo_lifted ? MAX_WZ_LOADED_RADPS : MAX_WZ_UNLOADED_RADPS;

    vx_mps   = clamp_f(vx_mps,   -max_vx, max_vx);
    vy_mps   = clamp_f(vy_mps,   -max_vy, max_vy);
    wz_radps = clamp_f(wz_radps, -max_wz, max_wz);

    if (fabsf(vx_mps) < 0.004f && fabsf(vy_mps) < 0.004f && fabsf(wz_radps) < 0.004f) {
        g_ctx.inner_pid_enabled = false;
        for (int i = 0; i < MOTOR_MAX_NUM; i++) {
            g_ctx.wheel_target_mps[i] = 0.0f;
            PID_Reset(&g_ctx.pid_wheel[i]);
        }
#if USE_INTERNAL_10MS_WHEEL_PID
        PwmMotor_Stop(MOTOR_ID_ALL, STOP_BRAKE);
#else
        Motion_Stop(STOP_BRAKE);
#endif
        return;
    }

    float w_l1 = vx_mps - vy_mps - wz_radps * (float)ROBOT_APB;
    float w_r1 = vx_mps + vy_mps + wz_radps * (float)ROBOT_APB;
    float w_l2 = vx_mps + vy_mps - wz_radps * (float)ROBOT_APB;
    float w_r2 = vx_mps - vy_mps + wz_radps * (float)ROBOT_APB;

    float max_w = fabsf(w_l1);
    if (fabsf(w_r1) > max_w) max_w = fabsf(w_r1);
    if (fabsf(w_l2) > max_w) max_w = fabsf(w_l2);
    if (fabsf(w_r2) > max_w) max_w = fabsf(w_r2);

    if (max_w > (float)MOTOR_MAX_SPEED) {
        float scale = (float)MOTOR_MAX_SPEED / max_w;
        w_l1 *= scale;
        w_r1 *= scale;
        w_l2 *= scale;
        w_r2 *= scale;
    }

    g_ctx.wheel_target_mps[0] = w_l1;
    g_ctx.wheel_target_mps[1] = w_r1;
    g_ctx.wheel_target_mps[2] = w_l2;
    g_ctx.wheel_target_mps[3] = w_r2;
    g_ctx.inner_pid_enabled   = true;

#if !USE_INTERNAL_10MS_WHEEL_PID
    const float k_comp = (float)MOTOR_WHEEL_CIRCLE / WHEEL_CIRCLE_MM;
    Motion_Ctrl(vx_mps * k_comp, vy_mps * k_comp, wz_radps * k_comp);
#endif
}

static void execute_outer_cruise_pid_control(float ref_vx, float ref_vy, float ref_wz, float dt_sec)
{
    if (fabsf(ref_vx) < 0.004f && fabsf(ref_vy) < 0.004f && fabsf(ref_wz) < 0.004f) {
        motor_activate(0);
        return;
    }

    float vx_trim = PID_Compute_Positional(&g_ctx.pid_cruise_vx, ref_vx, g_ctx.measured_vel.Vx, dt_sec);
    float out_vx  = (fabsf(ref_vx) > 0.004f) ? (ref_vx + vx_trim) : 0.0f;

    float vy_trim = PID_Compute_Positional(&g_ctx.pid_cruise_vy, ref_vy, g_ctx.measured_vel.Vy, dt_sec);
    float out_vy  = (fabsf(ref_vy) > 0.004f) ? (ref_vy + vy_trim) : 0.0f;

    float out_wz = 0.0f;
    if (fabsf(ref_wz) > 0.01f) {
        float wz_trim = PID_Compute_Positional(&g_ctx.pid_cruise_wz, ref_wz, g_ctx.measured_vel.Wz, dt_sec);
        out_wz = ref_wz + wz_trim;
        g_ctx.heading_lock_ref = g_ctx.odom_yaw_rad;
        g_ctx.heading_locked   = false;
        PID_Reset(&g_ctx.pid_heading_lock);
    } else {
        if (!g_ctx.heading_locked) {
            g_ctx.heading_lock_ref = g_ctx.odom_yaw_rad;
            g_ctx.heading_locked   = true;
            PID_Reset(&g_ctx.pid_heading_lock);
        }
        float yaw_err = normalize_pi(g_ctx.heading_lock_ref - g_ctx.odom_yaw_rad);
        out_wz = PID_Compute_Positional(&g_ctx.pid_heading_lock, yaw_err, 0.0f, dt_sec);
    }

    g_ctx.outer_pid_out_vel.Vx = out_vx;
    g_ctx.outer_pid_out_vel.Vy = out_vy;
    g_ctx.outer_pid_out_vel.Wz = out_wz;

    set_mecanum_wheel_pid_targets(out_vx, out_vy, out_wz);
}

// ============================================================================
// 四、 对外核心控制接口与多货架循环+返航状态机实现
// ============================================================================

esp_err_t Robot_Cruise_Ctrl_Init(void)
{
    memset(&g_ctx, 0, sizeof(g_ctx));

    // 1. 初始化四路内环电机增量式 PID 控制器
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        PID_Init(&g_ctx.pid_wheel[i],
                 1.35f, 0.28f, 0.15f,
                 60.0f, 0.0f, 0.05f,
                 -(float)PWM_MOTOR_MAX_VALUE, (float)PWM_MOTOR_MAX_VALUE);
    }

    // 2. 初始化外环定速巡航 PID 与航向保持 PID
    PID_Init(&g_ctx.pid_cruise_vx,    0.45f, 0.30f, 0.02f, 0.20f, 0.25f, 0.005f, -0.12f, 0.12f);
    PID_Init(&g_ctx.pid_cruise_vy,    0.50f, 0.35f, 0.02f, 0.20f, 0.25f, 0.005f, -0.10f, 0.10f);
    PID_Init(&g_ctx.pid_cruise_wz,    0.35f, 0.20f, 0.01f, 0.50f, 0.80f, 0.010f, -0.40f, 0.40f);
    PID_Init(&g_ctx.pid_heading_lock, 2.00f, 0.10f, 0.18f, 0.30f, 0.35f, 0.015f, -0.60f, 0.60f);

    // 3. 初始化配合摄像头找二维码的位置式角度 PID 与横向对准 PID
    PID_Init(&g_ctx.pid_qr_angle,   2.20f, 0.18f, 0.22f, 0.35f, 0.30f, QR_ALIGN_TOLERANCE_RAD,   -0.65f, 0.65f);
    PID_Init(&g_ctx.pid_qr_lateral, 1.50f, 0.12f, 0.10f, 0.20f, 0.15f, QR_ALIGN_TOLERANCE_LAT_M, -0.15f, 0.15f);

    // 4. 初始化底层硬件外设并启动 10ms 四轮编码器增量式 PID 任务
#if USE_INTERNAL_10MS_WHEEL_PID
    Encoder_Init();
    PwmMotor_Init();
    xTaskCreatePinnedToCore(Robot_Inner_Wheel_PID_Task,
                            "Wheel_PID_Task",
                            8 * 1024,
                            NULL,
                            10,
                            NULL,
                            1);
#else
    Motor_Init();
    Motor_Update_PID_Parm(1.35f, 0.28f, 0.15f);
#endif

    // 5. 初始化 MG996 顶升舵机(降至50度)、电池电压 ADC 与板载六轴 IMU
    Servo_Init();
    g_ctx.servo_s1_deg = LIFTER_ANGLE_DOWN_DEG;
    g_ctx.cargo_lifted = false;
    Servo_Set_Angle(LIFTER_SERVO_ID, LIFTER_ANGLE_DOWN_DEG);

    if (Battery_Init() == ESP_OK) {
        g_ctx.battery_voltage_v = Battery_Get_Voltage();
    }
    g_ctx.imu_ready = (Imu_Init() == ESP_OK);

    // 6. 初始化货架顺序：从第1个货架 RACK_A 开始，已送达数量 = 0
    g_ctx.current_rack_target  = RACK_ID_A;
    g_ctx.delivered_rack_count = 0;
    g_ctx.delivered_rack_mask  = 0;
    g_ctx.mission_completed    = false;
    g_ctx.phase                = TASK_PHASE_1_CRUISE_TO_RACK;
    g_ctx.qr_submode           = QR_MODE_NONE_IDLE;
    g_ctx.qr_sweep_dir         = 1.0f;
    g_ctx.game_start_time_ms   = get_time_ms();
    g_last_cmd_ms              = get_time_ms();

    ESP_LOGI(TAG, "Full-Mission PID Controller Initialized. First Target: %s (0/%d delivered)",
             RACK_NAMES[g_ctx.current_rack_target], TOTAL_CARGO_RACK_COUNT);
    return ESP_OK;
}

void motor_activate(int command)
{
    if (command == 0) {
        g_ctx.inner_pid_enabled   = false;
        g_ctx.smoothed_ref_vel.Vx = 0.0f;
        g_ctx.smoothed_ref_vel.Vy = 0.0f;
        g_ctx.smoothed_ref_vel.Wz = 0.0f;
        g_ctx.heading_locked      = false;

        PID_Reset(&g_ctx.pid_cruise_vx);
        PID_Reset(&g_ctx.pid_cruise_vy);
        PID_Reset(&g_ctx.pid_cruise_wz);
        PID_Reset(&g_ctx.pid_heading_lock);
        for (int i = 0; i < MOTOR_MAX_NUM; i++) {
            g_ctx.wheel_target_mps[i] = 0.0f;
            PID_Reset(&g_ctx.pid_wheel[i]);
        }

#if USE_INTERNAL_10MS_WHEEL_PID
        PwmMotor_Stop(MOTOR_ID_ALL, STOP_BRAKE);
#else
        Motion_Stop(STOP_BRAKE);
#endif
    } else {
        PwmMotor_Stop(MOTOR_ID_ALL, STOP_COAST);
    }
}

void Robot_Cruise_Set_Phase(robot_task_phase_t new_phase, qr_scan_submode_t qr_mode)
{
    robot_task_phase_t prev_phase = g_ctx.phase;
    g_ctx.phase      = new_phase;
    g_ctx.qr_submode = qr_mode;
    g_last_cmd_ms    = get_time_ms();

    if (new_phase == TASK_PHASE_0_START_WAIT_QR ||
        new_phase == TASK_PHASE_2_ARRIVED_RACK_STOP ||
        (new_phase == TASK_PHASE_3_QR_SCAN_ALIGN && prev_phase != TASK_PHASE_3_QR_SCAN_ALIGN) ||
        new_phase == TASK_PHASE_8_MISSION_COMPLETE) {
        g_ctx.qr_sweep_center_yaw = g_ctx.odom_yaw_rad;
        g_ctx.qr_sweep_target_yaw = g_ctx.odom_yaw_rad;
        g_ctx.qr_sweep_dir        = 1.0f;
        PID_Reset(&g_ctx.pid_qr_angle);
        PID_Reset(&g_ctx.pid_qr_lateral);
        motor_activate(0);
    }

    ESP_LOGI(TAG, "Set Phase -> %d, QR Submode -> %d (Delivered: %d/%d, Current Rack: %s)",
             (int)new_phase, (int)qr_mode,
             (int)g_ctx.delivered_rack_count, TOTAL_CARGO_RACK_COUNT,
             RACK_NAMES[g_ctx.current_rack_target]);
}

void Robot_Cruise_Adjust_Angle_For_QR(qr_scan_submode_t submode, float yaw_err_rad, float lat_err_m)
{
    if (g_ctx.phase != TASK_PHASE_0_START_WAIT_QR &&
        g_ctx.phase != TASK_PHASE_3_QR_SCAN_ALIGN) {
        g_ctx.qr_sweep_center_yaw = g_ctx.odom_yaw_rad;
        g_ctx.qr_sweep_target_yaw = g_ctx.odom_yaw_rad;
        g_ctx.qr_sweep_dir        = 1.0f;
        PID_Reset(&g_ctx.pid_qr_angle);
        PID_Reset(&g_ctx.pid_qr_lateral);
        g_ctx.phase = TASK_PHASE_3_QR_SCAN_ALIGN;
    }

    g_ctx.qr_submode         = submode;
    g_ctx.qr_visual_yaw_err  = yaw_err_rad;
    g_ctx.qr_visual_lat_err  = lat_err_m;
    g_ctx.qr_recognized_flag = (submode == QR_MODE_RECOGNIZED_DONE);
    g_last_cmd_ms            = get_time_ms();
}

static void execute_qr_scan_align_pid(float dt_sec)
{
    if (g_ctx.qr_submode == QR_MODE_RECOGNIZED_DONE || g_ctx.qr_recognized_flag) {
        motor_activate(0);
        return;
    }

    if (g_ctx.qr_submode == QR_MODE_AUTO_SWEEP) {
        motor_activate(1);
        g_ctx.qr_sweep_target_yaw = normalize_pi(
            g_ctx.qr_sweep_target_yaw + g_ctx.qr_sweep_dir * QR_SEARCH_SWEEP_STEP_RADPS * dt_sec);

        float sweep_offset = normalize_pi(g_ctx.qr_sweep_target_yaw - g_ctx.qr_sweep_center_yaw);
        if (sweep_offset >= QR_SEARCH_SWEEP_MAX_RAD) {
            g_ctx.qr_sweep_dir = -1.0f;
        } else if (sweep_offset <= -QR_SEARCH_SWEEP_MAX_RAD) {
            g_ctx.qr_sweep_dir = 1.0f;
        }

        float angle_err = normalize_pi(g_ctx.qr_sweep_target_yaw - g_ctx.odom_yaw_rad);
        float pid_wz = PID_Compute_Positional(&g_ctx.pid_qr_angle, angle_err, 0.0f, dt_sec);
        set_mecanum_wheel_pid_targets(0.0f, 0.0f, pid_wz);
    } else if (g_ctx.qr_submode == QR_MODE_VISUAL_ALIGN) {
        motor_activate(1);
        float pid_wz = PID_Compute_Positional(&g_ctx.pid_qr_angle,   g_ctx.qr_visual_yaw_err, 0.0f, dt_sec);
        float pid_vy = PID_Compute_Positional(&g_ctx.pid_qr_lateral, g_ctx.qr_visual_lat_err, 0.0f, dt_sec);
        float align_vx = clamp_f(g_ctx.nav_cmd_vx, -0.15f, 0.15f);

        if (fabsf(pid_wz) < 0.005f && fabsf(pid_vy) < 0.005f && fabsf(align_vx) < 0.005f) {
            set_mecanum_wheel_pid_targets(0.0f, 0.0f, 0.0f);
        } else {
            set_mecanum_wheel_pid_targets(align_vx, pid_vy, pid_wz);
        }
    } else {
        motor_activate(0);
    }
}

static void State_Machine_With_Dt(float dt_sec)
{
    if (g_ctx.mission_completed || g_ctx.phase == TASK_PHASE_8_MISSION_COMPLETE) {
        motor_activate(0);
        return;
    }

    switch (g_ctx.phase) {
        // 阶段 0：起点扫描 "START" 二维码，识别后出发前往 RACK_A
        case TASK_PHASE_0_START_WAIT_QR:
        {
            if (g_ctx.qr_recognized_flag || g_ctx.qr_submode == QR_MODE_RECOGNIZED_DONE) {
                motor_activate(0);
                g_ctx.game_start_time_ms  = get_time_ms();
                g_ctx.current_rack_target = RACK_ID_A;
                g_ctx.phase               = TASK_PHASE_1_CRUISE_TO_RACK;
                g_ctx.qr_recognized_flag  = false;
                ESP_LOGI(TAG, "START QR Recognized! Timer started -> Cruising to %s",
                         RACK_NAMES[g_ctx.current_rack_target]);
                break;
            }
            execute_qr_scan_align_pid(dt_sec);
            break;
        }

        // 阶段 1 & 阶段 5：根据导航指令双闭环 PID 定速巡航（去货架 A->B->C->D / 搬货架去终点）
        case TASK_PHASE_1_CRUISE_TO_RACK:
        case TASK_PHASE_5_DELIVER_TO_DEST:
        {
            if (g_ctx.nav_arrived_flag) {
                g_ctx.phase = TASK_PHASE_2_ARRIVED_RACK_STOP;
                g_ctx.qr_sweep_center_yaw = g_ctx.odom_yaw_rad;
                g_ctx.qr_sweep_target_yaw = g_ctx.odom_yaw_rad;
                motor_activate(0);
                break;
            }

            motor_activate(1);
            execute_outer_cruise_pid_control(g_ctx.smoothed_ref_vel.Vx,
                                             g_ctx.smoothed_ref_vel.Vy,
                                             g_ctx.smoothed_ref_vel.Wz,
                                             dt_sec);
            break;
        }

        // 阶段 2：到达当前目标货架处立即停车
        case TASK_PHASE_2_ARRIVED_RACK_STOP:
        {
            motor_activate(0);
            break;
        }

        // 阶段 3：小车用角度 PID 调整角度配合摄像头找到二维码并完成识别
        case TASK_PHASE_3_QR_SCAN_ALIGN:
        {
            execute_qr_scan_align_pid(dt_sec);
            break;
        }

        // 阶段 4：搬起当前货架，进入阶段 5 去终点卸载区
        case TASK_PHASE_4_LIFT_CARGO:
        {
            if (fabsf(g_ctx.nav_cmd_vx) > 0.005f || fabsf(g_ctx.nav_cmd_vy) > 0.005f) {
                motor_activate(1);
                execute_outer_cruise_pid_control(clamp_f(g_ctx.nav_cmd_vx, -0.18f, 0.18f),
                                                 clamp_f(g_ctx.nav_cmd_vy, -0.15f, 0.15f),
                                                 clamp_f(g_ctx.nav_cmd_wz, -0.40f, 0.40f),
                                                 dt_sec);
            } else {
                motor_activate(0);
                g_ctx.servo_s1_deg = LIFTER_ANGLE_UP_DEG;
                g_ctx.cargo_lifted = true;
                Servo_Set_Angle(LIFTER_SERVO_ID, LIFTER_ANGLE_UP_DEG);

                for (int i = 0; i < MOTOR_MAX_NUM; i++) {
                    g_ctx.pid_wheel[i].kp = 1.50f;
                    g_ctx.pid_wheel[i].ki = 0.35f;
                }
                g_ctx.phase = TASK_PHASE_5_DELIVER_TO_DEST;
                g_ctx.nav_arrived_flag = false;
            }
            break;
        }

        // 阶段 6：终点放下货架 -> 倒车退出货架底部 -> 判断继续搬下一个货架(回阶段1) 或 全部4个放完返航(进阶段7)
        case TASK_PHASE_6_UNLOAD_AT_DEST:
        {
            if (g_ctx.unload_backing_off) {
                uint64_t elapsed_ms = get_time_ms() - g_ctx.unload_start_time_ms;
                if (elapsed_ms < UNLOAD_BACKOFF_DURATION_MS) {
                    motor_activate(1);
                    execute_outer_cruise_pid_control(UNLOAD_BACKOFF_SPEED_MPS, 0.0f, 0.0f, dt_sec);
                    break;
                }
                motor_activate(0);
                g_ctx.unload_backing_off = false;
                g_ctx.nav_arrived_flag   = false;

                if (g_ctx.delivered_rack_count >= TOTAL_CARGO_RACK_COUNT) {
                    g_ctx.current_rack_target = RACK_ALL_FINISHED;
                    g_ctx.phase               = TASK_PHASE_7_RETURN_TO_START;
                    ESP_LOGI(TAG, "All 4 Racks (A,B,C,D) Delivered! Entering Phase 7: Returning to Start Point.");
                } else {
                    g_ctx.phase = TASK_PHASE_1_CRUISE_TO_RACK;
                    ESP_LOGI(TAG, "Progress: %d/%d delivered. Next Target -> %s",
                             (int)g_ctx.delivered_rack_count, TOTAL_CARGO_RACK_COUNT,
                             RACK_NAMES[g_ctx.current_rack_target]);
                }
            } else {
                motor_activate(0);
            }
            break;
        }

        // 阶段 7：ABCD 四个货架已全部放置完毕，根据导航指令双闭环 PID 巡航返回起点
        case TASK_PHASE_7_RETURN_TO_START:
        {
            if (g_ctx.nav_arrived_flag) {
                g_ctx.phase             = TASK_PHASE_8_MISSION_COMPLETE;
                g_ctx.mission_completed = true;
                motor_activate(0);
                ESP_LOGI(TAG, "Returned to Start Point! Mission 100%% Complete (4/4 Racks Delivered)!");
                break;
            }

            motor_activate(1);
            execute_outer_cruise_pid_control(g_ctx.smoothed_ref_vel.Vx,
                                             g_ctx.smoothed_ref_vel.Vy,
                                             g_ctx.smoothed_ref_vel.Wz,
                                             dt_sec);
            break;
        }

        // 阶段 8：已回到起点，任务全部完成，保持电磁刹车锁定
        case TASK_PHASE_8_MISSION_COMPLETE:
        default:
        {
            motor_activate(0);
            break;
        }
    }
}

void State_Machine(void)
{
    State_Machine_With_Dt(0.05f);
}

void Robot_Cruise_On_Twist_Msg(const geometry_msgs__msg__Twist *msg)
{
    if (msg == NULL) return;

    g_last_cmd_ms = get_time_ms();

    g_ctx.nav_cmd_vx = (float)msg->linear.x;
    g_ctx.nav_cmd_vy = (float)msg->linear.y;
    g_ctx.nav_cmd_wz = (float)msg->angular.z;

    int mode_flag = (int)lroundf((float)msg->linear.z);

    if (mode_flag == 1) {
        g_ctx.nav_arrived_flag = true;
        if (g_ctx.phase == TASK_PHASE_7_RETURN_TO_START ||
            g_ctx.delivered_rack_count >= TOTAL_CARGO_RACK_COUNT) {
            g_ctx.mission_completed = true;
            Robot_Cruise_Set_Phase(TASK_PHASE_8_MISSION_COMPLETE, QR_MODE_NONE_IDLE);
            ESP_LOGI(TAG, "Arrived at Start Point -> Mission Completed!");
        } else {
            Robot_Cruise_Set_Phase(TASK_PHASE_2_ARRIVED_RACK_STOP, QR_MODE_NONE_IDLE);
        }
    } else if (mode_flag == 2) {
        g_ctx.nav_arrived_flag = true;
        Robot_Cruise_Adjust_Angle_For_QR(QR_MODE_AUTO_SWEEP, 0.0f, 0.0f);
    } else if (mode_flag == 3) {
        float yaw_err = (fabsf((float)msg->angular.x) > 0.0001f)
                        ? (float)msg->angular.x
                        : (float)msg->angular.z;
        Robot_Cruise_Adjust_Angle_For_QR(QR_MODE_VISUAL_ALIGN, yaw_err, (float)msg->linear.y);
    } else if (mode_flag == 4) {
        Robot_Cruise_Adjust_Angle_For_QR(QR_MODE_RECOGNIZED_DONE, 0.0f, 0.0f);
    } else if (mode_flag == 5) {
        g_ctx.nav_arrived_flag = false;
        Robot_Cruise_Set_Phase(TASK_PHASE_7_RETURN_TO_START, QR_MODE_NONE_IDLE);
    } else if (mode_flag == 6) {
        g_ctx.nav_arrived_flag  = true;
        g_ctx.mission_completed = true;
        Robot_Cruise_Set_Phase(TASK_PHASE_8_MISSION_COMPLETE, QR_MODE_NONE_IDLE);
    } else {
        if (g_ctx.mission_completed) {
            motor_activate(0);
            return;
        }

        if (fabsf(g_ctx.nav_cmd_vx) < 0.004f &&
            fabsf(g_ctx.nav_cmd_vy) < 0.004f &&
            fabsf(g_ctx.nav_cmd_wz) < 0.004f) {
            motor_activate(0);
            return;
        }

        if (g_ctx.phase == TASK_PHASE_3_QR_SCAN_ALIGN || g_ctx.phase == TASK_PHASE_0_START_WAIT_QR) {
            g_ctx.qr_submode        = QR_MODE_VISUAL_ALIGN;
            g_ctx.qr_visual_yaw_err = g_ctx.nav_cmd_wz;
            g_ctx.qr_visual_lat_err = g_ctx.nav_cmd_vy;
        } else {
            g_ctx.nav_arrived_flag = false;
            if (g_ctx.cargo_lifted) {
                g_ctx.phase = TASK_PHASE_5_DELIVER_TO_DEST;
            } else if (g_ctx.delivered_rack_count >= TOTAL_CARGO_RACK_COUNT) {
                g_ctx.phase = TASK_PHASE_7_RETURN_TO_START;
            } else {
                g_ctx.phase = TASK_PHASE_1_CRUISE_TO_RACK;
            }
        }
    }
}

void Robot_Cruise_On_Servo_S1_Msg(int32_t angle_deg)
{
    int16_t angle = (int16_t)clamp_f((float)angle_deg, (float)SERVO_S1_MIN_ANGLE, (float)SERVO_S1_MAX_ANGLE);
    g_ctx.servo_s1_deg = angle;
    g_last_cmd_ms      = get_time_ms();

    if (angle >= LIFTER_ANGLE_UP_DEG) {
        g_ctx.nav_cmd_vx = 0.0f;
        g_ctx.nav_cmd_vy = 0.0f;
        g_ctx.nav_cmd_wz = 0.0f;
        g_ctx.phase      = TASK_PHASE_4_LIFT_CARGO;
        State_Machine_With_Dt(0.05f);
        ESP_LOGI(TAG, "Lifted %s (S1=%d deg) -> Cruising to Destination Zone.",
                 RACK_NAMES[g_ctx.current_rack_target], angle);
    } else {
        bool was_lifted = g_ctx.cargo_lifted;
        motor_activate(0);
        g_ctx.cargo_lifted = false;
        Servo_Set_Angle(LIFTER_SERVO_ID, angle);

        for (int i = 0; i < MOTOR_MAX_NUM; i++) {
            g_ctx.pid_wheel[i].kp = 1.35f;
            g_ctx.pid_wheel[i].ki = 0.28f;
        }

        if (was_lifted || g_ctx.phase == TASK_PHASE_5_DELIVER_TO_DEST || g_ctx.phase == TASK_PHASE_6_UNLOAD_AT_DEST) {
            if (g_ctx.current_rack_target < RACK_ALL_FINISHED) {
                g_ctx.delivered_rack_mask |= (uint8_t)(1U << (uint8_t)g_ctx.current_rack_target);
                g_ctx.delivered_rack_count++;
                ESP_LOGI(TAG, "%s Unloaded at Destination! Total Delivered: %d/%d",
                         RACK_NAMES[g_ctx.current_rack_target],
                         (int)g_ctx.delivered_rack_count, TOTAL_CARGO_RACK_COUNT);

                if (g_ctx.delivered_rack_count >= TOTAL_CARGO_RACK_COUNT) {
                    g_ctx.current_rack_target = RACK_ALL_FINISHED;
                } else {
                    g_ctx.current_rack_target = (cargo_rack_id_t)(g_ctx.current_rack_target + 1);
                }
            }

            g_ctx.phase                = TASK_PHASE_6_UNLOAD_AT_DEST;
            g_ctx.unload_start_time_ms = get_time_ms();
            g_ctx.unload_backing_off   = true;
        }
    }
}

void Robot_Cruise_On_Servo_S2_Msg(int32_t cmd_val)
{
    g_last_cmd_ms = get_time_ms();

    if (cmd_val >= 100 && cmd_val <= 108) {
        robot_task_phase_t target_phase = (robot_task_phase_t)(cmd_val - 100);
        qr_scan_submode_t sub = (target_phase == TASK_PHASE_0_START_WAIT_QR ||
                                 target_phase == TASK_PHASE_3_QR_SCAN_ALIGN)
                                ? QR_MODE_AUTO_SWEEP
                                : QR_MODE_NONE_IDLE;
        if (target_phase == TASK_PHASE_8_MISSION_COMPLETE) {
            g_ctx.mission_completed = true;
        }
        Robot_Cruise_Set_Phase(target_phase, sub);
        return;
    }

    if (cmd_val >= 201 && cmd_val <= 204) {
        g_ctx.current_rack_target = (cargo_rack_id_t)(cmd_val - 201);
        ESP_LOGI(TAG, "Target Rack manually set to %s", RACK_NAMES[g_ctx.current_rack_target]);
        return;
    }

    if (cmd_val == 299) {
        motor_activate(0);
        g_ctx.current_rack_target  = RACK_ID_A;
        g_ctx.delivered_rack_count = 0;
        g_ctx.delivered_rack_mask  = 0;
        g_ctx.mission_completed    = false;
        g_ctx.unload_backing_off   = false;
        g_ctx.odom_x_m             = 0.0f;
        g_ctx.odom_y_m             = 0.0f;
        g_ctx.odom_yaw_rad         = 0.0f;
        g_ctx.game_start_time_ms   = get_time_ms();
        Robot_Cruise_Set_Phase(TASK_PHASE_1_CRUISE_TO_RACK, QR_MODE_NONE_IDLE);
        ESP_LOGI(TAG, "Mission Reset -> Starting from RACK_A (0/4).");
        return;
    }

    int16_t angle = (int16_t)clamp_f((float)cmd_val, (float)SERVO_S2_MIN_ANGLE, (float)SERVO_S2_MAX_ANGLE);
    g_ctx.servo_s2_deg = angle;
    Servo_Set_Angle(SERVO_ID_S2, angle);
}

void Robot_Cruise_Periodic_Update(float dt_sec)
{
    if (dt_sec <= 0.0001f || dt_sec > 0.5f) {
        dt_sec = 0.05f;
    }

#if !USE_INTERNAL_10MS_WHEEL_PID
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        g_ctx.encoder_counts[i] = Encoder_Get_Count(ENCODER_ID_M1 + i);
    }
    const float k_read = WHEEL_CIRCLE_MM / (float)MOTOR_WHEEL_CIRCLE;
    float raw_v[MOTOR_MAX_NUM] = {0};
    Motor_Get_Speed(&raw_v[0], &raw_v[1], &raw_v[2], &raw_v[3]);
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        g_ctx.wheel_measured_mps[i] = raw_v[i] * k_read;
    }
    car_motion_t raw_car = {0};
    Motion_Get_Speed(&raw_car);
    g_ctx.measured_vel.Vx = raw_car.Vx * k_read;
    g_ctx.measured_vel.Vy = raw_car.Vy * k_read;
    g_ctx.measured_vel.Wz = raw_car.Wz * k_read;
#endif

    float fused_wz = g_ctx.measured_vel.Wz;
    if (g_ctx.imu_ready && Imu_Read(&g_ctx.imu) == ESP_OK) {
        float imu_gz_rad = g_ctx.imu.gyro_dps[2] * ((float)M_PI / 180.0f);
        fused_wz = 0.70f * imu_gz_rad + 0.30f * g_ctx.measured_vel.Wz;
        g_ctx.measured_vel.Wz = fused_wz;
    }

    float cos_h = cosf(g_ctx.odom_yaw_rad);
    float sin_h = sinf(g_ctx.odom_yaw_rad);
    g_ctx.odom_x_m += (g_ctx.measured_vel.Vx * cos_h - g_ctx.measured_vel.Vy * sin_h) * dt_sec;
    g_ctx.odom_y_m += (g_ctx.measured_vel.Vx * sin_h + g_ctx.measured_vel.Vy * cos_h) * dt_sec;
    g_ctx.odom_yaw_rad = normalize_pi(g_ctx.odom_yaw_rad + fused_wz * dt_sec);

    g_ctx.battery_voltage_v = Battery_Get_Voltage();

    bool is_autonomous_subaction = ((g_ctx.phase == TASK_PHASE_0_START_WAIT_QR ||
                                     g_ctx.phase == TASK_PHASE_3_QR_SCAN_ALIGN) &&
                                    g_ctx.qr_submode == QR_MODE_AUTO_SWEEP) ||
                                   (g_ctx.phase == TASK_PHASE_6_UNLOAD_AT_DEST &&
                                    g_ctx.unload_backing_off);

    if (!is_autonomous_subaction && (get_time_ms() - g_last_cmd_ms) > CMD_WATCHDOG_TIMEOUT_MS) {
        motor_activate(0);
        return;
    }

    g_ctx.smoothed_ref_vel.Vx = smooth_ramp(
        g_ctx.smoothed_ref_vel.Vx, g_ctx.nav_cmd_vx, ACCEL_MAX_LINEAR_MPS2, dt_sec);
    g_ctx.smoothed_ref_vel.Vy = smooth_ramp(
        g_ctx.smoothed_ref_vel.Vy, g_ctx.nav_cmd_vy, ACCEL_MAX_LINEAR_MPS2, dt_sec);
    g_ctx.smoothed_ref_vel.Wz = smooth_ramp(
        g_ctx.smoothed_ref_vel.Wz, g_ctx.nav_cmd_wz, ACCEL_MAX_ANGULAR_RADPS2, dt_sec);

    State_Machine_With_Dt(dt_sec);
}

const robot_cruise_ctrl_t* Robot_Cruise_Get_Context(void)
{
    return &g_ctx;
}