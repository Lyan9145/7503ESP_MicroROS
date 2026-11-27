#include "motor.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "battery.h"
#include "encoder.h"
#include "params.h"
#include "pid_ctrl.h"
#include "pwm_motor.h"


static const char *TAG = "MOTOR";

// 每个计数对应的速度（m/s per count per period）
// Speed of one encoder count per PID period (m/s)
#define MPS_PER_COUNT (MOTOR_WHEEL_CIRCLE / MOTOR_ENCODER_CIRCLE / MOTOR_PID_PERIOD)
// 电池电压采样周期（PID周期数）与滤波时间常数
// Battery sampling interval (PID periods) and low-pass time constant
#define BATTERY_EVERY 10
#define BATTERY_TAU_S 0.5f
// 前馈补偿系数限幅，避免电压读数异常时输出过大
// Limit of the battery compensation factor, against bogus voltage readings
#define BATTERY_COMP_MIN 0.7f
#define BATTERY_COMP_MAX 1.5f
// 估算可达速度时保留的PWM余量
// PWM headroom kept when estimating the reachable speed
#define PWM_HEADROOM 0.9f

// PID电机控制器 PID motor controllers
static pid_ctrl_block_handle_t pid_motor[MOTOR_MAX_NUM];

static portMUX_TYPE motor_lock = portMUX_INITIALIZER_UNLOCKED;
// 目标速度（m/s，限速后）Target wheel speeds (m/s, after the speed limit)
static float target_mps[MOTOR_MAX_NUM];
static volatile bool pid_enable;
static motor_state_t state;

static void apply_pid_params(void)
{
    pid_ctrl_parameter_t p = {
        .kp = g_params.motor_kp,
        .ki = g_params.motor_ki,
        .kd = g_params.motor_kd,
        .cal_type = PID_CAL_TYPE_INCREMENTAL,
        .max_output = PWM_MOTOR_MAX_VALUE,
        .min_output = -PWM_MOTOR_MAX_VALUE,
        .max_integral = 1000,
        .min_integral = -1000,
    };
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        pid_update_parameters(pid_motor[i], &p);
    }
}

static float battery_comp(float v_batt)
{
    const float v_nom = g_params.battery_v_nominal;
    if (v_nom <= 0.0f || !isfinite(v_batt) || v_batt < 1.0f) {
        return 1.0f;
    }
    return fminf(fmaxf(v_nom / v_batt, BATTERY_COMP_MIN), BATTERY_COMP_MAX);
}

// 前馈：pwm = sign(v)*offset + gain*v，再乘电池补偿
// Feedforward: pwm = sign(v) * offset + gain * v, times the battery compensation
static float feedforward(int i, float v, float comp)
{
    const float gain = g_params.motor_ff_gain[i];
    if (gain <= 0.0f || v == 0.0f) {
        return 0.0f;
    }
    const float off = g_params.motor_ff_offset[i];
    return comp * (copysignf(off, v) + gain * v);
}

// 按前馈模型求当前电压下所有轮子都能达到的统一缩放比例（<=1）。
// 单个轮子饱和会让其余轮子照常转动，使小车偏离方向；统一缩放保持运动方向不变。
// Common scale (<= 1) so that every wheel stays within reach at the present voltage. A
// single saturated wheel would make the robot veer; scaling all wheels keeps the direction.
static float reach_scale(const float target[MOTOR_MAX_NUM], float comp)
{
    float scale = 1.0f;
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        const float gain = g_params.motor_ff_gain[i];
        const float v = fabsf(target[i]);
        if (gain <= 0.0f || v < 1e-4f) {
            continue;
        }
        const float pwm_avail = PWM_HEADROOM * PWM_MOTOR_MAX_VALUE / comp -
                                g_params.motor_ff_offset[i];
        const float v_reach = pwm_avail / gain;
        if (v_reach > 0.0f && v > v_reach) {
            scale = fminf(scale, v_reach / v);
        }
    }
    return scale;
}

static void Motor_PID_Ctrl(float v_batt)
{
    static int last_count[MOTOR_MAX_NUM];
    static bool first = true;
    float target[MOTOR_MAX_NUM];
    portENTER_CRITICAL(&motor_lock);
    memcpy(target, target_mps, sizeof(target));
    portEXIT_CRITICAL(&motor_lock);

    const float comp = battery_comp(v_batt);
    const float scale = reach_scale(target, comp);
    motor_state_t s;
    s.battery_voltage = v_batt;
    s.speed_scale = scale;
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        const int count = Encoder_Get_Count(ENCODER_ID_M1 + i);
        const int pulses = first ? 0 : count - last_count[i];
        last_count[i] = count;
        s.speed[i] = pulses * MPS_PER_COUNT;
        s.target[i] = target[i] * scale;
        s.feedforward[i] = 0.0f;
        s.output[i] = 0.0f;
        if (pid_enable) {
            float pid_out = 0.0f;
            pid_compute(pid_motor[i], s.target[i] / MPS_PER_COUNT - pulses, &pid_out);
            const float ff = feedforward(i, s.target[i], comp);
            float out = ff + pid_out;
            if (out > PWM_MOTOR_MAX_VALUE) out = PWM_MOTOR_MAX_VALUE;
            if (out < -PWM_MOTOR_MAX_VALUE) out = -PWM_MOTOR_MAX_VALUE;
            PwmMotor_Set_Speed(MOTOR_ID_M1 + i, (int)out);
            s.feedforward[i] = ff;
            s.output[i] = out;
        }
    }
    first = false;
    portENTER_CRITICAL(&motor_lock);
    state = s;
    portEXIT_CRITICAL(&motor_lock);
}


static void Motor_Task(void *arg)
{
    ESP_LOGI(TAG, "Start Motor_Task with core:%d", xPortGetCoreID());
    pid_ctrl_config_t pid_config = {
        .init_param = {
            .kp = g_params.motor_kp,
            .ki = g_params.motor_ki,
            .kd = g_params.motor_kd,
            .cal_type = PID_CAL_TYPE_INCREMENTAL,
            .max_output = PWM_MOTOR_MAX_VALUE,
            .min_output = -PWM_MOTOR_MAX_VALUE,
            .max_integral = 1000,
            .min_integral = -1000,
        },
    };
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        ESP_ERROR_CHECK(pid_new_control_block(&pid_config, &pid_motor[i]));
    }
    uint32_t params_version = Params_Version();

    float v_batt = Battery_Get_Voltage();
    int battery_tick = 0;
    const float battery_alpha = (BATTERY_EVERY * MOTOR_PID_PERIOD * 1e-3f) /
                                (BATTERY_TAU_S + BATTERY_EVERY * MOTOR_PID_PERIOD * 1e-3f);

    vTaskDelay(pdMS_TO_TICKS(100));
    TickType_t lastWakeTime = xTaskGetTickCount();
    while (1)
    {
        if (Params_Version() != params_version) {
            params_version = Params_Version();
            apply_pid_params();
        }
        // 只有本任务读取ADC，其它模块读取滤波后的缓存值
        // Only this task reads the ADC; others use the filtered cached value
        if (++battery_tick >= BATTERY_EVERY) {
            battery_tick = 0;
            const float v = Battery_Get_Voltage();
            if (isfinite(v)) {
                v_batt = isfinite(v_batt) ? v_batt + battery_alpha * (v - v_batt) : v;
                Battery_Set_Filtered_Voltage(v_batt);
            }
        }
        Motor_PID_Ctrl(v_batt);
        vTaskDelayUntil(&lastWakeTime, MOTOR_PID_PERIOD);
    }
}

// 设置电机速度，单位：m/s。任一轮超过 motor.max_speed 时四轮按同一比例缩小。
// Set the wheel speeds in m/s. If any wheel exceeds motor.max_speed, all four are scaled
// by the same factor so the direction of motion is kept.
void Motor_Set_Speed(float speed_m1, float speed_m2, float speed_m3, float speed_m4)
{
    float v[MOTOR_MAX_NUM] = {speed_m1, speed_m2, speed_m3, speed_m4};
    float vmax = 0.0f;
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        if (!isfinite(v[i])) {
            v[i] = 0.0f;
        }
        vmax = fmaxf(vmax, fabsf(v[i]));
    }
    const float limit = g_params.motor_max_speed;
    const float scale = vmax > limit ? limit / vmax : 1.0f;
    portENTER_CRITICAL(&motor_lock);
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        target_mps[i] = v[i] * scale;
    }
    portEXIT_CRITICAL(&motor_lock);
    pid_enable = true;
}

// 读取当前电机速度值
// Read the current motor speed value
void Motor_Get_Speed(float* speed_m1, float* speed_m2, float* speed_m3, float* speed_m4)
{
    portENTER_CRITICAL(&motor_lock);
    *speed_m1 = state.speed[0];
    *speed_m2 = state.speed[1];
    *speed_m3 = state.speed[2];
    *speed_m4 = state.speed[3];
    portEXIT_CRITICAL(&motor_lock);
}

void Motor_Get_State(motor_state_t *out)
{
    portENTER_CRITICAL(&motor_lock);
    *out = state;
    portEXIT_CRITICAL(&motor_lock);
}


// 电机停止，brake=true表示刹车停止，brake=false表示滑行停止。
// The motor stops. brake=true indicates that the brake stops, and brake=false indicates that the coasting stops.
void Motor_Stop(bool brake)
{
    Motor_Set_Speed(0, 0, 0, 0);
    pid_enable = false;
    PwmMotor_Stop(MOTOR_ID_ALL, brake);
}

// 初始化编码器电机。需先调用 Params_Init()。
// Initialize the encoder motors. Params_Init() must have run.
void Motor_Init(void)
{
    Encoder_Init();
    PwmMotor_Init();

    xTaskCreatePinnedToCore(Motor_Task, "Motor_Task", 10*1024, NULL, 10, NULL, 1);
}
