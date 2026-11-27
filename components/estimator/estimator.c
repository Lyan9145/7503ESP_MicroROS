#include "estimator.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "car_motion.h"
#include "encoder.h"
#include "heading_ctrl.h"
#include "imu.h"
#include "motor.h"
#include "params.h"

static const char *TAG = "ESTIMATOR";

#define GRAVITY 9.80665f
#define DEG_TO_RAD ((float)M_PI / 180.0f)
#define WHEEL_M_PER_COUNT ((float)MOTOR_WHEEL_CIRCLE / 1000.0f / (float)MOTOR_ENCODER_CIRCLE)

#define CALIB_SAMPLES 100
#define CALIB_MAX_GYRO_STD 0.02f     // rad/s, larger means the robot moved during calibration
#define SAMPLE_QUEUE_LEN 20
#define HISTORY_LEN 128              // 1.28 s of poses for SLAM delay compensation

#define WHEEL_VAR_VX (0.03f * 0.03f)
#define WHEEL_VAR_VY (0.05f * 0.05f)
#define ZERO_RATE_VAR (0.003f * 0.003f)
#define STILL_CYCLES 20              // encoders unchanged for 0.2 s
#define STILL_MAX_RATE 0.03f         // rad/s, bias-corrected gyro limit for standstill
#define ALPHA_FILTER_TAU 0.03f       // s, yaw acceleration low-pass

#define SLAM_GATE 16.27f             // chi2, 3 DOF, 99.9 %
#define SLAM_MIN_VAR_POS (0.02f * 0.02f)
#define SLAM_MIN_VAR_YAW (0.01f * 0.01f)
#define SLAM_REJECTS_BEFORE_RESET 5

// IMU 传感器轴到机体 FLU 轴的映射，由倾斜/旋转实测确定。
// Maps IMU sensor axes onto body FLU axes; determined by tilt/spin tests.
static const float IMU_TO_BODY[3][3] = {
    {1.0f, 0.0f, 0.0f},
    {0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 1.0f},
};

typedef struct {
    int64_t t_us;
    float x, y, yaw;
} pose_stamped_t;

typedef struct {
    int64_t t_us;
    float z[3];
    float var[3];
} slam_meas_t;

static QueueHandle_t sample_queue;
static QueueHandle_t slam_queue;
static portMUX_TYPE cmd_lock = portMUX_INITIALIZER_UNLOCKED;
static float cmd_vel[3];
static bool cmd_received;
static volatile bool heading_hold_enabled = true;
static volatile bool cmd_is_zero = true;

static bool imu_available;
static float level_rot[3][3]; // IMU frame -> levelled body frame (mounting map included)

static ekf_t ekf;
static heading_ctrl_t heading_ctrl;
static pose_stamped_t history[HISTORY_LEN];
static int history_head;
static int history_count;
static bool slam_initialised;
static int slam_reject_streak;
static uint32_t slam_accepted;
static uint32_t slam_rejected;

static void mat3_vec(const float m[3][3], const float v[3], float out[3])
{
    for (int i = 0; i < 3; i++) {
        out[i] = m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
    }
}

static void mat3_mul(const float a[3][3], const float b[3][3], float out[3][3])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
}

// 求把重力方向 u 转到 +z 的旋转（Rodrigues），只修正横滚和俯仰。
// Rotation taking the measured gravity direction u onto +z (Rodrigues); corrects roll/pitch only.
static void level_rotation(const float u[3], float R[3][3])
{
    const float k[3] = {u[1], -u[0], 0.0f}; // u x ez
    const float s = sqrtf(k[0] * k[0] + k[1] * k[1]);
    const float c = u[2];
    memset(R, 0, sizeof(float) * 9);
    R[0][0] = R[1][1] = R[2][2] = 1.0f;
    if (s < 1e-6f) {
        return;
    }
    const float kx = k[0] / s;
    const float ky = k[1] / s;
    const float K[3][3] = {{0, 0, ky}, {0, 0, -kx}, {-ky, kx, 0}};
    float K2[3][3];
    mat3_mul(K, K, K2);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R[i][j] += s * K[i][j] + (1.0f - c) * K2[i][j];
        }
    }
}

static void imu_to_body(const imu_data_t *imu, float gyro[3], float accel[3])
{
    float g[3], a[3];
    for (int i = 0; i < 3; i++) {
        g[i] = imu->gyro_dps[i] * DEG_TO_RAD;
        a[i] = imu->accel_g[i] * GRAVITY;
    }
    mat3_vec(level_rot, g, gyro);
    mat3_vec(level_rot, a, accel);
}

// 静止约 1 s：估计陀螺零偏，并由重力方向求水平校正。
// About 1 s at rest: estimate the gyro bias and level the IMU from the gravity direction.
static void calibrate(float *gyro_bias, float *gyro_bias_var)
{
    memcpy(level_rot, IMU_TO_BODY, sizeof(level_rot));
    *gyro_bias = 0.0f;
    *gyro_bias_var = 0.05f * 0.05f;
    if (!imu_available) {
        return;
    }

    float acc_sum[3] = {0};
    float gz_sum = 0.0f;
    float gz_sq = 0.0f;
    int n = 0;
    TickType_t wake = xTaskGetTickCount();
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        imu_data_t imu;
        if (Imu_Read(&imu) == ESP_OK) {
            float g[3], a[3];
            imu_to_body(&imu, g, a);
            for (int k = 0; k < 3; k++) {
                acc_sum[k] += a[k];
            }
            gz_sum += g[2];
            gz_sq += g[2] * g[2];
            n++;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(ESTIMATOR_PERIOD_MS));
    }
    if (n < CALIB_SAMPLES / 2) {
        ESP_LOGW(TAG, "calibration: only %d IMU samples", n);
        return;
    }

    const float mean_gz = gz_sum / n;
    const float std_gz = sqrtf(fmaxf(gz_sq / n - mean_gz * mean_gz, 0.0f));
    if (std_gz < CALIB_MAX_GYRO_STD) {
        *gyro_bias = mean_gz;
        *gyro_bias_var = 0.002f * 0.002f;
    } else {
        ESP_LOGW(TAG, "calibration: robot moving (gyro z std %.3f rad/s)", std_gz);
    }

    const float norm = sqrtf(acc_sum[0] * acc_sum[0] + acc_sum[1] * acc_sum[1] +
                             acc_sum[2] * acc_sum[2]);
    if (norm < 1e-3f) {
        return;
    }
    const float u[3] = {acc_sum[0] / norm, acc_sum[1] / norm, acc_sum[2] / norm};
    if (u[2] < cosf(20.0f * DEG_TO_RAD)) {
        // Gravity is far from body +z: IMU_TO_BODY is wrong or the floor is steep.
        ESP_LOGW(TAG, "calibration: gravity (%.2f %.2f %.2f) not along +z, leveling skipped",
                 u[0], u[1], u[2]);
        return;
    }
    float R[3][3], combined[3][3];
    level_rotation(u, R);
    mat3_mul(R, IMU_TO_BODY, combined);
    memcpy(level_rot, combined, sizeof(level_rot));
    ESP_LOGI(TAG, "calibrated: gyro bias %.4f rad/s, tilt %.2f deg", *gyro_bias,
             acosf(u[2]) / DEG_TO_RAD);
}

static void history_push(int64_t t_us, const float *x)
{
    history[history_head] = (pose_stamped_t){t_us, x[EKF_PX], x[EKF_PY], x[EKF_YAW]};
    history_head = (history_head + 1) % HISTORY_LEN;
    if (history_count < HISTORY_LEN) {
        history_count++;
    }
}

static const pose_stamped_t *history_lookup(int64_t t_us)
{
    const pose_stamped_t *best = NULL;
    int64_t best_dt = INT64_MAX;
    for (int i = 0; i < history_count; i++) {
        const pose_stamped_t *p = &history[i];
        int64_t dt = llabs(p->t_us - t_us);
        if (dt < best_dt) {
            best_dt = dt;
            best = p;
        }
    }
    return best;
}

// 对历史位姿施加刚体变换 (dx, dy, dyaw)：先绕原点旋转再平移。
// Apply the rigid transform (rotate about the origin by dyaw, then translate) to the history.
static void history_transform(float dx, float dy, float dyaw)
{
    const float c = cosf(dyaw);
    const float s = sinf(dyaw);
    for (int i = 0; i < history_count; i++) {
        pose_stamped_t *p = &history[i];
        const float x = c * p->x - s * p->y + dx;
        const float y = s * p->x + c * p->y + dy;
        p->x = x;
        p->y = y;
        p->yaw = ekf_wrap_angle(p->yaw + dyaw);
    }
}

static void process_slam(const slam_meas_t *m)
{
    // 把 SLAM 位姿与“测量时刻→当前”的里程增量组合，得到当前时刻的量测。
    // Compose the SLAM pose with the motion since its stamp to get a current-time measurement.
    const pose_stamped_t *h = history_lookup(m->t_us);
    float d[3] = {0};
    if (h != NULL) {
        const float ch = cosf(h->yaw);
        const float sh = sinf(h->yaw);
        const float dxw = ekf.x[EKF_PX] - h->x;
        const float dyw = ekf.x[EKF_PY] - h->y;
        d[0] = ch * dxw + sh * dyw;
        d[1] = -sh * dxw + ch * dyw;
        d[2] = ekf_wrap_angle(ekf.x[EKF_YAW] - h->yaw);
    }
    const float cz = cosf(m->z[2]);
    const float sz = sinf(m->z[2]);
    const float z[3] = {
        m->z[0] + cz * d[0] - sz * d[1],
        m->z[1] + sz * d[0] + cz * d[1],
        ekf_wrap_angle(m->z[2] + d[2]),
    };
    const float var[3] = {
        fmaxf(m->var[0], SLAM_MIN_VAR_POS),
        fmaxf(m->var[1], SLAM_MIN_VAR_POS),
        fmaxf(m->var[2], SLAM_MIN_VAR_YAW),
    };

    float d2 = 0.0f;
    if (slam_initialised && ekf_update_pose(&ekf, z, var, SLAM_GATE, &d2)) {
        slam_accepted++;
        slam_reject_streak = 0;
        return;
    }
    if (slam_initialised && ++slam_reject_streak < SLAM_REJECTS_BEFORE_RESET) {
        slam_rejected++;
        return;
    }

    // 首次定位或持续不一致：视为坐标系切换，整体平移估计器和航向参考。
    // First fix or persistent disagreement: treat it as a frame change and move the
    // estimator, its history and the heading reference together.
    const float dyaw = ekf_wrap_angle(z[2] - ekf.x[EKF_YAW]);
    const float c = cosf(dyaw);
    const float s = sinf(dyaw);
    const float tx = z[0] - (c * ekf.x[EKF_PX] - s * ekf.x[EKF_PY]);
    const float ty = z[1] - (s * ekf.x[EKF_PX] + c * ekf.x[EKF_PY]);
    history_transform(tx, ty, dyaw);
    ekf_reset_pose(&ekf, z, var);
    heading_ctrl_shift(&heading_ctrl, dyaw);
    slam_initialised = true;
    slam_reject_streak = 0;
    slam_accepted++;
    ESP_LOGI(TAG, "SLAM pose reset (d2 %.1f)", d2);
}

// 编码器机体速度 -> 真实机体速度（标定矩阵，见 params.h）
// Encoder body velocity -> true body velocity (calibration matrix, see params.h)
static void kin_enc_to_true(float vxe, float vye, float wze, float *vx, float *vy, float *wz)
{
    *vx = g_params.kin_scale_x * vxe + g_params.kin_x_per_y * vye;
    *vy = g_params.kin_y_per_x * vxe + g_params.kin_scale_y * vye;
    *wz = g_params.kin_scale_yaw * wze;
}

// 期望真实速度 -> 编码器速度指令（标定矩阵的逆）
// Desired true velocity -> encoder velocity command (inverse of the calibration matrix)
static void kin_true_to_enc(float vx, float vy, float wz, float *vxe, float *vye, float *wze)
{
    const float a = g_params.kin_scale_x, b = g_params.kin_x_per_y;
    const float c = g_params.kin_y_per_x, d = g_params.kin_scale_y;
    const float det = a * d - b * c; // >= 0.6*0.8 - 0.01 by the parameter ranges
    *vxe = (d * vx - b * vy) / det;
    *vye = (-c * vx + a * vy) / det;
    *wze = wz / g_params.kin_scale_yaw;
}

// 线速度指令加速度限幅（按矢量限制，保持方向）
// Acceleration limit on the linear command, applied to the vector so the direction is kept
static void accel_limit(float *state, const float *cmd, float dt)
{
    const float a = g_params.motion_accel_limit;
    if (a <= 0.0f) {
        state[0] = cmd[0];
        state[1] = cmd[1];
        return;
    }
    const float dx = cmd[0] - state[0];
    const float dy = cmd[1] - state[1];
    const float dv = sqrtf(dx * dx + dy * dy);
    const float max_dv = a * dt;
    if (dv <= max_dv) {
        state[0] = cmd[0];
        state[1] = cmd[1];
    } else {
        state[0] += dx * max_dv / dv;
        state[1] += dy * max_dv / dv;
    }
}

static void push_sample(const estimator_sample_t *sample)
{
    if (xQueueSend(sample_queue, sample, 0) != pdTRUE) {
        estimator_sample_t dropped;
        xQueueReceive(sample_queue, &dropped, 0);
        xQueueSend(sample_queue, sample, 0);
    }
}

static void Estimator_Task(void *arg)
{
    float gyro_bias, gyro_bias_var;
    calibrate(&gyro_bias, &gyro_bias_var);
    // 陀螺比例因子作用在原始 z 读数上，零偏同样换算
    // The gyro scale applies to the raw z reading, so scale the bias as well
    gyro_bias *= g_params.imu_gyro_scale;

    ekf_params_t ekf_params;
    ekf_default_params(&ekf_params);
    ekf_init(&ekf, &ekf_params, gyro_bias, gyro_bias_var);
    heading_ctrl_params_t ctrl_params;
    heading_ctrl_default_params(&ctrl_params);
    ctrl_params.kp = g_params.heading_kp;
    ctrl_params.ki = g_params.heading_ki;
    heading_ctrl_init(&heading_ctrl, &ctrl_params);
    uint32_t params_version = Params_Version();
    float cmd_ramped[2] = {0.0f, 0.0f};

    int last_count[MOTOR_MAX_NUM];
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        last_count[i] = Encoder_Get_Count(ENCODER_ID_M1 + i);
    }
    float wheel[6] = {0};
    int still_cycles = 0;
    float w_prev = 0.0f;
    float alpha = 0.0f;
    int64_t last_us = esp_timer_get_time();
    estimator_sample_t sample;

    TickType_t wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(ESTIMATOR_PERIOD_MS));

        if (Params_Version() != params_version) {
            params_version = Params_Version();
            heading_ctrl.params.kp = g_params.heading_kp;
            heading_ctrl.params.ki = g_params.heading_ki;
        }

        imu_data_t imu = {0};
        const bool imu_ok = imu_available && Imu_Read(&imu) == ESP_OK;
        const int64_t now_us = esp_timer_get_time();
        float dt = (now_us - last_us) * 1e-6f;
        last_us = now_us;
        if (dt < 0.001f || dt > 0.05f) {
            dt = ESTIMATOR_PERIOD_MS * 1e-3f;
        }

        // 轮速计：麦克纳姆轮逆运动学，与 Motion_Get_Speed 共用。
        // Wheel odometry: mecanum inverse kinematics shared with Motion_Get_Speed.
        float d[MOTOR_MAX_NUM];
        bool wheels_still = true;
        for (int i = 0; i < MOTOR_MAX_NUM; i++) {
            const int count = Encoder_Get_Count(ENCODER_ID_M1 + i);
            const int delta = count - last_count[i];
            last_count[i] = count;
            wheels_still &= (delta == 0);
            d[i] = delta * WHEEL_M_PER_COUNT;
        }
        car_motion_t body;
        Motion_Wheels_To_Body(d, &body);
        float wvx, wvy, wwz;
        kin_enc_to_true(body.Vx / dt, body.Vy / dt, body.Wz / dt, &wvx, &wvy, &wwz);
        const float yaw_mid = wheel[2] + 0.5f * wwz * dt;
        wheel[0] += (wvx * cosf(yaw_mid) - wvy * sinf(yaw_mid)) * dt;
        wheel[1] += (wvx * sinf(yaw_mid) + wvy * cosf(yaw_mid)) * dt;
        wheel[2] = ekf_wrap_angle(wheel[2] + wwz * dt);
        wheel[3] = wvx;
        wheel[4] = wvy;
        wheel[5] = wwz;

        float cmd[3];
        bool have_cmd;
        portENTER_CRITICAL(&cmd_lock);
        memcpy(cmd, cmd_vel, sizeof(cmd));
        have_cmd = cmd_received;
        portEXIT_CRITICAL(&cmd_lock);
        const bool cmd_zero = fabsf(cmd[0]) < 1e-3f && fabsf(cmd[1]) < 1e-3f &&
                              fabsf(cmd[2]) < 1e-3f;
        accel_limit(cmd_ramped, cmd, dt);
        cmd_is_zero = cmd_zero && fabsf(cmd_ramped[0]) < 1e-3f && fabsf(cmd_ramped[1]) < 1e-3f;

        // 预测：陀螺 z 和杠杆臂补偿后的机体加速度。无 IMU 时以轮速角速度代替。
        // Predict with gyro z and lever-arm compensated body acceleration. Without an IMU the
        // wheel yaw rate drives the heading instead.
        float gz, ax = 0.0f, ay = 0.0f;
        if (imu_ok) {
            float g[3], a[3];
            imu_to_body(&imu, g, a);
            gz = g[2] * g_params.imu_gyro_scale;
            const float w = gz - ekf.x[EKF_BG];
            const float alpha_raw = (w - w_prev) / dt;
            alpha += dt / (ALPHA_FILTER_TAU + dt) * (alpha_raw - alpha);
            w_prev = w;
            // a_imu = a_c + alpha x r + w x (w x r), r = (IMU_POS_X, 0, 0)
            ax = a[0] + w * w * ESTIMATOR_IMU_POS_X;
            ay = a[1] - alpha * ESTIMATOR_IMU_POS_X;
        } else {
            gz = wwz + ekf.x[EKF_BG];
        }
        ekf_predict(&ekf, gz, ax, ay, dt);
        ekf_update_wheel_velocity(&ekf, wvx, wvy, WHEEL_VAR_VX, WHEEL_VAR_VY);

        still_cycles = wheels_still ? still_cycles + 1 : 0;
        const bool stationary = imu_ok && still_cycles >= STILL_CYCLES && cmd_is_zero &&
                                fabsf(gz - ekf.x[EKF_BG]) < STILL_MAX_RATE;
        if (stationary) {
            ekf_update_zero_rate(&ekf, gz, ZERO_RATE_VAR);
        }

        slam_meas_t slam;
        if (xQueueReceive(slam_queue, &slam, 0) == pdTRUE) {
            process_slam(&slam);
        }
        history_push(now_us, ekf.x);

        const float wz_out = heading_ctrl_update(&heading_ctrl, heading_hold_enabled && imu_ok,
                                                 cmd_ramped[0], cmd_ramped[1], cmd[2],
                                                 ekf.x[EKF_YAW], dt);
        if (have_cmd) {
            float vxe, vye, wze;
            kin_true_to_enc(cmd_ramped[0], cmd_ramped[1], wz_out, &vxe, &vye, &wze);
            Motion_Ctrl(vxe, vye, wze);
        }

        sample.t_us = now_us;
        sample.imu_ok = imu_ok;
        memcpy(sample.accel_g, imu.accel_g, sizeof(sample.accel_g));
        memcpy(sample.gyro_dps, imu.gyro_dps, sizeof(sample.gyro_dps));
        memcpy(sample.wheel, wheel, sizeof(sample.wheel));
        memcpy(sample.ekf_x, ekf.x, sizeof(sample.ekf_x));
        for (int i = 0; i < EKF_N; i++) {
            sample.ekf_var[i] = ekf.P[i][i];
        }
        sample.ekf_wz = gz - ekf.x[EKF_BG];
        sample.stationary = stationary;
        sample.heading_hold_active = heading_ctrl.active;
        sample.heading_ref = heading_ctrl.yaw_ref;
        sample.wz_correction = heading_ctrl.correction;
        sample.slam_accepted = slam_accepted;
        sample.slam_rejected = slam_rejected;
        push_sample(&sample);
    }
}

esp_err_t Estimator_Init(bool imu_ok)
{
    imu_available = imu_ok;
    sample_queue = xQueueCreate(SAMPLE_QUEUE_LEN, sizeof(estimator_sample_t));
    slam_queue = xQueueCreate(1, sizeof(slam_meas_t));
    if (sample_queue == NULL || slam_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(Estimator_Task, "Estimator_Task", 6 * 1024, NULL, 9, NULL, 1) !=
        pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool Estimator_Receive(estimator_sample_t *sample, TickType_t wait)
{
    return xQueueReceive(sample_queue, sample, wait) == pdTRUE;
}

void Estimator_Set_Cmd(float vx, float vy, float wz)
{
    portENTER_CRITICAL(&cmd_lock);
    cmd_vel[0] = vx;
    cmd_vel[1] = vy;
    cmd_vel[2] = wz;
    cmd_received = true;
    portEXIT_CRITICAL(&cmd_lock);
}

bool Estimator_Is_Stopped(void)
{
    return cmd_is_zero;
}

void Estimator_Set_Heading_Hold(bool enable)
{
    heading_hold_enabled = enable;
}

void Estimator_Slam_Pose(int64_t t_us, float x, float y, float yaw,
                         float var_x, float var_y, float var_yaw)
{
    const slam_meas_t m = {t_us, {x, y, yaw}, {var_x, var_y, var_yaw}};
    xQueueOverwrite(slam_queue, &m);
}
