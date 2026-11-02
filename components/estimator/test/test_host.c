// 主机单元测试：模拟有跑偏的麦轮底盘，检验 EKF 与航向保持。
// Host unit test: simulates a veering chassis and checks the EKF and heading hold.
// Build and run: ./scripts/test_estimator_host.sh

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "ekf.h"
#include "heading_ctrl.h"

#define DT 0.01f
#define RAD2DEG (180.0f / (float)M_PI)

static int failures;

static void check(int ok, const char *what, float value, float limit)
{
    printf("  %-48s %10.4f (limit %.4f) %s\n", what, value, limit, ok ? "ok" : "FAIL");
    if (!ok) {
        failures++;
    }
}

// Box-Muller Gaussian with a fixed seed for repeatable runs.
static float randn(void)
{
    float u1 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f);
    float u2 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f);
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

typedef struct {
    float x, y, yaw;
} truth_t;

// Drive straight at vx for `seconds` with a constant veer disturbance; returns |yaw error|.
static float run_straight(bool hold, float seconds, float veer, float bias_true,
                          float bias_init_err, float *track_err, float *pos_err)
{
    ekf_t ekf;
    ekf_params_t ep;
    heading_ctrl_t ctrl;
    heading_ctrl_params_t cp;
    ekf_default_params(&ep);
    heading_ctrl_default_params(&cp);
    ekf_init(&ekf, &ep, bias_true + bias_init_err, 0.0005f * 0.0005f);
    heading_ctrl_init(&ctrl, &cp);
    truth_t t = {0};
    const float vx_cmd = 0.3f;
    for (int k = 0; k < (int)(seconds / DT); k++) {
        float wz = heading_ctrl_update(&ctrl, hold, vx_cmd, 0.0f, 0.0f, ekf.x[EKF_YAW], DT);
        float wz_true = wz + veer;
        t.yaw += wz_true * DT;
        t.x += vx_cmd * cosf(t.yaw) * DT;
        t.y += vx_cmd * sinf(t.yaw) * DT;
        float gz = wz_true + bias_true + 0.005f * randn();
        float ax = 0.2f * randn();
        float ay = vx_cmd * wz_true + 0.2f * randn(); // centripetal
        ekf_predict(&ekf, gz, ax, ay, DT);
        // Wheels slip: encoder reads the commanded speed with noise, sees no veer.
        ekf_update_wheel_velocity(&ekf, vx_cmd + 0.01f * randn(), 0.01f * randn(),
                                  0.03f * 0.03f, 0.05f * 0.05f);
    }
    *track_err = fabsf(ekf_wrap_angle(ctrl.yaw_ref - ekf.x[EKF_YAW]));
    *pos_err = hypotf(ekf.x[EKF_PX] - t.x, ekf.x[EKF_PY] - t.y);
    return fabsf(ekf_wrap_angle(t.yaw));
}

static void test_heading_hold(void)
{
    printf("heading hold, 60 s straight run, 0.05 rad/s veer:\n");
    float track, pe;
    srand(1);
    float off = run_straight(false, 60.0f, 0.05f, 0.01f, 0.0f, &track, &pe);
    check(off > 1.0f, "open loop heading error (deg, expect large)", off * RAD2DEG, 57.3f);
    srand(1);
    float on = run_straight(true, 60.0f, 0.05f, 0.01f, 0.0f, &track, &pe);
    check(track < 0.5f / RAD2DEG, "controller tracking error vs estimate (deg)", track * RAD2DEG, 0.5f);
    check(on < 1.0f / RAD2DEG, "true heading error, perfect bias (deg)", on * RAD2DEG, 1.0f);
    // A 1 s standstill calibration leaves ~0.0003 rad/s; drift is bias error x time.
    srand(1);
    on = run_straight(true, 60.0f, 0.05f, 0.01f, 0.0003f, &track, &pe);
    check(on < 1.5f / RAD2DEG, "true heading error, 3e-4 rad/s bias error (deg)", on * RAD2DEG, 1.5f);
}

static void test_zero_rate_bias(void)
{
    printf("standstill gyro bias convergence:\n");
    ekf_t ekf;
    ekf_params_t ep;
    ekf_default_params(&ep);
    ekf_init(&ekf, &ep, 0.0f, 0.02f * 0.02f);
    const float bias = 0.015f;
    srand(2);
    for (int k = 0; k < 500; k++) {
        float gz = bias + 0.002f * randn();
        ekf_predict(&ekf, gz, 0.05f * randn(), 0.05f * randn(), DT);
        ekf_update_wheel_velocity(&ekf, 0.0f, 0.0f, 0.03f * 0.03f, 0.05f * 0.05f);
        ekf_update_zero_rate(&ekf, gz, 0.003f * 0.003f);
    }
    check(fabsf(ekf.x[EKF_BG] - bias) < 0.001f, "bias error after 5 s (rad/s)",
          fabsf(ekf.x[EKF_BG] - bias), 0.001f);
    check(sqrtf(ekf.P[EKF_BG][EKF_BG]) < 0.001f, "bias sigma after 5 s (rad/s)",
          sqrtf(ekf.P[EKF_BG][EKF_BG]), 0.001f);
}

static void test_turn_tracking(void)
{
    printf("commanded 90 deg turn at 0.5 rad/s, spin under-delivers by 20%%:\n");
    ekf_t ekf;
    ekf_params_t ep;
    heading_ctrl_t ctrl;
    heading_ctrl_params_t cp;
    ekf_default_params(&ep);
    heading_ctrl_default_params(&cp);
    ekf_init(&ekf, &ep, 0.0f, 1e-6f);
    heading_ctrl_init(&ctrl, &cp);
    float yaw = 0.0f;
    const float wz_cmd = 0.5f;
    const int steps = (int)((float)M_PI / 2.0f / wz_cmd / DT);
    srand(3);
    for (int k = 0; k < steps + 100; k++) {
        float cmd = k < steps ? wz_cmd : 0.0f;
        // After the turn the command is zero and the controller releases.
        float w = heading_ctrl_update(&ctrl, true, 0.0f, 0.0f, cmd, ekf.x[EKF_YAW], DT);
        float w_true = 0.8f * w;
        yaw += w_true * DT;
        ekf_predict(&ekf, w_true + 0.002f * randn(), 0.0f, 0.0f, DT);
        ekf_update_wheel_velocity(&ekf, 0.0f, 0.0f, 0.03f * 0.03f, 0.05f * 0.05f);
    }
    float err = fabsf(yaw - (float)M_PI / 2.0f);
    // Without the loop the turn would end at 72 deg (18 deg short).
    check(err < 5.0f / RAD2DEG, "final turn error (deg)", err * RAD2DEG, 5.0f);
}

static void test_pose_update(void)
{
    printf("absolute pose update and gating:\n");
    ekf_t ekf;
    ekf_params_t ep;
    ekf_default_params(&ep);
    ekf_init(&ekf, &ep, 0.0f, 1e-6f);
    // Let the pose uncertainty grow while driving.
    for (int k = 0; k < 1000; k++) {
        ekf_predict(&ekf, 0.0f, 0.0f, 0.0f, DT);
        ekf_update_wheel_velocity(&ekf, 0.2f, 0.0f, 0.03f * 0.03f, 0.05f * 0.05f);
    }
    const float var[3] = {0.02f * 0.02f, 0.02f * 0.02f, 0.01f * 0.01f};
    float z[3] = {ekf.x[EKF_PX] + 0.05f, ekf.x[EKF_PY] - 0.03f, ekf.x[EKF_YAW] + 0.02f};
    float d2;
    bool ok = ekf_update_pose(&ekf, z, var, 16.27f, &d2);
    check(ok, "plausible pose accepted (d2)", d2, 16.27f);
    check(fabsf(ekf.x[EKF_YAW] - z[2]) < 0.015f, "yaw residual after update, was 0.02 (rad)",
          fabsf(ekf.x[EKF_YAW] - z[2]), 0.015f);
    float far[3] = {ekf.x[EKF_PX] + 3.0f, ekf.x[EKF_PY], ekf.x[EKF_YAW]};
    ok = ekf_update_pose(&ekf, far, var, 16.27f, &d2);
    check(!ok, "3 m outlier rejected (d2)", d2, 16.27f);
    float wrap[3] = {ekf.x[EKF_PX], ekf.x[EKF_PY], ekf_wrap_angle(ekf.x[EKF_YAW] + 2.0f * (float)M_PI)};
    ok = ekf_update_pose(&ekf, wrap, var, 16.27f, &d2);
    check(ok && d2 < 1.0f, "yaw wrap handled (d2)", d2, 1.0f);
}

static void test_covariance_sane(void)
{
    printf("covariance stays symmetric positive during a long run:\n");
    ekf_t ekf;
    ekf_params_t ep;
    ekf_default_params(&ep);
    ekf_init(&ekf, &ep, 0.0f, 1e-4f);
    srand(4);
    float min_diag = 1.0f, max_asym = 0.0f;
    for (int k = 0; k < 360000; k++) { // one hour at 100 Hz
        float w = 0.5f * sinf(k * 0.001f);
        ekf_predict(&ekf, w + 0.002f * randn(), 0.3f * randn(), 0.3f * randn(), DT);
        ekf_update_wheel_velocity(&ekf, 0.3f, 0.0f, 0.03f * 0.03f, 0.05f * 0.05f);
    }
    for (int i = 0; i < EKF_N; i++) {
        if (ekf.P[i][i] < min_diag) min_diag = ekf.P[i][i];
        for (int j = 0; j < EKF_N; j++) {
            float a = fabsf(ekf.P[i][j] - ekf.P[j][i]);
            if (a > max_asym) max_asym = a;
        }
    }
    check(min_diag > 0.0f && isfinite(ekf.x[EKF_PX]), "min diag(P)", min_diag, 0.0f);
    check(max_asym < 1e-6f, "max |P - P^T|", max_asym, 1e-6f);
}

int main(void)
{
    test_heading_hold();
    test_zero_rate_bias();
    test_turn_tracking();
    test_pose_update();
    test_covariance_sane();
    printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
}
