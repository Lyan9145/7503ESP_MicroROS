#include "ekf.h"

#include <math.h>
#include <string.h>

#define EKF_MIN_VAR 1e-10f

void ekf_default_params(ekf_params_t *params)
{
    params->pos_noise = 0.005f;
    params->gyro_noise = 0.002f;
    params->gyro_scale_noise = 0.01f;
    params->accel_noise = 0.3f;
    params->gyro_bias_walk = 2e-4f;
    params->accel_bias_walk = 2e-3f;
}

float ekf_wrap_angle(float a)
{
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

void ekf_init(ekf_t *ekf, const ekf_params_t *params, float gyro_bias, float gyro_bias_var)
{
    memset(ekf, 0, sizeof(*ekf));
    ekf->params = *params;
    ekf->x[EKF_BG] = gyro_bias;
    ekf->P[EKF_PX][EKF_PX] = 1e-6f;
    ekf->P[EKF_PY][EKF_PY] = 1e-6f;
    ekf->P[EKF_YAW][EKF_YAW] = 1e-6f;
    ekf->P[EKF_VX][EKF_VX] = 1e-4f;
    ekf->P[EKF_VY][EKF_VY] = 1e-4f;
    ekf->P[EKF_BG][EKF_BG] = gyro_bias_var;
    ekf->P[EKF_BAX][EKF_BAX] = 0.3f * 0.3f;
    ekf->P[EKF_BAY][EKF_BAY] = 0.3f * 0.3f;
}

static void ekf_condition(ekf_t *ekf)
{
    for (int i = 0; i < EKF_N; i++) {
        for (int j = i + 1; j < EKF_N; j++) {
            float s = 0.5f * (ekf->P[i][j] + ekf->P[j][i]);
            ekf->P[i][j] = s;
            ekf->P[j][i] = s;
        }
        if (ekf->P[i][i] < EKF_MIN_VAR) {
            ekf->P[i][i] = EKF_MIN_VAR;
        }
    }
    ekf->x[EKF_YAW] = ekf_wrap_angle(ekf->x[EKF_YAW]);
}

void ekf_predict(ekf_t *ekf, float gz, float ax, float ay, float dt)
{
    float *x = ekf->x;
    const ekf_params_t *p = &ekf->params;
    const float w = gz - x[EKF_BG];
    const float a_x = ax - x[EKF_BAX];
    const float a_y = ay - x[EKF_BAY];
    const float c = cosf(x[EKF_YAW]);
    const float s = sinf(x[EKF_YAW]);
    const float vx = x[EKF_VX];
    const float vy = x[EKF_VY];

    // Jacobian F = I + dt * J of the discrete model below.
    float F[EKF_N][EKF_N] = {0};
    for (int i = 0; i < EKF_N; i++) {
        F[i][i] = 1.0f;
    }
    F[EKF_PX][EKF_YAW] = (-s * vx - c * vy) * dt;
    F[EKF_PX][EKF_VX] = c * dt;
    F[EKF_PX][EKF_VY] = -s * dt;
    F[EKF_PY][EKF_YAW] = (c * vx - s * vy) * dt;
    F[EKF_PY][EKF_VX] = s * dt;
    F[EKF_PY][EKF_VY] = c * dt;
    F[EKF_YAW][EKF_BG] = -dt;
    F[EKF_VX][EKF_VY] = w * dt;
    F[EKF_VX][EKF_BG] = -vy * dt;
    F[EKF_VX][EKF_BAX] = -dt;
    F[EKF_VY][EKF_VX] = -w * dt;
    F[EKF_VY][EKF_BG] = vx * dt;
    F[EKF_VY][EKF_BAY] = -dt;

    // Body-frame velocity: dv/dt = a - w x v.
    x[EKF_PX] += (c * vx - s * vy) * dt;
    x[EKF_PY] += (s * vx + c * vy) * dt;
    x[EKF_YAW] += w * dt;
    x[EKF_VX] += (a_x + w * vy) * dt;
    x[EKF_VY] += (a_y - w * vx) * dt;

    // P = F P F^T + Q
    float FP[EKF_N][EKF_N];
    for (int i = 0; i < EKF_N; i++) {
        for (int j = 0; j < EKF_N; j++) {
            float acc = 0.0f;
            for (int k = 0; k < EKF_N; k++) {
                acc += F[i][k] * ekf->P[k][j];
            }
            FP[i][j] = acc;
        }
    }
    for (int i = 0; i < EKF_N; i++) {
        for (int j = 0; j < EKF_N; j++) {
            float acc = 0.0f;
            for (int k = 0; k < EKF_N; k++) {
                acc += FP[i][k] * F[j][k];
            }
            ekf->P[i][j] = acc;
        }
    }

    const float gyro_sigma2 = p->gyro_noise * p->gyro_noise +
                              (p->gyro_scale_noise * w) * (p->gyro_scale_noise * w);
    ekf->P[EKF_PX][EKF_PX] += p->pos_noise * p->pos_noise * dt;
    ekf->P[EKF_PY][EKF_PY] += p->pos_noise * p->pos_noise * dt;
    ekf->P[EKF_YAW][EKF_YAW] += gyro_sigma2 * dt;
    ekf->P[EKF_VX][EKF_VX] += p->accel_noise * p->accel_noise * dt;
    ekf->P[EKF_VY][EKF_VY] += p->accel_noise * p->accel_noise * dt;
    ekf->P[EKF_BG][EKF_BG] += p->gyro_bias_walk * p->gyro_bias_walk * dt;
    ekf->P[EKF_BAX][EKF_BAX] += p->accel_bias_walk * p->accel_bias_walk * dt;
    ekf->P[EKF_BAY][EKF_BAY] += p->accel_bias_walk * p->accel_bias_walk * dt;

    ekf_condition(ekf);
}

// Scalar update with measurement row H, innovation y and variance r.
static void ekf_scalar_update(ekf_t *ekf, const float H[EKF_N], float y, float r)
{
    float PHt[EKF_N];
    float S = r;
    for (int i = 0; i < EKF_N; i++) {
        float acc = 0.0f;
        for (int k = 0; k < EKF_N; k++) {
            acc += ekf->P[i][k] * H[k];
        }
        PHt[i] = acc;
    }
    for (int i = 0; i < EKF_N; i++) {
        S += H[i] * PHt[i];
    }
    if (S <= 0.0f) {
        return;
    }
    float K[EKF_N];
    for (int i = 0; i < EKF_N; i++) {
        K[i] = PHt[i] / S;
        ekf->x[i] += K[i] * y;
    }
    // P = P - K S K^T (K S = PHt)
    for (int i = 0; i < EKF_N; i++) {
        for (int j = 0; j < EKF_N; j++) {
            ekf->P[i][j] -= K[i] * PHt[j];
        }
    }
    ekf_condition(ekf);
}

static void ekf_direct_update(ekf_t *ekf, int index, float y, float r)
{
    float H[EKF_N] = {0};
    H[index] = 1.0f;
    ekf_scalar_update(ekf, H, y, r);
}

void ekf_update_wheel_velocity(ekf_t *ekf, float vx, float vy, float var_vx, float var_vy)
{
    ekf_direct_update(ekf, EKF_VX, vx - ekf->x[EKF_VX], var_vx);
    ekf_direct_update(ekf, EKF_VY, vy - ekf->x[EKF_VY], var_vy);
}

void ekf_update_zero_rate(ekf_t *ekf, float gz, float var)
{
    // h(x) = gz - bg is the true rate, measured as 0.
    float H[EKF_N] = {0};
    H[EKF_BG] = -1.0f;
    ekf_scalar_update(ekf, H, 0.0f - (gz - ekf->x[EKF_BG]), var);
}

bool ekf_update_pose(ekf_t *ekf, const float z[3], const float var[3], float gate,
                     float *mahalanobis2)
{
    float y[3] = {
        z[0] - ekf->x[EKF_PX],
        z[1] - ekf->x[EKF_PY],
        ekf_wrap_angle(z[2] - ekf->x[EKF_YAW]),
    };

    // S = P[0:3, 0:3] + R, gate on y^T S^-1 y.
    float S[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            S[i][j] = ekf->P[i][j];
        }
        S[i][i] += var[i];
    }
    const float det = S[0][0] * (S[1][1] * S[2][2] - S[1][2] * S[2][1]) -
                      S[0][1] * (S[1][0] * S[2][2] - S[1][2] * S[2][0]) +
                      S[0][2] * (S[1][0] * S[2][1] - S[1][1] * S[2][0]);
    if (!(det > 0.0f)) {
        return false;
    }
    float Si[3][3];
    Si[0][0] = (S[1][1] * S[2][2] - S[1][2] * S[2][1]) / det;
    Si[0][1] = (S[0][2] * S[2][1] - S[0][1] * S[2][2]) / det;
    Si[0][2] = (S[0][1] * S[1][2] - S[0][2] * S[1][1]) / det;
    Si[1][0] = (S[1][2] * S[2][0] - S[1][0] * S[2][2]) / det;
    Si[1][1] = (S[0][0] * S[2][2] - S[0][2] * S[2][0]) / det;
    Si[1][2] = (S[0][2] * S[1][0] - S[0][0] * S[1][2]) / det;
    Si[2][0] = (S[1][0] * S[2][1] - S[1][1] * S[2][0]) / det;
    Si[2][1] = (S[0][1] * S[2][0] - S[0][0] * S[2][1]) / det;
    Si[2][2] = (S[0][0] * S[1][1] - S[0][1] * S[1][0]) / det;
    float d2 = 0.0f;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            d2 += y[i] * Si[i][j] * y[j];
        }
    }
    if (mahalanobis2 != NULL) {
        *mahalanobis2 = d2;
    }
    if (d2 > gate) {
        return false;
    }

    // Diagonal R: sequential scalar updates are exact. Each innovation is
    // recomputed against the state already corrected by the previous axis.
    ekf_direct_update(ekf, EKF_PX, z[0] - ekf->x[EKF_PX], var[0]);
    ekf_direct_update(ekf, EKF_PY, z[1] - ekf->x[EKF_PY], var[1]);
    ekf_direct_update(ekf, EKF_YAW, ekf_wrap_angle(z[2] - ekf->x[EKF_YAW]), var[2]);
    return true;
}

void ekf_reset_pose(ekf_t *ekf, const float z[3], const float var[3])
{
    const int idx[3] = {EKF_PX, EKF_PY, EKF_YAW};
    for (int i = 0; i < 3; i++) {
        ekf->x[idx[i]] = z[i];
        for (int j = 0; j < EKF_N; j++) {
            ekf->P[idx[i]][j] = 0.0f;
            ekf->P[j][idx[i]] = 0.0f;
        }
        ekf->P[idx[i]][idx[i]] = var[i];
    }
    ekf_condition(ekf);
}
