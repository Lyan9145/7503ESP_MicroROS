#include "heading_ctrl.h"

#include <math.h>
#include <string.h>

#include "ekf.h"

#define CMD_EPSILON 1e-3f

static float clampf(float v, float lim)
{
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

void heading_ctrl_default_params(heading_ctrl_params_t *params)
{
    params->kp = 3.0f;
    params->ki = 0.8f;
    params->max_error = 0.5f;
    params->max_correction = 0.8f;
    params->max_integral = 0.3f;
}

void heading_ctrl_init(heading_ctrl_t *ctrl, const heading_ctrl_params_t *params)
{
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->params = *params;
}

float heading_ctrl_update(heading_ctrl_t *ctrl, bool enabled, float vx_cmd, float vy_cmd,
                          float wz_cmd, float yaw, float dt)
{
    const heading_ctrl_params_t *p = &ctrl->params;
    const bool moving = fabsf(vx_cmd) > CMD_EPSILON || fabsf(vy_cmd) > CMD_EPSILON ||
                        fabsf(wz_cmd) > CMD_EPSILON;
    if (!enabled || !moving) {
        ctrl->active = false;
        ctrl->integral = 0.0f;
        ctrl->correction = 0.0f;
        ctrl->yaw_ref = yaw;
        return wz_cmd;
    }
    if (!ctrl->active) {
        ctrl->active = true;
        ctrl->yaw_ref = yaw;
        ctrl->integral = 0.0f;
    }

    ctrl->yaw_ref = ekf_wrap_angle(ctrl->yaw_ref + wz_cmd * dt);
    float error = ekf_wrap_angle(ctrl->yaw_ref - yaw);
    if (fabsf(error) > p->max_error) {
        // Blocked or saturated: drag the reference instead of winding up.
        error = clampf(error, p->max_error);
        ctrl->yaw_ref = ekf_wrap_angle(yaw + error);
    }

    const float unsat = p->kp * error + p->ki * ctrl->integral;
    // Conditional integration: stop integrating while the output is saturated outward.
    if (fabsf(unsat) < p->max_correction || unsat * error < 0.0f) {
        ctrl->integral = clampf(ctrl->integral + error * dt, p->max_integral);
    }
    ctrl->correction = clampf(p->kp * error + p->ki * ctrl->integral, p->max_correction);
    return wz_cmd + ctrl->correction;
}

void heading_ctrl_shift(heading_ctrl_t *ctrl, float delta_yaw)
{
    ctrl->yaw_ref = ekf_wrap_angle(ctrl->yaw_ref + delta_yaw);
}
