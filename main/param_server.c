#include "param_server.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include <rclc_parameter/rclc_parameter.h>

#include "estimator.h"
#include "params.h"

static const char *TAG = "PARAM_SRV";

#define PARAM_RESET "params.reset"
#define PARAM_FROM_NVS "params.from_nvs"
// 最后一次修改后等待的时间，合并 `ros2 param load` 之类的连续修改
// Delay after the last change, so a burst such as `ros2 param load` is written once
#define PARAM_SAVE_DELAY_MS 500
#define PARAM_SAVE_RETRY_MS 5000

static rclc_parameter_server_t server;
static bool server_ready;
static bool dirty;
static bool syncing;
static bool reset_pending;
static int64_t last_change_us;

static bool on_parameter_changed(const Parameter *old_param, const Parameter *new_param,
                                 void *context)
{
    (void)context;
    if (old_param == NULL || new_param == NULL) {
        return false; // no creation or deletion of parameters
    }
    const char *name = new_param->name.data;
    if (strcmp(name, PARAM_RESET) == 0) {
        if (new_param->value.bool_value) {
            reset_pending = true;
        }
        return true;
    }
    if (strcmp(name, PARAM_FROM_NVS) == 0) {
        return syncing;
    }
    const param_info_t *info = Params_Find(name);
    if (info == NULL) {
        return false;
    }
    double value;
    if (info->type == PARAM_TYPE_INT && new_param->value.type == RCLC_PARAMETER_INT) {
        value = (double)new_param->value.integer_value;
    } else if (info->type == PARAM_TYPE_DOUBLE && new_param->value.type == RCLC_PARAMETER_DOUBLE) {
        value = new_param->value.double_value;
    } else {
        return false;
    }
    if (!Params_Set(info, value)) {
        return false;
    }
    if (!syncing) {
        dirty = true;
        last_change_us = esp_timer_get_time();
    }
    return true;
}

// 把 g_params 的当前值写入参数服务器（启动时及复位后）
// Copy the values of g_params into the parameter server (at boot and after a reset)
static void push_values(void)
{
    size_t n;
    const param_info_t *table = Params_Table(&n);
    syncing = true;
    for (size_t i = 0; i < n; i++) {
        rcl_ret_t ret;
        if (table[i].type == PARAM_TYPE_INT) {
            ret = rclc_parameter_set_int(&server, table[i].name, (int64_t)Params_Get(&table[i]));
        } else {
            ret = rclc_parameter_set_double(&server, table[i].name, Params_Get(&table[i]));
        }
        if (ret != RCL_RET_OK) {
            ESP_LOGW(TAG, "set %s failed: %d", table[i].name, (int)ret);
        }
    }
    syncing = false;
}

bool Param_Server_Init(rcl_node_t *node, rclc_executor_t *executor, bool from_nvs)
{
    size_t n;
    const param_info_t *table = Params_Table(&n);
    const rclc_parameter_options_t options = {
        .notify_changed_over_dds = false, // saves a publisher; `ros2 param get` still works
        .max_params = n + 2,
        .allow_undeclared_parameters = false,
        .low_mem_mode = false,
    };
    if (rclc_parameter_server_init_with_option(&server, node, &options) != RCL_RET_OK) {
        return false;
    }
    bool ok = true;
    for (size_t i = 0; i < n; i++) {
        const param_info_t *p = &table[i];
        if (p->type == PARAM_TYPE_INT) {
            ok &= rclc_add_parameter(&server, p->name, RCLC_PARAMETER_INT) == RCL_RET_OK;
            ok &= rclc_add_parameter_constraint_integer(&server, p->name, (int64_t)p->min,
                                                        (int64_t)p->max, 1) == RCL_RET_OK;
        } else {
            ok &= rclc_add_parameter(&server, p->name, RCLC_PARAMETER_DOUBLE) == RCL_RET_OK;
            ok &= rclc_add_parameter_constraint_double(&server, p->name, p->min, p->max, 0.0) ==
                  RCL_RET_OK;
        }
        ok &= rclc_add_parameter_description(&server, p->name, p->description, "") ==
              RCL_RET_OK;
    }
    ok &= rclc_add_parameter(&server, PARAM_RESET, RCLC_PARAMETER_BOOL) == RCL_RET_OK;
    ok &= rclc_add_parameter_description(&server, PARAM_RESET,
                                         "true: restore defaults, erase flash", "") == RCL_RET_OK;
    ok &= rclc_add_parameter(&server, PARAM_FROM_NVS, RCLC_PARAMETER_BOOL) == RCL_RET_OK;
    ok &= rclc_add_parameter_description(&server, PARAM_FROM_NVS,
                                         "stored values were loaded at boot", "") == RCL_RET_OK;
    if (!ok) {
        return false;
    }
    // 回调注册前写入初值，不会触发保存
    // Values written before the callback is registered do not trigger a save
    push_values();
    rclc_parameter_set_bool(&server, PARAM_FROM_NVS, from_nvs);
    rclc_set_parameter_read_only(&server, PARAM_FROM_NVS, true);

    if (rclc_executor_add_parameter_server(executor, &server, on_parameter_changed) !=
        RCL_RET_OK) {
        return false;
    }
    server_ready = true;
    return true;
}

void Param_Server_Spin(void)
{
    if (!server_ready) {
        return;
    }
    if (reset_pending) {
        reset_pending = false;
        if (Params_Reset() != ESP_OK) {
            ESP_LOGW(TAG, "erasing stored parameters failed");
        }
        push_values();
        rclc_parameter_set_bool(&server, PARAM_RESET, false);
        dirty = false;
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (dirty && now - last_change_us > PARAM_SAVE_DELAY_MS * 1000LL && Estimator_Is_Stopped()) {
        if (Params_Save() == ESP_OK) {
            dirty = false;
        } else {
            ESP_LOGW(TAG, "saving parameters failed, retrying");
            last_change_us = now + (PARAM_SAVE_RETRY_MS - PARAM_SAVE_DELAY_MS) * 1000LL;
        }
    }
}
