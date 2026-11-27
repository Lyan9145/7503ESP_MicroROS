#include "params.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "PARAMS";

#define NVS_NAMESPACE "chassis"
#define NVS_KEY "params"
#define STORE_MAGIC 0x43505231u // "CPR1"

chassis_params_t g_params;
static volatile uint32_t params_version;

#define F(field) offsetof(chassis_params_t, field)

static const param_info_t PARAMS[] = {
    {"motor.kp", PARAM_TYPE_DOUBLE, F(motor_kp), 0.0, 20.0, "wheel PID kp, PWM per count/10ms"},
    {"motor.ki", PARAM_TYPE_DOUBLE, F(motor_ki), 0.0, 20.0, "wheel PID ki (incremental)"},
    {"motor.kd", PARAM_TYPE_DOUBLE, F(motor_kd), 0.0, 20.0, "wheel PID kd"},
    {"motor.ff_gain_m1", PARAM_TYPE_DOUBLE, F(motor_ff_gain[0]), 0.0, 2000.0, "M1 front-left feedforward, PWM per m/s"},
    {"motor.ff_gain_m2", PARAM_TYPE_DOUBLE, F(motor_ff_gain[1]), 0.0, 2000.0, "M2 rear-left feedforward, PWM per m/s"},
    {"motor.ff_gain_m3", PARAM_TYPE_DOUBLE, F(motor_ff_gain[2]), 0.0, 2000.0, "M3 front-right feedforward, PWM per m/s"},
    {"motor.ff_gain_m4", PARAM_TYPE_DOUBLE, F(motor_ff_gain[3]), 0.0, 2000.0, "M4 rear-right feedforward, PWM per m/s"},
    {"motor.ff_offset_m1", PARAM_TYPE_DOUBLE, F(motor_ff_offset[0]), -100.0, 150.0, "M1 feedforward offset, PWM"},
    {"motor.ff_offset_m2", PARAM_TYPE_DOUBLE, F(motor_ff_offset[1]), -100.0, 150.0, "M2 feedforward offset, PWM"},
    {"motor.ff_offset_m3", PARAM_TYPE_DOUBLE, F(motor_ff_offset[2]), -100.0, 150.0, "M3 feedforward offset, PWM"},
    {"motor.ff_offset_m4", PARAM_TYPE_DOUBLE, F(motor_ff_offset[3]), -100.0, 150.0, "M4 feedforward offset, PWM"},
    {"motor.max_speed", PARAM_TYPE_DOUBLE, F(motor_max_speed), 0.05, 1.5, "per-wheel speed limit, m/s"},
    {"battery.v_nominal", PARAM_TYPE_DOUBLE, F(battery_v_nominal), 0.0, 13.0, "feedforward ref voltage, 0 = off"},
    {"kin.scale_x", PARAM_TYPE_DOUBLE, F(kin_scale_x), 0.8, 1.2, "true/encoder forward distance"},
    {"kin.scale_y", PARAM_TYPE_DOUBLE, F(kin_scale_y), 0.6, 1.2, "true/encoder sideways distance"},
    {"kin.y_per_x", PARAM_TYPE_DOUBLE, F(kin_y_per_x), -0.1, 0.1, "true left drift per encoder forward m"},
    {"kin.x_per_y", PARAM_TYPE_DOUBLE, F(kin_x_per_y), -0.1, 0.1, "true forward drift per encoder left m"},
    {"kin.scale_yaw", PARAM_TYPE_DOUBLE, F(kin_scale_yaw), 0.5, 1.5, "true/encoder yaw rate"},
    {"motion.accel_limit", PARAM_TYPE_DOUBLE, F(motion_accel_limit), 0.0, 10.0, "linear cmd accel limit m/s^2, 0 = off"},
    {"heading.kp", PARAM_TYPE_DOUBLE, F(heading_kp), 0.0, 20.0, "heading hold kp, 1/s"},
    {"heading.ki", PARAM_TYPE_DOUBLE, F(heading_ki), 0.0, 20.0, "heading hold ki, 1/s^2"},
    {"imu.gyro_scale", PARAM_TYPE_DOUBLE, F(imu_gyro_scale), 0.9, 1.1, "gyro z scale factor"},
    {"debug.motor_hz", PARAM_TYPE_INT, F(debug_motor_hz), 0, 100, "motor_state publish rate, 0 = off"},
};

#define PARAM_COUNT (sizeof(PARAMS) / sizeof(PARAMS[0]))

typedef struct {
    uint32_t name_hash;
    uint32_t bits; // float or int32_t bit pattern
} stored_entry_t;

typedef struct {
    uint32_t magic;
    uint32_t count;
    stored_entry_t entry[PARAM_COUNT];
} stored_set_t;

void Params_Defaults(chassis_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->motor_kp = 1.0f;
    p->motor_ki = 0.2f;
    p->motor_kd = 0.2f;
    p->motor_max_speed = 1.0f;
    p->battery_v_nominal = 0.0f;
    p->kin_scale_x = 1.0f;
    p->kin_scale_y = 1.0f;
    p->kin_y_per_x = 0.0f;
    p->kin_x_per_y = 0.0f;
    p->kin_scale_yaw = 1.0f;
    p->motion_accel_limit = 0.0f;
    p->heading_kp = 3.0f;
    p->heading_ki = 0.8f;
    p->imu_gyro_scale = 1.0f;
    p->debug_motor_hz = 0;
}

const param_info_t *Params_Table(size_t *count)
{
    *count = PARAM_COUNT;
    return PARAMS;
}

const param_info_t *Params_Find(const char *name)
{
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(PARAMS[i].name, name) == 0) {
            return &PARAMS[i];
        }
    }
    return NULL;
}

static void *field_ptr(chassis_params_t *p, const param_info_t *info)
{
    return (uint8_t *)p + info->offset;
}

double Params_Get(const param_info_t *info)
{
    void *f = field_ptr(&g_params, info);
    if (info->type == PARAM_TYPE_INT) {
        return (double)*(int32_t *)f;
    }
    // Values are stored as float; report the shortest decimal that round-trips, so
    // `ros2 param get` shows 1.0015 rather than 1.0015000104904175.
    char buf[24];
    snprintf(buf, sizeof(buf), "%.7g", (double)*(float *)f);
    return strtod(buf, NULL);
}

static bool in_range(const param_info_t *info, double value)
{
    return isfinite(value) && value >= info->min && value <= info->max;
}

bool Params_Set(const param_info_t *info, double value)
{
    if (!in_range(info, value)) {
        return false;
    }
    void *f = field_ptr(&g_params, info);
    if (info->type == PARAM_TYPE_INT) {
        *(int32_t *)f = (int32_t)llround(value);
    } else {
        *(float *)f = (float)value;
    }
    params_version++;
    return true;
}

uint32_t Params_Version(void)
{
    return params_version;
}

// FNV-1a: stored values are matched by name, so adding or reordering parameters in a later
// firmware keeps the stored calibration.
static uint32_t name_hash(const char *s)
{
    uint32_t h = 2166136261u;
    while (*s) {
        h ^= (uint8_t)*s++;
        h *= 16777619u;
    }
    return h;
}

static esp_err_t load(bool *from_nvs)
{
    *from_nvs = false;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    size_t size = 0;
    err = nvs_get_blob(h, NVS_KEY, NULL, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(h);
        return ESP_OK;
    }
    stored_set_t *set = NULL;
    if (err == ESP_OK && size >= offsetof(stored_set_t, entry)) {
        set = malloc(size);
        err = set ? nvs_get_blob(h, NVS_KEY, set, &size) : ESP_ERR_NO_MEM;
    }
    nvs_close(h);
    if (err != ESP_OK || set == NULL || set->magic != STORE_MAGIC) {
        ESP_LOGW(TAG, "stored parameters unreadable (%s), using defaults", esp_err_to_name(err));
        free(set);
        return ESP_OK;
    }
    const size_t n = (size - offsetof(stored_set_t, entry)) / sizeof(stored_entry_t);
    const size_t count = set->count < n ? set->count : n;
    int applied = 0;
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        const uint32_t hash = name_hash(PARAMS[i].name);
        for (size_t k = 0; k < count; k++) {
            if (set->entry[k].name_hash != hash) {
                continue;
            }
            double value;
            if (PARAMS[i].type == PARAM_TYPE_INT) {
                int32_t v;
                memcpy(&v, &set->entry[k].bits, sizeof(v));
                value = v;
            } else {
                float v;
                memcpy(&v, &set->entry[k].bits, sizeof(v));
                value = v;
            }
            if (Params_Set(&PARAMS[i], value)) {
                applied++;
            }
            break;
        }
    }
    free(set);
    *from_nvs = applied > 0;
    ESP_LOGI(TAG, "loaded %d stored parameters", applied);
    return ESP_OK;
}

esp_err_t Params_Init(bool *from_nvs)
{
    Params_Defaults(&g_params);
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        *from_nvs = false;
        return err;
    }
    return load(from_nvs);
}

esp_err_t Params_Save(void)
{
    stored_set_t set;
    memset(&set, 0, sizeof(set));
    set.magic = STORE_MAGIC;
    set.count = PARAM_COUNT;
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        set.entry[i].name_hash = name_hash(PARAMS[i].name);
        memcpy(&set.entry[i].bits, field_ptr(&g_params, &PARAMS[i]), sizeof(uint32_t));
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY, &set, sizeof(set));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t Params_Reset(void)
{
    chassis_params_t d;
    Params_Defaults(&d);
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        void *src = field_ptr(&d, &PARAMS[i]);
        Params_Set(&PARAMS[i], PARAMS[i].type == PARAM_TYPE_INT ? (double)*(int32_t *)src
                                                                 : (double)*(float *)src);
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_key(h, NVS_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}
