#include "battery.h"

#include <math.h>

#include "esp_log.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#define BATTERY_ADC_CHANNEL ADC_CHANNEL_2
#define BATTERY_ADC_ATTEN ADC_ATTEN_DB_12
#define BATTERY_VOLTAGE_SCALE 4.03f

static const char *TAG = "Battery";
static adc_oneshot_unit_handle_t battery_adc_handle;
static adc_cali_handle_t battery_cali_handle;
static bool battery_calibrated;
static volatile float battery_filtered = NAN;

static bool battery_calibration_init(void)
{
    esp_err_t ret = ESP_FAIL;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = BATTERY_ADC_CHANNEL,
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_config, &battery_cali_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration: curve fitting");
        return true;
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_line_fitting(&cali_config, &battery_cali_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration: line fitting");
        return true;
    }
#endif

    ESP_LOGW(TAG, "ADC calibration unavailable: %s", esp_err_to_name(ret));
    return false;
}

esp_err_t Battery_Init(void)
{
    if (battery_adc_handle != NULL) {
        return ESP_OK;
    }

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
    };
    esp_err_t ret = adc_oneshot_new_unit(&unit_config, &battery_adc_handle);
    if (ret != ESP_OK) {
        return ret;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = BATTERY_ADC_ATTEN,
    };
    ret = adc_oneshot_config_channel(battery_adc_handle, BATTERY_ADC_CHANNEL, &channel_config);
    if (ret != ESP_OK) {
        adc_oneshot_del_unit(battery_adc_handle);
        battery_adc_handle = NULL;
        return ret;
    }

    battery_calibrated = battery_calibration_init();
    ESP_LOGI(TAG, "Battery ADC initialized on GPIO3 (ADC1 channel 2)");
    return ESP_OK;
}

float Battery_Get_Voltage(void)
{
    if (battery_adc_handle == NULL) {
        return NAN;
    }

    int adc_raw = 0;
    esp_err_t ret = adc_oneshot_read(battery_adc_handle, BATTERY_ADC_CHANNEL, &adc_raw);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Battery ADC read failed: %s", esp_err_to_name(ret));
        return NAN;
    }

    int gpio_voltage_mv;
    if (battery_calibrated) {
        ret = adc_cali_raw_to_voltage(battery_cali_handle, adc_raw, &gpio_voltage_mv);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Battery ADC calibration failed: %s", esp_err_to_name(ret));
            return NAN;
        }
    } else {
        // 12 dB attenuation covers the ADC input range when calibration data is absent.
        gpio_voltage_mv = (int)lroundf((float)adc_raw * 3100.0f / 4095.0f);
    }

    return (gpio_voltage_mv / 1000.0f) * BATTERY_VOLTAGE_SCALE;
}

float Battery_Get_Filtered_Voltage(void)
{
    return battery_filtered;
}

void Battery_Set_Filtered_Voltage(float volts)
{
    battery_filtered = volts;
}
