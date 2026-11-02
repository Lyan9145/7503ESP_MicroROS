#include "imu.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define IMU_I2C_PORT I2C_NUM_0
#define IMU_I2C_SDA GPIO_NUM_40
#define IMU_I2C_SCL GPIO_NUM_39
#define IMU_I2C_SPEED_HZ 400000
#define IMU_I2C_TIMEOUT_MS 100

// ICM-42670-P bank 0 registers
#define REG_SIGNAL_PATH_RESET 0x02
#define REG_TEMP_DATA1 0x09
#define REG_PWR_MGMT0 0x1F
#define REG_GYRO_CONFIG0 0x20
#define REG_ACCEL_CONFIG0 0x21
#define REG_GYRO_CONFIG1 0x23
#define REG_ACCEL_CONFIG1 0x24
#define REG_WHO_AM_I 0x75

#define ICM42670P_WHO_AM_I 0x67
#define SOFT_RESET_DEVICE_CONFIG 0x10
// FS_SEL in bits [6:5], ODR in bits [3:0]; ODR 0b0111 = 400 Hz
// +-500 dps covers the chassis spin rate with 4x the resolution of +-2000 dps.
#define GYRO_CONFIG0_500DPS_400HZ ((2 << 5) | 0x07)
#define ACCEL_CONFIG0_4G_400HZ ((2 << 5) | 0x07)
// GYRO_MODE bits [3:2] and ACCEL_MODE bits [1:0] = low-noise
#define PWR_MGMT0_ACCEL_GYRO_LN 0x0F
// UI_FILT_BW in bits [2:0]; 0b101 = 34 Hz, below the 50 Hz Nyquist of 100 Hz polling.
#define UI_FILT_BW_MASK 0x07
#define UI_FILT_BW_34HZ 0x05

#define ACCEL_LSB_PER_G 8192.0f
#define GYRO_LSB_PER_DPS 65.5f

static const char *TAG = "IMU";
static i2c_master_bus_handle_t imu_bus;
static i2c_master_dev_handle_t imu_dev;

static esp_err_t imu_read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(imu_dev, &reg, 1, buf, len, IMU_I2C_TIMEOUT_MS);
}

static esp_err_t imu_write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {reg, value};
    return i2c_master_transmit(imu_dev, tx, sizeof(tx), IMU_I2C_TIMEOUT_MS);
}

static esp_err_t imu_update_reg(uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t cur = 0;
    esp_err_t ret = imu_read_regs(reg, &cur, 1);
    if (ret != ESP_OK) {
        return ret;
    }
    return imu_write_reg(reg, (cur & ~mask) | (value & mask));
}

static esp_err_t imu_attach(uint16_t address)
{
    const i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = IMU_I2C_SPEED_HZ,
    };
    esp_err_t ret = i2c_master_bus_add_device(imu_bus, &dev_config, &imu_dev);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t who = 0;
    ret = imu_read_regs(REG_WHO_AM_I, &who, 1);
    if (ret == ESP_OK && who != ICM42670P_WHO_AM_I) {
        ESP_LOGW(TAG, "0x%02X WHO_AM_I=0x%02X, expected 0x%02X", address, who, ICM42670P_WHO_AM_I);
        ret = ESP_ERR_NOT_FOUND;
    }
    if (ret != ESP_OK) {
        i2c_master_bus_rm_device(imu_dev);
        imu_dev = NULL;
    }
    return ret;
}

esp_err_t Imu_Init(void)
{
    if (imu_dev != NULL) {
        return ESP_OK;
    }

    if (imu_bus == NULL) {
        const i2c_master_bus_config_t bus_config = {
            .i2c_port = IMU_I2C_PORT,
            .sda_io_num = IMU_I2C_SDA,
            .scl_io_num = IMU_I2C_SCL,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        esp_err_t ret = i2c_new_master_bus(&bus_config, &imu_bus);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    const uint16_t addresses[] = {0x68, 0x69};
    esp_err_t ret = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < sizeof(addresses) / sizeof(addresses[0]); i++) {
        ret = imu_attach(addresses[i]);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "ICM-42670-P found at 0x%02X", addresses[i]);
            break;
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ICM-42670-P not found: %s", esp_err_to_name(ret));
        return ret;
    }

    // Soft reset needs about 1 ms before registers are accessible again.
    ret = imu_write_reg(REG_SIGNAL_PATH_RESET, SOFT_RESET_DEVICE_CONFIG);
    if (ret != ESP_OK) {
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    ret = imu_write_reg(REG_GYRO_CONFIG0, GYRO_CONFIG0_500DPS_400HZ);
    if (ret == ESP_OK) {
        ret = imu_write_reg(REG_ACCEL_CONFIG0, ACCEL_CONFIG0_4G_400HZ);
    }
    if (ret == ESP_OK) {
        ret = imu_update_reg(REG_GYRO_CONFIG1, UI_FILT_BW_MASK, UI_FILT_BW_34HZ);
    }
    if (ret == ESP_OK) {
        ret = imu_update_reg(REG_ACCEL_CONFIG1, UI_FILT_BW_MASK, UI_FILT_BW_34HZ);
    }
    if (ret == ESP_OK) {
        ret = imu_write_reg(REG_PWR_MGMT0, PWR_MGMT0_ACCEL_GYRO_LN);
    }
    if (ret != ESP_OK) {
        return ret;
    }
    // Gyroscope start-up time is 45 ms after leaving off mode.
    vTaskDelay(pdMS_TO_TICKS(50));
    return ESP_OK;
}

esp_err_t Imu_Read(imu_data_t *data)
{
    if (imu_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    // TEMP_DATA1 .. GYRO_DATA_Z0 are contiguous: temp, accel XYZ, gyro XYZ.
    uint8_t buf[14];
    esp_err_t ret = imu_read_regs(REG_TEMP_DATA1, buf, sizeof(buf));
    if (ret != ESP_OK) {
        return ret;
    }

    int16_t temp_raw = (int16_t)((buf[0] << 8) | buf[1]);
    data->temperature_c = temp_raw / 128.0f + 25.0f;
    for (int i = 0; i < 3; i++) {
        data->accel_raw[i] = (int16_t)((buf[2 + 2 * i] << 8) | buf[3 + 2 * i]);
        data->gyro_raw[i] = (int16_t)((buf[8 + 2 * i] << 8) | buf[9 + 2 * i]);
        data->accel_g[i] = data->accel_raw[i] / ACCEL_LSB_PER_G;
        data->gyro_dps[i] = data->gyro_raw[i] / GYRO_LSB_PER_DPS;
    }
    return ESP_OK;
}
