#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
} imu_data_t;

/**
 * Initialize the onboard ICM-42670-P IMU.
 *
 * The Yahboom MicroROS board connects the IMU to I2C SDA GPIO40 and
 * SCL GPIO39. Both 7-bit addresses 0x68 and 0x69 are probed. The sensor is
 * configured for +-4 g, +-500 dps, 400 Hz ODR, 34 Hz UI low-pass filter and
 * low-noise mode.
 */
esp_err_t Imu_Init(void);

/**
 * Read one coherent accelerometer, gyroscope and temperature sample.
 */
esp_err_t Imu_Read(imu_data_t *data);

#ifdef __cplusplus
}
#endif
