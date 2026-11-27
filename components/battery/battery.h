#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"

/**
 * Initialize the onboard battery voltage ADC.
 *
 * The Yahboom MicroROS board routes its battery divider to GPIO3
 * (ADC1 channel 2).
 */
esp_err_t Battery_Init(void);

/**
 * Read the battery terminal voltage in volts.
 *
 * Returns NAN when the ADC is not initialized or a conversion fails.
 */
float Battery_Get_Voltage(void);

/**
 * Low-pass filtered battery voltage in volts, NAN before the first sample.
 *
 * The ADC is read only by the motor task (it also uses the value for the feedforward
 * battery compensation), which stores the filtered value with Battery_Set_Filtered_Voltage().
 */
float Battery_Get_Filtered_Voltage(void);
void Battery_Set_Filtered_Voltage(float volts);

#ifdef __cplusplus
}
#endif
