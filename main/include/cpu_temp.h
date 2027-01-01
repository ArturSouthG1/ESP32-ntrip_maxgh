#ifndef ESP32_XBEE_CPU_TEMP_H
#define ESP32_XBEE_CPU_TEMP_H

#include <esp_err.h>

/** Install and enable the on-chip temperature sensor. Idempotent; call once from app_main(). */
esp_err_t cpu_temp_init(void);

/**
 * Read the CPU temperature in degrees Celsius.
 * Returns ESP_ERR_INVALID_STATE if the sensor has not been initialised yet.
 */
esp_err_t cpu_temp_read(float *celsius);

#endif // ESP32_XBEE_CPU_TEMP_H
