/*
 * On-chip CPU temperature sensor (internal temperature sensor of the ESP32-C6).
 */
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_log.h>
#include <esp_err.h>
#include "driver/temperature_sensor.h"
#include "cpu_temp.h"

#define CPU_TEMP_MIN_C (-10)
#define CPU_TEMP_MAX_C (80)

static const char *TAG = "CPU_TEMP";

static temperature_sensor_handle_t s_sensor = NULL;
static SemaphoreHandle_t s_lock = NULL;

esp_err_t cpu_temp_init(void)
{
    if (s_sensor != NULL) {
        return ESP_OK;
    }

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            ESP_LOGE(TAG, "Could not create temperature lock");
            return ESP_ERR_NO_MEM;
        }
    }

    temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(CPU_TEMP_MIN_C, CPU_TEMP_MAX_C);
    esp_err_t err = temperature_sensor_install(&config, &s_sensor);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "temperature_sensor_install failed: %s", esp_err_to_name(err));
        s_sensor = NULL;
        return err;
    }

    err = temperature_sensor_enable(s_sensor);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "temperature_sensor_enable failed: %s", esp_err_to_name(err));
        temperature_sensor_uninstall(s_sensor);
        s_sensor = NULL;
        return err;
    }

    ESP_LOGI(TAG, "CPU temperature sensor enabled (%d..%d C)", CPU_TEMP_MIN_C, CPU_TEMP_MAX_C);
    return ESP_OK;
}

esp_err_t cpu_temp_read(float *celsius)
{
    if (celsius == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_sensor == NULL || s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = temperature_sensor_get_celsius(s_sensor, celsius);
    xSemaphoreGive(s_lock);

    return err;
}
