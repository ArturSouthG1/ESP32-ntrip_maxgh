#ifndef ESP32_XBEE_CPU_LOAD_H
#define ESP32_XBEE_CPU_LOAD_H

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

/** Start the CPU load sampler task. Idempotent; call once from app_main(). */
esp_err_t cpu_load_init(void);

/**
 * Read the most recent CPU load in percent (0..100) over the last sampling window.
 * Returns ESP_ERR_INVALID_STATE if the sampler has not produced a value yet.
 */
esp_err_t cpu_load_read(uint8_t *percent);

#endif // ESP32_XBEE_CPU_LOAD_H
