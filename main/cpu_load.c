/*
 * CPU load sampler using FreeRTOS run time statistics.
 *
 * Requires CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y and the ESP timer as the
 * run time stats clock (1 MHz, 32-bit, wraps about every 71 minutes).
 * The idle task counter is sampled once per window; the CPU is considered busy
 * for the part of the window during which the idle task was not running.
 */
#include <stdbool.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/idf_additions.h>
#include <esp_err.h>
#include <esp_timer.h>

#include "cpu_load.h"
#include "tasks.h"

#if !defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) || \
    !defined(CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER)
#error "CPU load requires CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y and CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER=y"
#endif

#define CPU_LOAD_PERIOD_MS 1000
#define CPU_LOAD_TASK_STACK 3072
#define CPU_LOAD_TASK_PRIORITY TASK_PRIORITY_STATS

static volatile uint8_t s_load_pct = 0;
static volatile bool s_valid = false;
static bool s_started = false;

static void cpu_load_task(void *ctx)
{
    (void)ctx;

    TickType_t last_wake = xTaskGetTickCount();
    int64_t prev_time_us = esp_timer_get_time();
    uint32_t prev_idle = (uint32_t)ulTaskGetIdleRunTimeCounterForCore(0);

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CPU_LOAD_PERIOD_MS));

        int64_t now_us = esp_timer_get_time();
        uint32_t idle_now = (uint32_t)ulTaskGetIdleRunTimeCounterForCore(0);

        uint64_t elapsed_us = (uint64_t)(now_us - prev_time_us);
        uint32_t idle_delta = idle_now - prev_idle; // unsigned wrap-safe difference
        prev_time_us = now_us;
        prev_idle = idle_now;

        if (elapsed_us == 0) continue;

        /* Counter is in microseconds (ESP timer clock); treat elapsed_us as
         * the wall-clock window and idle_delta as busy/idle accounting. */
        uint64_t idle_us = (uint64_t)idle_delta;
        uint8_t load;
        if (idle_us >= elapsed_us) {
            load = 0;
        } else {
            load = (uint8_t)(((elapsed_us - idle_us) * 100ULL) / elapsed_us);
            if (load > 100) load = 100;
        }

        s_load_pct = load;
        s_valid = true;
    }
}

esp_err_t cpu_load_init(void)
{
    if (s_started) return ESP_OK;

    BaseType_t ok = xTaskCreate(cpu_load_task, "cpu_load", CPU_LOAD_TASK_STACK,
                                NULL, CPU_LOAD_TASK_PRIORITY, NULL);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    s_started = true;
    return ESP_OK;
}

esp_err_t cpu_load_read(uint8_t *percent)
{
    if (percent == NULL) return ESP_ERR_INVALID_ARG;
    if (!s_valid) return ESP_ERR_INVALID_STATE;
    *percent = s_load_pct;
    return ESP_OK;
}
