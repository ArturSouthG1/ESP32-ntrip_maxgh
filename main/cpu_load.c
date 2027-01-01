/*
 * CPU load sampler using FreeRTOS run time statistics.
 *
 * Requires CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y with the ESP timer as the
 * run time stats clock (1 MHz, 32-bit, wraps about every 71 minutes).
 *
 * Every window the task list is snapshotted with uxTaskGetSystemState() and the
 * run time counters of all tasks (including the idle task) are compared with
 * the previous snapshot. CPU load is the fraction of the summed run time
 * counters during which a task other than idle was running:
 *     load = (sum_of_task_deltas - idle_delta) / sum_of_task_deltas * 100
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_err.h>

#include "cpu_load.h"
#include "tasks.h"

#if !defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) || \
    !defined(CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER)
#error "CPU load requires CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y and CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER=y"
#endif

#define CPU_LOAD_PERIOD_MS 1000
#define CPU_LOAD_TASK_STACK 4096
#define CPU_LOAD_TASK_PRIORITY TASK_PRIORITY_STATS
#define CPU_LOAD_MAX_TASKS 32

typedef struct {
    TaskHandle_t handle;
    configRUN_TIME_COUNTER_TYPE counter;
} cpu_load_task_entry_t;

static volatile uint8_t s_load_pct = 0;
static volatile bool s_valid = false;
static bool s_started = false;

static bool is_idle_task_name(const char *name)
{
    /* IDF idle task is named "IDLE" (single core) or "IDLE0"/"IDLE1". */
    return (strncmp(name, "IDLE", 4) == 0 &&
            (name[4] == '\0' || (name[4] >= '0' && name[4] <= '9')));
}

static void cpu_load_task(void *ctx)
{
    (void)ctx;

    TaskStatus_t *tasks = calloc(CPU_LOAD_MAX_TASKS, sizeof(TaskStatus_t));
    cpu_load_task_entry_t *prev = calloc(CPU_LOAD_MAX_TASKS, sizeof(cpu_load_task_entry_t));
    if (tasks == NULL || prev == NULL) {
        free(tasks);
        free(prev);
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_wake = xTaskGetTickCount();
    UBaseType_t prev_count = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CPU_LOAD_PERIOD_MS));

        UBaseType_t count = uxTaskGetSystemState(tasks, CPU_LOAD_MAX_TASKS, NULL);
        if (count == 0 || count > CPU_LOAD_MAX_TASKS) {
            continue;
        }

        if (prev_count > 0) {
            uint64_t total_delta = 0;
            uint64_t idle_delta = 0;

            for (UBaseType_t i = 0; i < count; i++) {
                bool matched = false;
                uint32_t prev_counter = 0;
                for (UBaseType_t j = 0; j < prev_count; j++) {
                    if (prev[j].handle == tasks[i].xHandle) {
                        matched = true;
                        prev_counter = prev[j].counter;
                        break;
                    }
                }
                if (!matched) continue;

                uint32_t cur = (uint32_t)tasks[i].ulRunTimeCounter;
                uint32_t delta = cur - prev_counter; /* wrap-safe */

                total_delta += delta;
                if (is_idle_task_name(tasks[i].pcTaskName)) {
                    idle_delta += delta;
                }
            }

            if (total_delta > 0) {
                uint64_t busy = total_delta - idle_delta;
                uint32_t load = (uint32_t)((busy * 100ULL) / total_delta);
                if (load > 100) load = 100;
                s_load_pct = (uint8_t)load;
                s_valid = true;
            }
        }

        prev_count = count;
        for (UBaseType_t i = 0; i < count; i++) {
            prev[i].handle = tasks[i].xHandle;
            prev[i].counter = (configRUN_TIME_COUNTER_TYPE)(uint32_t)tasks[i].ulRunTimeCounter;
        }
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
