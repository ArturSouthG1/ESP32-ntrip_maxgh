/*
 * This file is part of the ESP32-XBee distribution (https://github.com/nebkat/esp32-xbee).
 * Copyright (c) 2019 Nebojsa Cvetkovic.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include <web_server.h>
#include <log.h>
#include <status_led.h>
#include <inttypes.h>

#include <esp_sntp.h>
#include <core_dump.h>
#include <esp_ota_ops.h>
#include <esp_app_format.h>
#include <stream_stats.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "button.h"

#include "config.h"
#include "wifi.h"

#include "uart.h"
#include "interface/ntrip.h"
#include "tasks.h"
#include "cpu_temp.h"
#include "telegram_alert.h"

static const char *TAG = "MAIN";

static char *reset_reason_name(esp_reset_reason_t reason);

/* Factory-reset button: BOOT button pin (ESP32-C3/C6 GPIO9 is the
 * equivalent of ESP32 GPIO0; must be high at reset unless in download mode). */
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C6)
#define RESET_BUTTON_GPIO GPIO_NUM_9
#else
#define RESET_BUTTON_GPIO GPIO_NUM_0
#endif

#if defined(CONFIG_IDF_TARGET_ESP32C6)
/* XIAO ESP32-C6 RF switch: GPIO3 powers the switch (low = enabled),
 * GPIO14 selects the antenna (low = onboard ceramic, high = U.FL). */
static void rf_switch_init(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_3) | (1ULL << GPIO_NUM_14),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(GPIO_NUM_3, 0);
    gpio_set_level(GPIO_NUM_14, 0);
}
#endif

static void reset_button_task() {
    QueueHandle_t button_queue = button_init(PIN_BIT(RESET_BUTTON_GPIO));
    gpio_set_pull_mode(RESET_BUTTON_GPIO, GPIO_PULLUP_ONLY);
    while (true) {
        button_event_t button_ev;
        if (xQueueReceive(button_queue, &button_ev, 1000 / portTICK_PERIOD_MS)) {
            if (button_ev.event == BUTTON_DOWN && button_ev.duration > 5000) {
                config_reset();
                vTaskDelay(2000 / portTICK_PERIOD_MS);
                esp_restart();
            }
        }
    }
}

static void sntp_time_set_handler(struct timeval *tv) {
    ESP_LOGI(TAG, "Synced time from SNTP");
}

static void mode_query_task(void *ctx) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    char command[] = "MODE\r\n";
    uart_write(command, sizeof(command) - 1);
    /* Enable GSV output on the UM980; GLGSV is the only NMEA source of
     * GLONASS satellite counts because its GSA omits System ID 2. */
    char gsv_command[] = "gpgsv com2 1\r\n";
    uart_write(gsv_command, sizeof(gsv_command) - 1);
    ESP_LOGI(TAG, "Sent MODE query and GSV enable over UART after startup delay");
    vTaskDelete(NULL);
}

void app_main()
{
#if defined(CONFIG_IDF_TARGET_ESP32C6)
    rf_switch_init();
#endif
    status_led_init();
    status_led_handle_t status_led = status_led_add(0xFFFFFF33, STATUS_LED_FADE, 250, 2500, 0);

    log_init();
    esp_log_set_vprintf(log_vprintf);
    esp_log_level_set("gpio", ESP_LOG_WARN);
    esp_log_level_set("system_api", ESP_LOG_WARN);
    esp_log_level_set("wifi", ESP_LOG_WARN);
    esp_log_level_set("esp_netif_handlers", ESP_LOG_WARN);

    core_dump_check();

    xTaskCreate(reset_button_task, "reset_button", 4096, NULL, TASK_PRIORITY_RESET_BUTTON, NULL);

    stream_stats_init();

    config_init();
    cpu_temp_init();
    uart_init();
    xTaskCreate(mode_query_task, "mode_query", 2048, NULL, TASK_PRIORITY_UART, NULL);

    esp_reset_reason_t reset_reason = esp_reset_reason();

    const esp_app_desc_t *app_desc = esp_app_get_description();
    char elf_buffer[17];
    esp_app_get_elf_sha256(elf_buffer, sizeof(elf_buffer));

    uart_nmea("$PESP,INIT,START,%s,%s", app_desc->version, reset_reason_name(reset_reason));

    ESP_LOGI(TAG, "╔══════════════════════════════════════════════╗");
    ESP_LOGI(TAG, "║ ESP32 NTRIP Duo %-28s "                      "║", app_desc->version);
    ESP_LOGI(TAG, "╠══════════════════════════════════════════════╣");
    ESP_LOGI(TAG, "║ Compiled: %8s %-25s "                       "║", app_desc->time, app_desc->date);
    ESP_LOGI(TAG, "║ ELF SHA256: %-32s "                         "║", elf_buffer);
    ESP_LOGI(TAG, "║ ESP-IDF: %-35s "                            "║", app_desc->idf_ver);
    ESP_LOGI(TAG, "╟──────────────────────────────────────────────╢");
    ESP_LOGI(TAG, "║ Reset reason: %-30s "                       "║", reset_reason_name(reset_reason));
    ESP_LOGI(TAG, "╟──────────────────────────────────────────────╢");
    ESP_LOGI(TAG, "║ Author: Nebojša Cvetković                    ║");
    ESP_LOGI(TAG, "║ Source: https://github.com/nebkat/esp32-xbee ║");
    ESP_LOGI(TAG, "║ Modified for dual NTRIP:                     ║");
    ESP_LOGI(TAG, "║ https://github.com/incarvr6/esp32-ntrip-DUO  ║");
    ESP_LOGI(TAG, "╚══════════════════════════════════════════════╝");

    esp_event_loop_create_default();

    vTaskDelay(pdMS_TO_TICKS(2500));
    status_led->interval = 100;
    status_led->duration = 1000;
    status_led->flashing_mode = STATUS_LED_BLINK;

    if (reset_reason != ESP_RST_POWERON && reset_reason != ESP_RST_SW && reset_reason != ESP_RST_WDT) {
        status_led->active = false;
        status_led_handle_t error_led = status_led_add(0xFF000033, STATUS_LED_BLINK, 50, 10000, 0);

        vTaskDelay(pdMS_TO_TICKS(10000));

        status_led_remove(error_led);
        status_led->active = true;
    }

    esp_netif_init();

    wifi_init();

    web_server_init();

    telegram_alert_init();

    ntrip_server_init();
    ntrip_server_2_init();




    uart_nmea("$PESP,INIT,COMPLETE");

    wait_for_ip();

    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    sntp_set_sync_mode(SNTP_SYNC_MODE_SMOOTH);
    sntp_set_time_sync_notification_cb(sntp_time_set_handler);
    esp_sntp_init();

    // Heap watchdog: log every 60s, auto-restart if critically low
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(60000));

        multi_heap_info_t info;
        heap_caps_get_info(&info, MALLOC_CAP_DEFAULT);

        uint32_t total = info.total_allocated_bytes + info.total_free_bytes;
        if (total == 0) continue;  // guard against divide-by-zero on very early boot
        uint32_t free_pct = 100 * info.total_free_bytes / total;

        ESP_LOGI(TAG, "Heap: %"PRIu32" free / %"PRIu32" total (%"PRIu32"%%), min free: %"PRIu32"",
                (uint32_t)info.total_free_bytes, total, free_pct,
                (uint32_t)info.minimum_free_bytes);

        if (info.total_free_bytes < 20000) {
            ESP_LOGE(TAG, "Heap critically low (%"PRIu32" bytes free), restarting to prevent lockup",
                    (uint32_t)info.total_free_bytes);
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_restart();
        }
    }
}

static char *reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        default:
        case ESP_RST_UNKNOWN:
            return "UNKNOWN";
        case ESP_RST_POWERON:
            return "POWERON";
        case ESP_RST_EXT:
            return "EXTERNAL";
        case ESP_RST_SW:
            return "SOFTWARE";
        case ESP_RST_PANIC:
            return "PANIC";
        case ESP_RST_INT_WDT:
            return "INTERRUPT_WATCHDOG";
        case ESP_RST_TASK_WDT:
            return "TASK_WATCHDOG";
        case ESP_RST_WDT:
            return "OTHER_WATCHDOG";
        case ESP_RST_DEEPSLEEP:
            return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:
            return "BROWNOUT";
        case ESP_RST_SDIO:
            return "SDIO";
    }
}