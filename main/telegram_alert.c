/*
 * CPU over-temperature alerts via the Telegram Bot API.
 *
 * While the on-chip temperature sensor reads above CONFIG_TELEGRAM_TEMP_THRESHOLD_C,
 * a message is sent to the configured Telegram chat as soon as the threshold is
 * crossed and then repeated every CONFIG_TELEGRAM_ALERT_INTERVAL_SEC seconds
 * (one hour by default). When the temperature drops back below the threshold
 * the cycle is reset.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_http_client.h"
#include "cJSON.h"

#include "tasks.h"
#include "cpu_temp.h"
#include "telegram_alert.h"

/* Buffer for getUpdates responses (only the last message is requested). */
#define TELEGRAM_UPDATES_BUF_SIZE 1024

static const char *TAG = "TELEGRAM";

/* Trusted CA certificates for https://api.telegram.org (embedded from main/telegram_ca.pem). */
extern const char telegram_ca_pem_start[] asm("_binary_telegram_ca_pem_start");

typedef struct {
    char *buf;
    size_t size;
    size_t len;
} http_response_t;

/* Runtime chat ID: CONFIG_TELEGRAM_CHAT_ID if set, otherwise discovered from getUpdates. */
static char s_chat_id[32] = CONFIG_TELEGRAM_CHAT_ID;

static esp_err_t telegram_http_event_handler(esp_http_client_event_t *evt)
{
    http_response_t *resp = (http_response_t *) evt->user_data;
    if (evt->event_id == HTTP_EVENT_ON_DATA && resp != NULL && resp->buf != NULL && resp->size > 1) {
        if (evt->data_len > 0 && evt->data != NULL) {
            size_t space = resp->size - 1 - resp->len;
            size_t copy = (size_t) evt->data_len;
            if (copy > space) copy = space;
            if (copy > 0) {
                memcpy(resp->buf + resp->len, evt->data, copy);
                resp->len += copy;
                resp->buf[resp->len] = '\0';
            }
        }
    }
    return ESP_OK;
}

static esp_err_t telegram_http_request(const char *path, const char *json_body, http_response_t *resp)
{
    char url[256];
    int n = snprintf(url, sizeof(url), "https://api.telegram.org/bot%s/%s",
                     CONFIG_TELEGRAM_BOT_TOKEN, path);
    if (n <= 0 || n >= (int) sizeof(url)) {
        return ESP_ERR_INVALID_SIZE;
    }

    esp_http_client_config_t config = {
            .url = url,
            .method = json_body != NULL ? HTTP_METHOD_POST : HTTP_METHOD_GET,
            .timeout_ms = 10000,
            .event_handler = telegram_http_event_handler,
            .user_data = resp,
            .cert_pem = telegram_ca_pem_start,
            .buffer_size = 1024,
            .buffer_size_tx = 512,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        ESP_LOGW(TAG, "Could not create HTTP client");
        return ESP_ERR_NO_MEM;
    }

    if (json_body != NULL) {
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, json_body, (int) strlen(json_body));
    }

    esp_err_t err = esp_http_client_perform(client);
    int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : 0;
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "HTTPS request to %s failed: %s", path, esp_err_to_name(err));
        return err;
    }
    if (status != 200) {
        ESP_LOGW(TAG, "Telegram %s returned HTTP %d: %s", path, status,
                 (resp != NULL && resp->buf != NULL) ? resp->buf : "");
        return ESP_FAIL;
    }
    return ESP_OK;
}

/*
 * Resolve the target chat ID. If CONFIG_TELEGRAM_CHAT_ID is empty, look at the
 * most recent update of the bot (getUpdates?offset=-1): any message the user has
 * sent to the bot once is enough to discover the chat ID.
 */
static bool telegram_resolve_chat_id(char *out, size_t out_size)
{
    if (s_chat_id[0] != '\0') {
        strlcpy(out, s_chat_id, out_size);
        return true;
    }

    char *body = malloc(TELEGRAM_UPDATES_BUF_SIZE);
    if (body == NULL) {
        return false;
    }
    body[0] = '\0';
    http_response_t resp = { .buf = body, .size = TELEGRAM_UPDATES_BUF_SIZE, .len = 0 };

    esp_err_t err = telegram_http_request("getUpdates?limit=1&offset=-1", NULL, &resp);
    cJSON *root = (err == ESP_OK) ? cJSON_Parse(body) : NULL;
    free(body);
    if (root == NULL) {
        if (err == ESP_OK) {
            ESP_LOGW(TAG, "Could not parse getUpdates response");
        }
        return false;
    }

    bool found = false;
    const cJSON *result = cJSON_GetObjectItemCaseSensitive(root, "result");
    if (cJSON_IsArray(result)) {
        const cJSON *update = NULL;
        cJSON_ArrayForEach(update, result) {
            const cJSON *message = cJSON_GetObjectItemCaseSensitive(update, "message");
            if (!cJSON_IsObject(message)) {
                message = cJSON_GetObjectItemCaseSensitive(update, "channel_post");
            }
            if (!cJSON_IsObject(message)) {
                continue;
            }
            const cJSON *chat = cJSON_GetObjectItemCaseSensitive(message, "chat");
            const cJSON *id = cJSON_GetObjectItemCaseSensitive(chat, "id");
            if (cJSON_IsNumber(id)) {
                snprintf(out, out_size, "%lld", (long long) id->valuedouble);
                strlcpy(s_chat_id, out, sizeof(s_chat_id));
                found = true;
            }
        }
    }
    cJSON_Delete(root);

    if (found) {
        ESP_LOGI(TAG, "Discovered Telegram chat ID %s", s_chat_id);
    } else {
        ESP_LOGW(TAG, "Telegram chat ID is not configured: send any message to the bot once");
    }
    return found;
}

static esp_err_t telegram_send_message(const char *text)
{
    char chat_id[32];
    if (!telegram_resolve_chat_id(chat_id, sizeof(chat_id))) {
        return ESP_ERR_NOT_FOUND;
    }

    /* Text is built by this file (ASCII, no quotes/backslashes), so no JSON escaping is needed. */
    char payload[512];
    int n = snprintf(payload, sizeof(payload), "{\"chat_id\":\"%s\",\"text\":\"%s\"}", chat_id, text);
    if (n <= 0 || n >= (int) sizeof(payload)) {
        return ESP_ERR_INVALID_SIZE;
    }

    char response[256];
    response[0] = '\0';
    http_response_t resp = { .buf = response, .size = sizeof(response), .len = 0 };
    return telegram_http_request("sendMessage", payload, &resp);
}

static void telegram_alert_task(void *ctx)
{
    const float threshold = (float) CONFIG_TELEGRAM_TEMP_THRESHOLD_C;
    const int64_t interval_us = (int64_t) CONFIG_TELEGRAM_ALERT_INTERVAL_SEC * 1000000LL;

    bool over_threshold = false;
    int64_t next_attempt_us = 0;

    while (true) {
        float temp = 0.0f;
        esp_err_t err = cpu_temp_read(&temp);
        if (err == ESP_OK) {
            int64_t now = esp_timer_get_time();
            if (temp > threshold) {
                if (!over_threshold) {
                    ESP_LOGW(TAG, "CPU temperature %.1f C is above %.0f C", temp, threshold);
                    over_threshold = true;
                    next_attempt_us = now;
                }
                if (now >= next_attempt_us) {
                    char text[192];
                    snprintf(text, sizeof(text),
                             "ESP32 NTRIP Duo: CPU temperature %.1f C (threshold %d C), heap %lu B free, uptime %lu s",
                             temp, CONFIG_TELEGRAM_TEMP_THRESHOLD_C,
                             (unsigned long) esp_get_free_heap_size(),
                             (unsigned long) (now / 1000000LL));
                    if (telegram_send_message(text) == ESP_OK) {
                        ESP_LOGI(TAG, "Telegram alert sent (CPU %.1f C)", temp);
                        next_attempt_us = now + interval_us;
                    } else {
                        ESP_LOGW(TAG, "Telegram alert failed, retrying on next poll (%d s)",
                                 CONFIG_TELEGRAM_TEMP_POLL_SEC);
                        next_attempt_us = now;
                    }
                }
            } else if (over_threshold) {
                ESP_LOGI(TAG, "CPU temperature %.1f C is back to normal", temp);
                over_threshold = false;
                next_attempt_us = 0;
            }
        } else {
            ESP_LOGW(TAG, "CPU temperature read failed: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(CONFIG_TELEGRAM_TEMP_POLL_SEC * 1000));
    }
}

void telegram_alert_init(void)
{
    if (CONFIG_TELEGRAM_BOT_TOKEN[0] == '\0') {
        ESP_LOGW(TAG, "Telegram bot token is not configured: temperature alerts disabled");
        return;
    }

    esp_err_t err = cpu_temp_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Temperature sensor unavailable: %s", esp_err_to_name(err));
        return;
    }

    BaseType_t created = xTaskCreate(telegram_alert_task, "telegram_alert", 8192, NULL, TASK_PRIORITY_STATS, NULL);
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Could not create telegram_alert task");
        return;
    }

    ESP_LOGI(TAG, "Alerts enabled: threshold %d C, repeat every %d s",
             CONFIG_TELEGRAM_TEMP_THRESHOLD_C, CONFIG_TELEGRAM_ALERT_INTERVAL_SEC);
}
