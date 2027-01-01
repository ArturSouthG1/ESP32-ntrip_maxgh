/*
 * CPU temperature alerts via the Telegram Bot API.
 *
 * Behaviour (threshold CONFIG_TELEGRAM_TEMP_THRESHOLD_C, default 50 C):
 *  - the sensor is checked every CONFIG_TELEGRAM_TEMP_POLL_SEC seconds;
 *  - as soon as the temperature rises above the threshold an alert is sent;
 *  - while it stays above the threshold an extra alert is sent at the start of
 *    every full hour (1:00, 2:00, ...);
 *  - as soon as it drops back to or below the threshold a "normal" alert is
 *    sent, and the cycle is reset;
 *  - a startup message is sent once after boot (CONFIG_TELEGRAM_STARTUP_MESSAGE).
 *
 * HTTPS to api.telegram.org is verified against the embedded GoDaddy CA chain,
 * so the system clock must be valid before the first request: SNTP is started
 * here and requests are only attempted after the time has been synchronised.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <time.h>
#include <sys/time.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_sntp.h"
#include "esp_http_client.h"
#include "cJSON.h"

#include "tasks.h"
#include "cpu_temp.h"
#include "telegram_alert.h"

/* Buffer for getUpdates responses (only the last message is requested). */
#define TELEGRAM_UPDATES_BUF_SIZE 1024
/* Retry interval for a pending message (no WiFi, Telegram unreachable, ...). */
#define TELEGRAM_RETRY_INTERVAL_US (15LL * 1000000LL)
/* Task tick while waiting for the next poll/hour boundary. */
#define TELEGRAM_LOOP_INTERVAL_MS 1000
/* Epoch after which the clock is considered valid (2023-11-14). */
#define TELEGRAM_VALID_EPOCH 1700000000L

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

static volatile bool s_time_synced = false;

static void telegram_time_sync_cb(struct timeval *tv)
{
    (void) tv;
    s_time_synced = true;
}

static void telegram_time_init(void)
{
    /* Moscow time (UTC+3, no DST) for readable timestamps and hourly schedule. */
    setenv("TZ", "MSK-3", 1);
    tzset();

    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_setservername(1, "time.google.com");
    esp_sntp_setservername(2, "time.cloudflare.com");
    esp_sntp_set_time_sync_notification_cb(telegram_time_sync_cb);
    esp_sntp_init();
}

static bool telegram_time_valid(void)
{
    if (s_time_synced) {
        return true;
    }
    return time(NULL) > TELEGRAM_VALID_EPOCH;
}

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
    char payload[768];
    int n = snprintf(payload, sizeof(payload), "{\"chat_id\":\"%s\",\"text\":\"%s\"}", chat_id, text);
    if (n <= 0 || n >= (int) sizeof(payload)) {
        return ESP_ERR_INVALID_SIZE;
    }

    char response[256];
    response[0] = '\0';
    http_response_t resp = { .buf = response, .size = sizeof(response), .len = 0 };
    return telegram_http_request("sendMessage", payload, &resp);
}

typedef enum {
    ALERT_STARTUP = 0,
    ALERT_RISE,
    ALERT_FALL,
    ALERT_HOURLY,
} alert_kind_t;

static void telegram_build_text(char *text, size_t size, alert_kind_t kind, float temp,
                                bool have_temp, const struct tm *tm)
{
    const int threshold = CONFIG_TELEGRAM_TEMP_THRESHOLD_C;
    const unsigned long heap = (unsigned long) esp_get_free_heap_size();
    const unsigned long uptime = (unsigned long) (esp_timer_get_time() / 1000000LL);
    char when[40] = "unsynced";
    if (tm != NULL) {
        strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", tm);
   }
    const float shown = have_temp ? temp : 0.0f;

    switch (kind) {
        case ALERT_STARTUP:
            snprintf(text, size,
                     "ESP32 NTRIP Duo started: CPU %.1f C (threshold %d C), heap %lu B free, uptime %lu s, %s MSK",
                     shown, threshold, heap, uptime, when);
            break;
        case ALERT_RISE:
            snprintf(text, size,
                     "CPU TEMP HIGH: %.1f C > %d C, heap %lu B free, uptime %lu s, %s MSK",
                     shown, threshold, heap, uptime, when);
            break;
        case ALERT_FALL:
            snprintf(text, size,
                     "CPU TEMP NORMAL: %.1f C <= %d C, heap %lu B free, uptime %lu s, %s MSK",
                     shown, threshold, heap, uptime, when);
            break;
        case ALERT_HOURLY:
        default:
            snprintf(text, size,
                     "CPU TEMP HIGH (hourly): %.1f C > %d C, heap %lu B free, uptime %lu s, %s MSK",
                     shown, threshold, heap, uptime, when);
            break;
    }
}

static int telegram_hour_key(const struct tm *tm)
{
    return (tm->tm_year + 1900) * 100000 + (tm->tm_yday + 1) * 100 + tm->tm_hour;
}

static void telegram_alert_task(void *ctx)
{
    (void) ctx;
    const float threshold = (float) CONFIG_TELEGRAM_TEMP_THRESHOLD_C;
    const int64_t poll_us = (int64_t) CONFIG_TELEGRAM_TEMP_POLL_SEC * 1000000LL;

    bool above = false;
    bool have_temp = false;
    float last_temp = 0.0f;

#ifdef CONFIG_TELEGRAM_STARTUP_MESSAGE
    bool startup_pending = true;
#else
    bool startup_pending = false;
#endif
    bool rise_pending = false;
    bool fall_pending = false;
    bool hourly_pending = false;

    int64_t next_poll_us = 0;
    int64_t next_send_us = 0;
    int last_hour_key = -1;
    bool warned_waiting_time = false;
    bool warned_waiting_temp = false;

    while (true) {
        int64_t now_us = esp_timer_get_time();

        /* Poll the temperature sensor. */
        if (now_us >= next_poll_us) {
            next_poll_us = now_us + poll_us;
            float temp = 0.0f;
            esp_err_t err = cpu_temp_read(&temp);
            if (err == ESP_OK) {
                last_temp = temp;
                have_temp = true;
                if (temp > threshold) {
                    if (!above) {
                        above = true;
                        fall_pending = false;
                        hourly_pending = false;
                        rise_pending = true;
                        last_hour_key = -1;
                        ESP_LOGW(TAG, "CPU temperature %.1f C is above %.0f C", temp, threshold);
                    }
                } else if (above) {
                    above = false;
                    rise_pending = false;
                    hourly_pending = false;
                    fall_pending = true;
                    ESP_LOGI(TAG, "CPU temperature %.1f C is back to normal (threshold %.0f C)", temp, threshold);
                }
            } else {
                ESP_LOGW(TAG, "CPU temperature read failed: %s", esp_err_to_name(err));
            }
        }

        /* Time and hourly schedule. */
        struct tm tm_now;
        bool have_tm = false;
        bool time_ok = telegram_time_valid();
        if (time_ok) {
            time_t now_epoch = time(NULL);
            if (localtime_r(&now_epoch, &tm_now) != NULL) {
                have_tm = true;
            }
            if (above) {
                int hour_key = have_tm ? telegram_hour_key(&tm_now) : -1;
                if (last_hour_key < 0) {
                    /* Just crossed above the threshold: next hourly alert at the next full hour. */
                    last_hour_key = hour_key;
                } else if (hour_key >= 0 && hour_key != last_hour_key) {
                    last_hour_key = hour_key;
                    hourly_pending = true;
                    ESP_LOGI(TAG, "Hourly temperature alert due");
                }
            }
            warned_waiting_time = false;
        } else if (!warned_waiting_time) {
            ESP_LOGI(TAG, "Waiting for SNTP time sync before sending Telegram messages");
            warned_waiting_time = true;
        }

        /* Send one pending message. */
        bool any_pending = startup_pending || rise_pending || fall_pending || hourly_pending;
        if (any_pending && time_ok && have_temp) {
            if (now_us >= next_send_us) {
                alert_kind_t kind = ALERT_STARTUP;
                if (startup_pending) {
                    kind = ALERT_STARTUP;
                } else if (rise_pending) {
                    kind = ALERT_RISE;
                } else if (fall_pending) {
                    kind = ALERT_FALL;
                } else {
                    kind = ALERT_HOURLY;
                }

                char text[320];
                telegram_build_text(text, sizeof(text), kind, last_temp, have_temp,
                                    have_tm ? &tm_now : NULL);
                if (telegram_send_message(text) == ESP_OK) {
                    ESP_LOGI(TAG, "Telegram message sent (kind=%d, CPU %.1f C)", (int) kind, last_temp);
                    switch (kind) {
                        case ALERT_STARTUP: startup_pending = false; break;
                        case ALERT_RISE: rise_pending = false; break;
                        case ALERT_FALL: fall_pending = false; break;
                        case ALERT_HOURLY: hourly_pending = false; break;
                    }
                    next_send_us = 0;
                } else {
                    ESP_LOGW(TAG, "Telegram message failed, retrying in %d s",
                             (int) (TELEGRAM_RETRY_INTERVAL_US / 1000000LL));
                    next_send_us = now_us + TELEGRAM_RETRY_INTERVAL_US;
                }
            }
        } else if (any_pending && time_ok && !have_temp && !warned_waiting_temp) {
            ESP_LOGW(TAG, "No temperature reading yet, Telegram messages postponed");
            warned_waiting_temp = true;
        }

        vTaskDelay(pdMS_TO_TICKS(TELEGRAM_LOOP_INTERVAL_MS));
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

    telegram_time_init();

    /* TLS handshake with the embedded CA chain needs extra stack. */
    BaseType_t created = xTaskCreate(telegram_alert_task, "telegram_alert", 12288, NULL, TASK_PRIORITY_STATS, NULL);
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Could not create telegram_alert task");
        return;
    }

    ESP_LOGI(TAG, "Alerts enabled: threshold %d C, poll %d s, hourly while above threshold",
             CONFIG_TELEGRAM_TEMP_THRESHOLD_C, CONFIG_TELEGRAM_TEMP_POLL_SEC);
}
