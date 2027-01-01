#ifndef ESP32_XBEE_TELEGRAM_ALERT_H
#define ESP32_XBEE_TELEGRAM_ALERT_H

/**
 * Start the CPU over-temperature Telegram alert task.
 * Does nothing when CONFIG_TELEGRAM_BOT_TOKEN is empty.
 */
void telegram_alert_init(void);

#endif // ESP32_XBEE_TELEGRAM_ALERT_H
