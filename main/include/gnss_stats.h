#ifndef ESP32_XBEE_GNSS_STATS_H
#define ESP32_XBEE_GNSS_STATS_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t gps;
    uint8_t glo;
    uint8_t bds;
    uint8_t gal;
} gnss_sat_counts_t;

/* Feed raw UART bytes from the GNSS receiver. RTCM 3 MSM messages
 * (107x/108x/109x/112x) are detected and the set bits of their 64-bit
 * satellite mask update the per-constellation satellite counts. Text
 * (NMEA) and non-MSM RTCM messages are ignored. */
void gnss_stats_process_bytes(const uint8_t *data, size_t len);

/* Copy the latest per-constellation satellite counts. */
void gnss_stats_get(gnss_sat_counts_t *out);

#endif //ESP32_XBEE_GNSS_STATS_H
