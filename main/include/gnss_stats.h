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

/* Parse a single NMEA sentence and update the per-constellation state.
 * GSV ($GPGSV/$GLGSV/$GBGSV/$GAGSV) supplies unique satellites in view across
 * all frequencies; GSA ($GNGSA/$GPGSA/...) is kept as a fallback when GSV is
 * not available. Other sentences are ignored. */
void gnss_stats_process_line(const char *line);

/* Feed raw UART bytes from the GNSS receiver. NMEA sentences are extracted
 * from the stream (which also carries binary RTCM frames) and update the
 * per-constellation satellite counts. */
void gnss_stats_process_bytes(const uint8_t *data, size_t len);

/* Copy the latest per-constellation satellite counts: unique PRNs in view
 * across all frequencies from GSV, or GSA fallback if GSV is stale. */
void gnss_stats_get(gnss_sat_counts_t *out);

#endif //ESP32_XBEE_GNSS_STATS_H
