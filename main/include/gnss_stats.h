#ifndef ESP32_XBEE_GNSS_STATS_H
#define ESP32_XBEE_GNSS_STATS_H

#include <stdint.h>

typedef struct {
    uint8_t gps;
    uint8_t glo;
    uint8_t bds;
    uint8_t gal;
} gnss_sat_counts_t;

/* Parse a single NMEA GSA sentence (e.g. $GNGSA,...) and update the
 * per-constellation counts of satellites used in the fix.
 * Lines that are not valid GSA sentences are ignored. */
void gnss_stats_process_line(const char *line);

/* Copy the latest per-constellation satellite counts. */
void gnss_stats_get(gnss_sat_counts_t *out);

#endif //ESP32_XBEE_GNSS_STATS_H
