/*
 * Per-constellation satellite counts.
 *
 * GPS/BDS/GAL come from NMEA GSA sentences ($GNGSA with NMEA 4.11 System ID,
 * or legacy talker-specific $GPGSA/$GAGSA/$BDGSA).
 *
 * GLONASS: the UM980 in base configuration does not emit a GNGSA sentence
 * with System ID 2 even though it tracks GLONASS satellites. The count for
 * GLO is therefore taken from $GLGSV (satellites in view), enabled by the
 * "gpgsv com2 1" command. If no fresh GLGSV is available, a GSA System ID 2
 * count is used as a fallback.
 *
 * The receiver interleaves NMEA text with binary RTCM 3 frames, and RTCM
 * payload bytes can contain '\n' / '$'. gnss_stats_process_bytes() scans the
 * raw UART stream for '$', collects printable NMEA characters and validates
 * the checksum, ignoring binary data.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "gnss_stats.h"

/* GLGSV is emitted once per second; ignore it if it stops for this long. */
#define GLGSV_STALE_US (15LL * 1000000LL)

static portMUX_TYPE gnss_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static gnss_sat_counts_t sat_counts = {0};

static bool glo_gsv_valid = false;
static uint8_t glo_gsv_count = 0;
static int64_t glo_gsv_time_us = 0;

/* NMEA line assembler state; only touched from the UART task. */
static char nmea_line[256];
static size_t nmea_line_len = 0;
static bool nmea_collecting = false;

static int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool nmea_checksum_valid(const char *line, const char *star) {
    if (star == NULL || star < line + 1) return false;

    uint8_t checksum = 0;
    for (const char *p = line + 1; p < star; p++) {
        checksum ^= (uint8_t) *p;
    }

    int hi = hex_digit(star[1]);
    int lo = hex_digit(star[2]);
    if (hi < 0 || lo < 0) return false;

    return checksum == (uint8_t) ((hi << 4) | lo);
}

/* Split comma separated NMEA fields (without '$' and '*'). Returns field count. */
static int split_fields(const char *line, const char *star,
                        const char **field, int *field_len, int max_fields) {
    int field_count = 0;
    const char *p = line + 1;

    while (p <= star && field_count < max_fields) {
        const char *start = p;
        while (p < star && *p != ',') p++;
        field[field_count] = start;
        field_len[field_count] = (int) (p - start);
        field_count++;
        if (p < star && *p == ',') p++;
        else break;
    }
    return field_count;
}

/* Returns constellation index 0=GPS, 1=GLO, 2=BDS, 3=GAL, or -1 if unknown. */
static int system_from_id(const char *id) {
    if (id == NULL || *id == '\0') return -1;
    switch (*id) {
        case '1': return 0; // GPS
        case '2': return 1; // GLONASS
        case '3': return 3; // Galileo
        case '4': return 2; // BeiDou
        default:  return -1;
    }
}

static int system_from_talker(char t1, char t2) {
    if (t1 == 'G' && t2 == 'P') return 0;       // GPS
    if (t1 == 'G' && t2 == 'L') return 1;       // GLONASS
    if (t1 == 'G' && t2 == 'A') return 3;       // Galileo
    if (t1 == 'B' && t2 == 'D') return 2;       // BeiDou
    if (t1 == 'G' && t2 == 'B') return 2;       // BeiDou (legacy)
    return -1;
}

static bool field_is_sat_id(const char *s, int len) {
    if (len <= 0) return false;
    bool all_zero = true;
    for (int i = 0; i < len; i++) {
        char c = s[i];
        if (c < '0' || c > '9') return false;
        if (c != '0') all_zero = false;
    }
    return !all_zero; // ignore empty slots and "0"/"00" placeholders
}

static bool parse_u8_field(const char *s, int len, uint8_t *out) {
    if (len <= 0 || len > 3) return false;
    int value = 0;
    for (int i = 0; i < len; i++) {
        char c = s[i];
        if (c < '0' || c > '9') return false;
        value = value * 10 + (c - '0');
    }
    if (value > 255) return false;
    *out = (uint8_t) value;
    return true;
}

static void process_gsa(const char *line, const char *star) {
    /* Field indices (comma separated, field 0 is the sentence tag):
     * 1 mode (M/A), 2 fix type, 3..14 satellite IDs, 15..17 DOP,
     * 18 System ID (NMEA 4.11 $GNGSA only). */
    const char *field[20];
    int field_len[20];
    int field_count = split_fields(line, star, field, field_len, 20);
    if (field_count <= 14) return;

    /* Count non-empty satellite ID slots (fields 3..14). */
    int sat_count = 0;
    for (int i = 3; i <= 14 && i < field_count; i++) {
        if (field_is_sat_id(field[i], field_len[i])) sat_count++;
    }
    if (sat_count > 255) sat_count = 255;

    int system = -1;
    if (field_count > 18 && field_len[18] > 0) {
        char id[4] = {0};
        int n = field_len[18] < (int) sizeof(id) - 1 ? field_len[18] : (int) sizeof(id) - 1;
        memcpy(id, field[18], n);
        system = system_from_id(id);
    } else {
        system = system_from_talker(line[1], line[2]);
    }
    if (system < 0) return;

    portENTER_CRITICAL(&gnss_stats_mux);
    switch (system) {
        case 0: sat_counts.gps = (uint8_t) sat_count; break;
        case 1: sat_counts.glo = (uint8_t) sat_count; break;
        case 2: sat_counts.bds = (uint8_t) sat_count; break;
        case 3: sat_counts.gal = (uint8_t) sat_count; break;
        default: break;
    }
    portEXIT_CRITICAL(&gnss_stats_mux);
}

static void process_glgsv(const char *line, const char *star) {
    /* $GLGSV,<total messages>,<message number>,<satellites in view>,... */
    const char *field[8];
    int field_len[8];
    int field_count = split_fields(line, star, field, field_len, 8);
    if (field_count <= 3) return;

    uint8_t total = 0;
    if (!parse_u8_field(field[3], field_len[3], &total)) return;

    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&gnss_stats_mux);
    glo_gsv_count = total;
    glo_gsv_time_us = now_us;
    glo_gsv_valid = true;
    portEXIT_CRITICAL(&gnss_stats_mux);
}

void gnss_stats_process_line(const char *line) {
    if (line == NULL || line[0] != '$') return;
    /* Talker (2 chars) + sentence type (3 chars) + ',' */
    if (strlen(line) < 7) return;
    if (line[6] != ',') return;

    const char *star = strchr(line, '*');
    if (star == NULL) return;
    if (!nmea_checksum_valid(line, star)) return;

    if (line[3] == 'G' && line[4] == 'S' && (line[5] == 'A' || line[5] == 'V')) {
        ESP_LOGI("GNSS_RAW", "%s", line);
    }

    if (line[3] == 'G' && line[4] == 'S' && line[5] == 'A') {
        process_gsa(line, star);
    } else if (line[1] == 'G' && line[2] == 'L' &&
               line[3] == 'G' && line[4] == 'S' && line[5] == 'V') {
        process_glgsv(line, star);
    }
}

void gnss_stats_process_bytes(const uint8_t *data, size_t len) {
    if (data == NULL) return;

    for (size_t i = 0; i < len; i++) {
        uint8_t byte = data[i];

        /* Start a new sentence on every '$'; this resynchronises after any
         * binary RTCM bytes that precede the NMEA sentence. */
        if (byte == '$') {
            nmea_collecting = true;
            nmea_line_len = 0;
            nmea_line[nmea_line_len++] = '$';
            continue;
        }

        if (!nmea_collecting) continue;

        if (byte == '\r' || byte == '\n') {
            nmea_line[nmea_line_len] = '\0';
            gnss_stats_process_line(nmea_line);
            nmea_collecting = false;
            nmea_line_len = 0;
        } else if (byte >= 0x20 && byte <= 0x7E &&
                   nmea_line_len < sizeof(nmea_line) - 1) {
            nmea_line[nmea_line_len++] = (char) byte;
        } else {
            /* Non-printable byte: not an NMEA sentence (binary false start). */
            nmea_collecting = false;
            nmea_line_len = 0;
        }
    }
}

void gnss_stats_get(gnss_sat_counts_t *out) {
    if (out == NULL) return;
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&gnss_stats_mux);
    *out = sat_counts;
    if (glo_gsv_valid && (now_us - glo_gsv_time_us) <= GLGSV_STALE_US) {
        out->glo = glo_gsv_count;
    }
    portEXIT_CRITICAL(&gnss_stats_mux);
}
