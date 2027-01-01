/*
 * Per-constellation satellite counts.
 *
 * Displayed counts are satellites in view on any tracked frequency, taken
 * from NMEA GSV sentences ($GPGSV/$GLGSV/$GBGSV/$GAGSV). Multi-frequency
 * receivers such as the UM980 emit several GSV groups per constellation,
 * one per signal ID, and each group's "satellites in view" field is only for
 * that frequency. Every PRN from the GSV satellite blocks is therefore
 * added to a per-constellation set and deduplicated across messages and
 * frequencies. PRNs not seen for GSV_STALE_US are dropped.
 *
 * GSA sentences ($GNGSA with NMEA 4.11 System ID, or legacy talker-specific
 * $GPGSA/$GAGSA/$BDGSA/$GBGSA) list satellites used in the fix and are kept
 * only as a fallback when no fresh GSV is available.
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
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "gnss_stats.h"

/* GSV is emitted once per second; drop PRNs that have not been seen for this long. */
#define GSV_STALE_US (5LL * 1000000LL)
#define PRN_INDEX_MAX 92
#define GSV_MAX_FIELDS 24

static portMUX_TYPE gnss_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static gnss_sat_counts_t gsa_counts = {0};

/* Last time each PRN was reported by a GSV sentence, per constellation
 * (0=GPS, 1=GLO, 2=BDS, 3=GAL). Indexed by the receiver's PRN/slot number. */
static int64_t prn_last_seen[4][PRN_INDEX_MAX + 1];
static int64_t gsv_last_time[4];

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
        case 0: gsa_counts.gps = (uint8_t) sat_count; break;
        case 1: gsa_counts.glo = (uint8_t) sat_count; break;
        case 2: gsa_counts.bds = (uint8_t) sat_count; break;
        case 3: gsa_counts.gal = (uint8_t) sat_count; break;
        default: break;
    }
    portEXIT_CRITICAL(&gnss_stats_mux);
}

/* Only the four displayed constellations are counted. SBAS and QZSS PRNs
 * are excluded: they are separate augmentations, not part of GPS/GLO/BDS/GAL. */
static bool prn_valid_for_system(int system, int prn) {
    switch (system) {
        case 0: return prn >= 1 && prn <= 32;                                  // GPS
        case 1: return (prn >= 1 && prn <= 32) || (prn >= 65 && prn <= 92);    // GLO
        case 2: return prn >= 1 && prn <= 64;                                  // BDS
        case 3: return prn >= 1 && prn <= 36;                                  // GAL
        default: return false;
    }
}

static void process_gsv(const char *line, const char *star) {
    /* $--GSV,<total messages>,<message number>,<satellites in view>,
     *        <PRN>,<elevation>,<azimuth>,<C/N0>,...[,<signal ID>]
     * Field 0 is the sentence tag, satellite blocks start at field 4. */
    int system = system_from_talker(line[1], line[2]);
    if (system < 0) return;

    const char *field[GSV_MAX_FIELDS];
    int field_len[GSV_MAX_FIELDS];
    int field_count = split_fields(line, star, field, field_len, GSV_MAX_FIELDS);
    if (field_count < 4) return;

    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&gnss_stats_mux);
    for (int i = 4; i + 3 < field_count; i += 4) {
        uint8_t prn = 0;
        if (!parse_u8_field(field[i], field_len[i], &prn)) continue;
        if (!prn_valid_for_system(system, prn)) continue;
        prn_last_seen[system][prn] = now_us;
    }
    gsv_last_time[system] = now_us;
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

    if (line[3] == 'G' && line[4] == 'S' && line[5] == 'A') {
        process_gsa(line, star);
    } else if (line[3] == 'G' && line[4] == 'S' && line[5] == 'V') {
        process_gsv(line, star);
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
    *out = gsa_counts;
    for (int system = 0; system < 4; system++) {
        if (gsv_last_time[system] == 0 ||
            (now_us - gsv_last_time[system]) > GSV_STALE_US) {
            continue;
        }

        int count = 0;
        for (int prn = 1; prn <= PRN_INDEX_MAX; prn++) {
            int64_t seen = prn_last_seen[system][prn];
            if (seen != 0 && (now_us - seen) <= GSV_STALE_US &&
                prn_valid_for_system(system, prn)) {
                count++;
            }
        }
        switch (system) {
            case 0: out->gps = (uint8_t) count; break;
            case 1: out->glo = (uint8_t) count; break;
            case 2: out->bds = (uint8_t) count; break;
            case 3: out->gal = (uint8_t) count; break;
            default: break;
        }
    }
    portEXIT_CRITICAL(&gnss_stats_mux);
}
