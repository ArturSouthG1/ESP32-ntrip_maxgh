/*
 * Per-constellation satellite counts parsed from the RTCM 3 MSM stream
 * output by the GNSS receiver.
 *
 * Every MSM message (GPS 1071-1077, GLONASS 1081-1087, Galileo 1091-1097,
 * BeiDou 1121-1127) carries a 64-bit satellite mask in its header at bit
 * offset 73 of the RTCM payload. The number of set bits in that mask is the
 * number of satellites of the constellation in the epoch. Frames are
 * validated with CRC-24Q before use.
 *
 * NMEA GSA is not used: the receiver's own GSA sentences do not reflect the
 * RTCM MSM satellite set reliably.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "gnss_stats.h"

#define RTCM_PREAMBLE 0xD3
#define RTCM_MAX_PAYLOAD 1023
/* preamble (1) + 6 reserved bits / 10 length bits (2) + payload + CRC (3) */
#define RTCM_BUF_SIZE (1 + 2 + RTCM_MAX_PAYLOAD + 3)
/* MSM header: 73 bits before the satellite mask, satellite mask is 64 bits */
#define MSM_SAT_MASK_BITPOS 73
#define MSM_SAT_MASK_BITS 64
#define MSM_HEADER_MIN_BITS (MSM_SAT_MASK_BITPOS + MSM_SAT_MASK_BITS)

static portMUX_TYPE gnss_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static gnss_sat_counts_t sat_counts = {0};

/* RTCM frame assembler; only touched from the UART task. */
static uint8_t rtcm_buf[RTCM_BUF_SIZE];
static size_t rtcm_len = 0;

static uint32_t crc24q(const uint8_t *data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t) data[i] << 16;
        for (int bit = 0; bit < 8; bit++) {
            crc <<= 1;
            if (crc & 0x1000000u) crc ^= 0x1864CFBu;
        }
    }
    return crc & 0xFFFFFFu;
}

static uint32_t get_bits(const uint8_t *buf, size_t bitpos, int nbits) {
    uint32_t value = 0;
    for (int i = 0; i < nbits; i++) {
        size_t b = bitpos + (size_t) i;
        value = (value << 1) | ((buf[b >> 3] >> (7 - (b & 7))) & 1u);
    }
    return value;
}

static int popcount32(uint32_t v) {
    int n = 0;
    while (v != 0) {
        v &= v - 1;
        n++;
    }
    return n;
}

static void msm_process(const uint8_t *payload, size_t payload_len) {
    if (payload_len < 2) return;

    unsigned msg_type = ((unsigned) payload[0] << 4) | (payload[1] >> 4);
    if (msg_type < 1071 || msg_type > 1137) return;
    /* The payload must cover the MSM header up to the satellite mask. */
    if (payload_len * 8 < MSM_HEADER_MIN_BITS) return;

    uint32_t hi = get_bits(payload, MSM_SAT_MASK_BITPOS, 32);
    uint32_t lo = get_bits(payload, MSM_SAT_MASK_BITPOS + 32, 32);
    int nsat = popcount32(hi) + popcount32(lo);
    if (nsat > 255) nsat = 255;

    int system;
    switch (msg_type / 10) {
        case 107: system = 0; break; // GPS
        case 108: system = 1; break; // GLONASS
        case 109: system = 3; break; // Galileo
        case 112: system = 2; break; // BeiDou
        default: return;             // SBAS (110), QZSS (111), NavIC (113)
    }

    portENTER_CRITICAL(&gnss_stats_mux);
    switch (system) {
        case 0: sat_counts.gps = (uint8_t) nsat; break;
        case 1: sat_counts.glo = (uint8_t) nsat; break;
        case 2: sat_counts.bds = (uint8_t) nsat; break;
        case 3: sat_counts.gal = (uint8_t) nsat; break;
        default: break;
    }
    portEXIT_CRITICAL(&gnss_stats_mux);
}

static void rtcm_drop(size_t count) {
    if (count >= rtcm_len) {
        rtcm_len = 0;
        return;
    }
    memmove(rtcm_buf, rtcm_buf + count, rtcm_len - count);
    rtcm_len -= count;
}

/* Consume as many complete/valid frames from rtcm_buf as possible. */
static void rtcm_try_parse(void) {
    while (rtcm_len > 0) {
        /* Resynchronise on the next 0xD3 preamble. */
        if (rtcm_buf[0] != RTCM_PREAMBLE) {
            size_t skip = 1;
            while (skip < rtcm_len && rtcm_buf[skip] != RTCM_PREAMBLE) skip++;
            rtcm_drop(skip);
            continue;
        }

        /* Need preamble + 2 header bytes to know the payload length. */
        if (rtcm_len < 3) return;

        /* Six reserved bits after the preamble must be zero. */
        if ((rtcm_buf[1] & 0xFC) != 0) {
            rtcm_drop(1);
            continue;
        }

        size_t payload_len = (((size_t) rtcm_buf[1] & 0x03) << 8) | rtcm_buf[2];
        if (payload_len == 0) {
            rtcm_drop(1);
            continue;
        }

        size_t total = 1 + 2 + payload_len + 3;
        if (total > sizeof(rtcm_buf)) {
            rtcm_drop(1);
            continue;
        }
        if (rtcm_len < total) return; /* wait for more bytes */

        const uint8_t *payload = rtcm_buf + 3;
        uint32_t expected_crc = crc24q(rtcm_buf + 1, 2 + payload_len);
        uint32_t received_crc = ((uint32_t) payload[payload_len] << 16) |
                                ((uint32_t) payload[payload_len + 1] << 8) |
                                (uint32_t) payload[payload_len + 2];
        if (expected_crc == received_crc) {
            msm_process(payload, payload_len);
            rtcm_drop(total);
        } else {
            /* False preamble: rescan starting from the next byte. */
            rtcm_drop(1);
        }
    }
}

void gnss_stats_process_bytes(const uint8_t *data, size_t len) {
    if (data == NULL) return;

    for (size_t i = 0; i < len; i++) {
        if (rtcm_len >= sizeof(rtcm_buf)) {
            /* Cannot happen after rtcm_try_parse(), but never overflow. */
            rtcm_drop(1);
        }
        rtcm_buf[rtcm_len++] = data[i];
        rtcm_try_parse();
    }
}

void gnss_stats_get(gnss_sat_counts_t *out) {
    if (out == NULL) return;
    portENTER_CRITICAL(&gnss_stats_mux);
    *out = sat_counts;
    portEXIT_CRITICAL(&gnss_stats_mux);
}
