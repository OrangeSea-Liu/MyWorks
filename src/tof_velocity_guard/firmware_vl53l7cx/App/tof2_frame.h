#ifndef TOF2_FRAME_H
#define TOF2_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define TOF2_SYNC0 0xAAu
#define TOF2_SYNC1 0x55u
#define TOF2_VERSION 0x02u
#define TOF2_CHANNELS 4u

#ifndef TOF2_RES
#define TOF2_RES 4u
#endif

#define TOF2_ZONES_PER_CH (TOF2_RES * TOF2_RES)
#define TOF2_HEADER_BYTES 14u
#define TOF2_FALLBACK_BYTES 8u
#define TOF2_CRC_BYTES 2u
#define TOF2_FRAME_BYTES \
    (TOF2_HEADER_BYTES + TOF2_FALLBACK_BYTES + TOF2_CHANNELS * TOF2_ZONES_PER_CH * 2u + TOF2_CRC_BYTES)

#define TOF2_FLAG_PREFILTERED 0x01u
#define TOF2_FLAG_HAS_FALLBACK 0x02u

#define TOF2_ZONE_INVALID 0x0000u
#define TOF2_ZONE_CLEAR 0xFFFFu

#define TOF2_MAX_VALID_MM 3500u
#define TOF2_MAX_SIGMA_MM 25u

/*
 * Pre-filter raw VL53L7CX per-zone outputs into compact uint16_t TOF2 codes:
 *   - 0x0000: noisy / invalid status / high sigma
 *   - 0xFFFF: healthy sensor, no obstacle within range (clear)
 *   - 1..3500: confirmed obstacle distance in mm
 * Also computes a middle-row anti-glitch fallback distance (2nd-min / consistent pair)
 * for fail-safe operation when host IMU attitude is unavailable.
 */
uint16_t Tof2_PreFilterChannel(const int16_t *dist_mm, const uint8_t *status,
                               const uint16_t *sigma_mm, uint8_t res,
                               uint16_t *out_zones);

uint16_t Tof2_EncodeFrame(uint8_t *buffer, uint8_t res, uint8_t sensor_mask,
                          uint32_t seq, uint32_t t_ms,
                          const uint16_t fallback_mm[TOF2_CHANNELS],
                          const uint16_t zones_mm[TOF2_CHANNELS][TOF2_ZONES_PER_CH]);

#endif
