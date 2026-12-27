#include "tof2_frame.h"

static uint16_t Crc16Ccitt(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0u; bit < 8u; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
        }
    }
    return crc;
}

static void WriteLe16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void WriteLe32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

uint16_t Tof2_PreFilterChannel(const int16_t *dist_mm, const uint8_t *status,
                               const uint16_t *sigma_mm, uint8_t res,
                               uint16_t *out_zones)
{
    const uint16_t n_zones = (uint16_t)res * (uint16_t)res;
    const uint8_t row_lo = (res == 4u) ? 1u : 2u;
    const uint8_t row_hi = (res == 4u) ? 2u : 5u;
    uint16_t mid_hits[32];
    uint8_t mid_count = 0u;
    bool any_healthy_zone = false;
    uint16_t i;

    for (i = 0u; i < n_zones; ++i) {
        uint8_t st = status[i];
        int16_t d = dist_mm[i];
        uint16_t sig = sigma_mm[i];
        uint16_t code = TOF2_ZONE_INVALID;

        if (st == 255u) {
            /* No target detected within sensor range -> healthy clear zone */
            code = TOF2_ZONE_CLEAR;
            any_healthy_zone = true;
        } else if ((st == 5u || st == 9u) && sig <= TOF2_MAX_SIGMA_MM && d > 0) {
            any_healthy_zone = true;
            if ((uint16_t)d > TOF2_MAX_VALID_MM) {
                code = TOF2_ZONE_CLEAR;
            } else {
                code = (uint16_t)d;
            }
        }
        out_zones[i] = code;

        if (code != TOF2_ZONE_INVALID && code != TOF2_ZONE_CLEAR) {
            uint8_t r = (uint8_t)(i / res);
            if (r >= row_lo && r <= row_hi && mid_count < 32u) {
                mid_hits[mid_count++] = code;
            }
        }
    }

    if (!any_healthy_zone) {
        return TOF2_ZONE_INVALID;
    }
    if (mid_count < 2u) {
        /* 0 hits or single isolated glitch cell -> clear */
        return TOF2_ZONE_CLEAR;
    }

    /* Simple insertion sort on middle-row hits (<=32 elements) */
    for (i = 1u; i < mid_count; ++i) {
        uint16_t key = mid_hits[i];
        int j = (int)i - 1;
        while (j >= 0 && mid_hits[j] > key) {
            mid_hits[j + 1] = mid_hits[j];
            --j;
        }
        mid_hits[j + 1] = key;
    }

    /* Return closest hit confirmed by a neighbor within 200 mm; else conservative 2nd-min */
    for (i = 0u; i + 1u < mid_count; ++i) {
        if ((uint16_t)(mid_hits[i + 1u] - mid_hits[i]) <= 200u) {
            return mid_hits[i];
        }
    }
    return mid_hits[1];
}

uint16_t Tof2_EncodeFrame(uint8_t *buffer, uint8_t res, uint8_t sensor_mask,
                          uint32_t seq, uint32_t t_ms,
                          const uint16_t fallback_mm[TOF2_CHANNELS],
                          const uint16_t zones_mm[TOF2_CHANNELS][TOF2_ZONES_PER_CH])
{
    const uint16_t n_zones = (uint16_t)res * (uint16_t)res;
    uint16_t offset = TOF2_HEADER_BYTES + TOF2_FALLBACK_BYTES;
    uint8_t ch;
    uint16_t z;
    uint16_t crc;

    buffer[0] = TOF2_SYNC0;
    buffer[1] = TOF2_SYNC1;
    buffer[2] = TOF2_VERSION;
    buffer[3] = res;
    buffer[4] = sensor_mask;
    buffer[5] = (uint8_t)(TOF2_FLAG_PREFILTERED | TOF2_FLAG_HAS_FALLBACK);
    WriteLe32(&buffer[6], seq);
    WriteLe32(&buffer[10], t_ms);

    for (ch = 0u; ch < TOF2_CHANNELS; ++ch) {
        WriteLe16(&buffer[14u + 2u * ch], fallback_mm[ch]);
    }

    for (ch = 0u; ch < TOF2_CHANNELS; ++ch) {
        for (z = 0u; z < n_zones; ++z) {
            WriteLe16(&buffer[offset], zones_mm[ch][z]);
            offset = (uint16_t)(offset + 2u);
        }
    }

    crc = Crc16Ccitt(buffer, offset);
    WriteLe16(&buffer[offset], crc);
    return (uint16_t)(offset + TOF2_CRC_BYTES);
}
