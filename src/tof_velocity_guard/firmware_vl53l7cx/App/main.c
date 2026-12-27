#include "board.h"
#include "tof2_frame.h"
#include "vl53l7cx_api.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifndef TOF2_FREQ_HZ
#define TOF2_FREQ_HZ 30u
#endif

#define CHANNEL_TIMEOUT_MS 120u
#define RECOVERY_INTERVAL_MS 1500u
#define FRAME_PERIOD_MS (1000u / TOF2_FREQ_HZ)

/* Assigned 8-bit I2C write addresses (7-bit: 0x30, 0x31, 0x32, 0x33) */
static const uint16_t kChannelAddr8[CHANNEL_COUNT] = {
    0x60u, 0x62u, 0x64u, 0x66u
};

/*
 * Static allocation keeps RAM usage deterministic (~12.5 KB / 20 KB on STM32F103CBT6):
 * 4 x VL53L7CX_Configuration (~2.3 KB each) + 1 shared VL53L7CX_ResultsData (~0.33 KB).
 */
static VL53L7CX_Configuration devs[CHANNEL_COUNT];
static VL53L7CX_ResultsData shared_results;

static bool channel_online[CHANNEL_COUNT];
static uint32_t channel_last_ok_ms[CHANNEL_COUNT];
static uint32_t channel_last_retry_ms[CHANNEL_COUNT];

static uint16_t cached_fallback[CHANNEL_COUNT];
static uint16_t cached_zones[CHANNEL_COUNT][TOF2_ZONES_PER_CH];
static uint8_t tx_buffer[TOF2_FRAME_BYTES];

static void ClearChannelData(uint8_t ch)
{
    uint16_t z;
    cached_fallback[ch] = TOF2_ZONE_INVALID;
    for (z = 0u; z < TOF2_ZONES_PER_CH; ++z) {
        cached_zones[ch][z] = TOF2_ZONE_INVALID;
    }
}

/*
 * Initialize one channel whose LPn is HIGH while all uninitialized channels have LPn LOW.
 * Note: During runtime recovery of one channel, already-online channels have unique addresses
 * (0x60..0x66) so enabling the recovered channel on default 0x52 does not collide with them!
 */
static bool InitChannel(uint8_t ch)
{
    uint8_t is_alive = 0u;
    uint8_t status;
    uint8_t resolution_code = (TOF2_RES == 8u) ? VL53L7CX_RESOLUTION_8X8
                                               : VL53L7CX_RESOLUTION_4X4;

    Board_SetSensorEnabled(ch, false);
    Board_DelayMs(10u);
    Board_SetSensorEnabled(ch, true);
    Board_DelayMs(15u);

    memset(&devs[ch], 0, sizeof(devs[ch]));
    devs[ch].platform.address = VL53L7CX_DEFAULT_I2C_ADDRESS;
    devs[ch].platform.channel = ch;

    status = vl53l7cx_is_alive(&devs[ch], &is_alive);
    if (status != VL53L7CX_STATUS_OK || is_alive == 0u) {
        Board_SetSensorEnabled(ch, false);
        channel_online[ch] = false;
        ClearChannelData(ch);
        return false;
    }

    /* Reassign unique I2C address before uploading the 84 KB firmware */
    status = vl53l7cx_set_i2c_address(&devs[ch], kChannelAddr8[ch]);
    if (status != VL53L7CX_STATUS_OK) {
        Board_SetSensorEnabled(ch, false);
        channel_online[ch] = false;
        ClearChannelData(ch);
        return false;
    }

    /* Stream ST VL53L7CX_FIRMWARE (~84 KB) from Flash over 400 kHz I2C (~2.1 s) */
    status = vl53l7cx_init(&devs[ch]);
    if (status != VL53L7CX_STATUS_OK) {
        Board_SetSensorEnabled(ch, false);
        channel_online[ch] = false;
        ClearChannelData(ch);
        return false;
    }

    status |= vl53l7cx_set_resolution(&devs[ch], resolution_code);
    status |= vl53l7cx_set_ranging_frequency_hz(&devs[ch], (uint8_t)TOF2_FREQ_HZ);
    status |= vl53l7cx_set_target_order(&devs[ch], VL53L7CX_TARGET_ORDER_CLOSEST);
    status |= vl53l7cx_set_ranging_mode(&devs[ch], VL53L7CX_RANGING_MODE_CONTINUOUS);
    status |= vl53l7cx_start_ranging(&devs[ch]);
    if (status != VL53L7CX_STATUS_OK) {
        Board_SetSensorEnabled(ch, false);
        channel_online[ch] = false;
        ClearChannelData(ch);
        return false;
    }

    channel_online[ch] = true;
    channel_last_ok_ms[ch] = Board_Millis();
    return true;
}

static void BootAllChannels(void)
{
    uint8_t ch;
    /* Isolate all 4 sensors first */
    for (ch = 0u; ch < CHANNEL_COUNT; ++ch) {
        Board_SetSensorEnabled(ch, false);
        channel_online[ch] = false;
        ClearChannelData(ch);
    }
    Board_DelayMs(20u);

    /* Bring up channels sequentially: each takes unique address 0x60..0x66 */
    for (ch = 0u; ch < CHANNEL_COUNT; ++ch) {
        (void)InitChannel(ch);
        channel_last_retry_ms[ch] = Board_Millis();
    }
}

static uint8_t BuildOnlineMask(void)
{
    uint8_t mask = 0u;
    uint8_t ch;
    for (ch = 0u; ch < CHANNEL_COUNT; ++ch) {
        if (channel_online[ch]) {
            mask |= (uint8_t)(1u << ch);
        }
    }
    return mask;
}

int main(void)
{
    uint32_t seq = 0u;
    uint32_t last_tx_ms;

    Board_Init();
    BootAllChannels();
    Board_ArmSensorInterrupts(BuildOnlineMask());
    last_tx_ms = Board_Millis();

    for (;;) {
        uint8_t ch;
        uint32_t now = Board_Millis();
        uint8_t irq_mask = Board_TakeSensorInterrupts();
        uint8_t updated_mask = 0u;

        for (ch = 0u; ch < CHANNEL_COUNT; ++ch) {
            if (!channel_online[ch]) {
                if ((uint32_t)(now - channel_last_retry_ms[ch]) >= RECOVERY_INTERVAL_MS) {
                    channel_last_retry_ms[ch] = now;
                    if (InitChannel(ch)) {
                        Board_ArmSensorInterrupts(BuildOnlineMask());
                    }
                }
                continue;
            }

            uint8_t ready = 0u;
            uint8_t st = vl53l7cx_check_data_ready(&devs[ch], &ready);
            if (st != VL53L7CX_STATUS_OK) {
                channel_online[ch] = false;
                ClearChannelData(ch);
                Board_SetSensorEnabled(ch, false);
                channel_last_retry_ms[ch] = now;
                continue;
            }

            if (ready != 0u || ((irq_mask & (uint8_t)(1u << ch)) != 0u && ready != 0u)) {
                st = vl53l7cx_get_ranging_data(&devs[ch], &shared_results);
                if (st == VL53L7CX_STATUS_OK) {
                    cached_fallback[ch] = Tof2_PreFilterChannel(
                        shared_results.distance_mm,
                        shared_results.target_status,
                        shared_results.range_sigma_mm,
                        (uint8_t)TOF2_RES,
                        cached_zones[ch]);
                    channel_last_ok_ms[ch] = now;
                    updated_mask |= (uint8_t)(1u << ch);
                } else {
                    channel_online[ch] = false;
                    ClearChannelData(ch);
                    Board_SetSensorEnabled(ch, false);
                    channel_last_retry_ms[ch] = now;
                }
            } else if ((uint32_t)(now - channel_last_ok_ms[ch]) >= CHANNEL_TIMEOUT_MS) {
                /* Channel stopped producing frames -> mark offline so host triggers fail-safe stop */
                channel_online[ch] = false;
                ClearChannelData(ch);
                Board_SetSensorEnabled(ch, false);
                channel_last_retry_ms[ch] = now;
            }
        }

        now = Board_Millis();
        if (updated_mask != 0u && (uint32_t)(now - last_tx_ms) >= (FRAME_PERIOD_MS / 2u)) {
            uint16_t len = Tof2_EncodeFrame(
                tx_buffer, (uint8_t)TOF2_RES, BuildOnlineMask(),
                ++seq, now, cached_fallback, cached_zones);
            if (Board_QueueUart(tx_buffer, len)) {
                last_tx_ms = now;
            }
        } else if ((uint32_t)(now - last_tx_ms) >= FRAME_PERIOD_MS) {
            /* Keep heartbeat frames flowing even if all channels are offline so host sees mask=0 */
            uint16_t len = Tof2_EncodeFrame(
                tx_buffer, (uint8_t)TOF2_RES, BuildOnlineMask(),
                ++seq, now, cached_fallback, cached_zones);
            if (Board_QueueUart(tx_buffer, len)) {
                last_tx_ms = now;
            }
        } else {
            Board_Idle();
        }
    }
}
