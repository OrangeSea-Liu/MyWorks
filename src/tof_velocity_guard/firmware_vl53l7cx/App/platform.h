#ifndef VL53L7CX_PLATFORM_H_
#define VL53L7CX_PLATFORM_H_

#include <stdint.h>
#include <string.h>

/*
 * Trimmed VL53L7CX ULD configuration tailored for STM32F103CBT6 (128 KB Flash / 20 KB RAM):
 * Keep ONLY distance_mm, target_status, and range_sigma_mm (N=1 target/zone).
 * VL53L7CX_MAX_RESULTS_SIZE = 392 B < 1024 B -> keeps temp_buffer at minimal 1024 B.
 */
#define VL53L7CX_NB_TARGET_PER_ZONE 1U

#define VL53L7CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L7CX_DISABLE_NB_SPADS_ENABLED
#define VL53L7CX_DISABLE_NB_TARGET_DETECTED
#define VL53L7CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L7CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L7CX_DISABLE_MOTION_INDICATOR

typedef struct {
    uint16_t address; /* 8-bit I2C write address (default 0x52 -> 0x60/0x62/0x64/0x66) */
    uint8_t channel;  /* Board channel 0..3 (Front/Rear/Left/Right) */
} VL53L7CX_Platform;

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                        uint8_t *p_value);
uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                        uint8_t value);
uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                         uint8_t *p_values, uint32_t size);
uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                         uint8_t *p_values, uint32_t size);
void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs);

#endif
