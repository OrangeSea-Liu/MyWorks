#include "platform.h"
#include "board.h"

#define I2C_CHUNK_BYTES 1024u

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                        uint8_t *p_value)
{
    uint8_t addr7 = (uint8_t)(p_platform->address >> 1);
    return Board_I2cRead16(addr7, RegisterAdress, p_value, 1u) ? 0u : 255u;
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                        uint8_t value)
{
    uint8_t addr7 = (uint8_t)(p_platform->address >> 1);
    return Board_I2cWrite16(addr7, RegisterAdress, &value, 1u) ? 0u : 255u;
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                         uint8_t *p_values, uint32_t size)
{
    uint8_t addr7 = (uint8_t)(p_platform->address >> 1);
    uint32_t offset = 0u;

    while (offset < size) {
        uint32_t chunk = size - offset;
        if (chunk > I2C_CHUNK_BYTES) {
            chunk = I2C_CHUNK_BYTES;
        }
        if (!Board_I2cWrite16(addr7, (uint16_t)(RegisterAdress + offset),
                              p_values + offset, chunk)) {
            return 255u;
        }
        offset += chunk;
    }
    return 0u;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
                         uint8_t *p_values, uint32_t size)
{
    uint8_t addr7 = (uint8_t)(p_platform->address >> 1);
    uint32_t offset = 0u;

    while (offset < size) {
        uint32_t chunk = size - offset;
        if (chunk > I2C_CHUNK_BYTES) {
            chunk = I2C_CHUNK_BYTES;
        }
        if (!Board_I2cRead16(addr7, (uint16_t)(RegisterAdress + offset),
                             p_values + offset, chunk)) {
            return 255u;
        }
        offset += chunk;
    }
    return 0u;
}

void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    uint32_t i;
    for (i = 0u; i + 3u < size; i += 4u) {
        uint8_t b0 = buffer[i];
        uint8_t b1 = buffer[i + 1u];
        buffer[i] = buffer[i + 3u];
        buffer[i + 1u] = buffer[i + 2u];
        buffer[i + 2u] = b1;
        buffer[i + 3u] = b0;
    }
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs)
{
    (void)p_platform;
    Board_DelayMs(TimeMs);
    return 0u;
}
