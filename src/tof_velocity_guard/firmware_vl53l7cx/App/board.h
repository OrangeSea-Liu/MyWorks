#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

#define CHANNEL_COUNT 4u

void Board_Init(void);
uint32_t Board_Millis(void);
void Board_DelayMs(uint32_t milliseconds);
void Board_Idle(void);

/* Controls VL53L7CX LPn pins (PB12..PB15 open-drain: false=LOW disables I2C, true=Hi-Z enables). */
void Board_SetSensorEnabled(uint8_t channel, bool enabled);
void Board_ArmSensorInterrupts(uint8_t channel_mask);
uint8_t Board_TakeSensorInterrupts(void);

/* 16-bit big-endian register I2C1 transfers (400 kHz) required by VL53L7CX ULD. */
bool Board_I2cWrite16(uint8_t address7, uint16_t reg16, const uint8_t *data,
                      uint32_t count);
bool Board_I2cRead16(uint8_t address7, uint16_t reg16, uint8_t *data,
                     uint32_t count);

bool Board_QueueUart(const uint8_t *data, uint16_t count);

#endif
