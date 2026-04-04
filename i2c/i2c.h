#pragma once
#include <stm32f0xx.h>
#include "../global.h"

ErrCode i2c_init(void);
ErrCode i2c_write16(uint8_t id, uint16_t addr, uint8_t *buf, uint16_t length);
ErrCode i2c_read16(uint8_t id, uint16_t addr, uint8_t *buf, uint8_t length);
