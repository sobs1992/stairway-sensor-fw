#pragma once

#include <stm32f0xx.h>
#include "../global.h"

#define SETTINGS_BASE_ADDR 0x08003C00
#define SETTINGS_MEM_SIZE  1024

// size is a number of 16-bit words
ErrCode settings_write(uint16_t *buf, uint16_t size);
ErrCode settings_read(uint16_t *buf, uint16_t size);