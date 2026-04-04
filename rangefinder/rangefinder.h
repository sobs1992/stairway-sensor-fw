#pragma once

#include "../global.h"
//#include "api/gpio_api.h"
#include "../vl53l1x/VL53L1X_api.h"

typedef struct {
    VL53L1X_Dev vl53l1x;
    bool first_measure;
} Rangefinder_Handler;

ErrCode rangefinder_init(uint8_t i2c_id, Rangefinder_Handler *h);
ErrCode rangefinder_deinit(Rangefinder_Handler *h);
ErrCode rangefinder_start(Rangefinder_Handler *h, bool state);
ErrCode rangefinder_measure(Rangefinder_Handler *h, uint32_t *dist, uint32_t *signal, bool *error);