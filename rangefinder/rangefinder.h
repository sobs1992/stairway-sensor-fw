#pragma once

#include "../global.h"
//#include "api/gpio_api.h"
#include "../vl53l1x/VL53L1X_api.h"

#define RANGEFINDER_SPAD_GRID 16 /* the SPAD array is 16x16 */
#define RANGEFINDER_ROI_MIN   4  /* smallest ROI side accepted by the sensor */
#define RANGEFINDER_MAX_VALUE 4000

/* Region of interest: a w x h window of the SPAD array.
 * (cx, cy) is its centre in SPAD grid coordinates, 0..15, as in the ST SPAD map
 * (x grows to the right, y grows downwards). For even sizes the centre is
 * x0 + w / 2 and y0 + (h - 1) / 2, as in the ST examples. */
typedef struct {
    uint8_t w;
    uint8_t h;
    uint8_t cx;
    uint8_t cy;
} Rangefinder_Roi;

typedef struct {
    VL53L1X_Dev vl53l1x;
    bool first_measure;
    Rangefinder_Roi roi; /* applied by rangefinder_init() and rangefinder_set_roi() */
} Rangefinder_Handler;

void rangefinder_roi_normalize(Rangefinder_Roi *roi);
void rangefinder_roi_from_origin(Rangefinder_Roi *roi, uint8_t x0, uint8_t y0);

ErrCode rangefinder_init(uint8_t i2c_id, Rangefinder_Handler *h);
ErrCode rangefinder_deinit(Rangefinder_Handler *h);
ErrCode rangefinder_start(Rangefinder_Handler *h, bool state);
ErrCode rangefinder_measure(Rangefinder_Handler *h, uint32_t *dist, uint32_t *signal, bool *error);
ErrCode rangefinder_set_roi(Rangefinder_Handler *h, const Rangefinder_Roi *roi);
/* Like rangefinder_measure(), but moves the ROI centre to next_roi before the
 * sensor starts the following measurement, so every result belongs to the ROI
 * that was set before it. The ROI size must not change while ranging. */
ErrCode rangefinder_measure_and_move(Rangefinder_Handler *h, const Rangefinder_Roi *next_roi, uint32_t *dist,
                                     bool *error);