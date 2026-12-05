#define FILE_ID "RA01"

#include "rangefinder.h"
#include "../supertimer/supertimer.h"
#include <string.h>
#include <unistd.h>

#define TIMEOUT 200

/* SPAD number of the cell (x, y) of the 16x16 array, as in the ST SPAD map:
 * the top half (y = 0..7) counts up from 128 column by column, the bottom half
 * (y = 8..15) counts down from 127. The sensor takes the ROI centre as such a
 * number, so the default centre (8, 7) is SPAD 199. */
static uint8_t spad_number(uint8_t x, uint8_t y) {
    if (y < 8) {
        return 128 + 8 * x + y;
    }
    return 127 - 8 * x - (y - 8);
}

static uint8_t clamp_u8(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void rangefinder_roi_from_origin(Rangefinder_Roi *roi, uint8_t x0, uint8_t y0) {
    roi->cx = x0 + roi->w / 2;
    roi->cy = y0 + (roi->h - 1) / 2;
}

void rangefinder_roi_normalize(Rangefinder_Roi *roi) {
    /* An erased or never written setting gives 0 or 0xFF: both turn into the full array */
    if ((roi->w < RANGEFINDER_ROI_MIN) || (roi->w > RANGEFINDER_SPAD_GRID)) {
        roi->w = RANGEFINDER_SPAD_GRID;
    }
    if ((roi->h < RANGEFINDER_ROI_MIN) || (roi->h > RANGEFINDER_SPAD_GRID)) {
        roi->h = RANGEFINDER_SPAD_GRID;
    }
    /* Keep the whole window inside the array, otherwise ranging fails with error 13 */
    uint8_t x0 = clamp_u8((int32_t)roi->cx - roi->w / 2, 0, RANGEFINDER_SPAD_GRID - roi->w);
    uint8_t y0 = clamp_u8((int32_t)roi->cy - (roi->h - 1) / 2, 0, RANGEFINDER_SPAD_GRID - roi->h);
    rangefinder_roi_from_origin(roi, x0, y0);
}

static ErrCode apply_roi(Rangefinder_Handler *h) {
    ErrCode err = ERR_SUCCESS;
    rangefinder_roi_normalize(&h->roi);
    /* SetROI() also resets the centre to the optical centre, so the centre goes second */
    RETURN_IF_COND(VL53L1X_SetROI(&h->vl53l1x, h->roi.w, h->roi.h) != 0, ERR_FAIL);
    RETURN_IF_COND(VL53L1X_SetROICenter(&h->vl53l1x, spad_number(h->roi.cx, h->roi.cy)) != 0, ERR_FAIL);
    return err;
}

ErrCode rangefinder_init(uint8_t i2c_id, Rangefinder_Handler *h) {
    ErrCode err = ERR_SUCCESS;

    RETURN_IF_COND(h == NULL, ERR_PARAM_IS_NULL);
    h->vl53l1x.id = 0x29;
    if (i2c_id != 0x29) {
        RETURN_IF_COND(VL53L1X_SetI2CAddress(&h->vl53l1x, i2c_id) != 0, ERR_FAIL);
    }

    RETURN_IF_ERROR(VL53L1_WaitBoot(&h->vl53l1x));
    RETURN_IF_COND(VL53L1X_SensorInit(&h->vl53l1x) != 0, ERR_FAIL);
    RETURN_IF_COND(VL53L1X_SetDistanceMode(&h->vl53l1x, 2) != 0, ERR_FAIL); /* 1=short, 2=long */
    RETURN_IF_COND(VL53L1X_SetTimingBudgetInMs(&h->vl53l1x, 100) != 0, ERR_FAIL);
    RETURN_IF_COND(VL53L1X_SetInterMeasurementInMs(&h->vl53l1x, 100) != 0, ERR_FAIL);
    /* SensorInit() restores the default ROI: put ours back after every (re)initialisation */
    RETURN_IF_ERROR(apply_roi(h));

    return err;
}

ErrCode rangefinder_deinit(Rangefinder_Handler *h) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(h == NULL, ERR_PARAM_IS_NULL);

    memset(h, 0, sizeof(*h));

    return err;
}

ErrCode rangefinder_start(Rangefinder_Handler *h, bool state) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(h == NULL, ERR_PARAM_IS_NULL);

    if (state) {
        h->first_measure = true;
        RETURN_IF_COND(VL53L1X_StartRanging(&h->vl53l1x) != 0, ERR_FAIL);
    } else {
        RETURN_IF_COND(VL53L1X_StopRanging(&h->vl53l1x) != 0, ERR_FAIL);
    }

    return err;
}

ErrCode rangefinder_set_roi(Rangefinder_Handler *h, const Rangefinder_Roi *roi) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND((h == NULL) || (roi == NULL), ERR_PARAM_IS_NULL);

    h->roi = *roi;
    /* A new size only takes effect on a fresh start: stop, reprogram, start again */
    RETURN_IF_ERROR(rangefinder_start(h, false));
    RETURN_IF_ERROR(apply_roi(h));
    RETURN_IF_ERROR(rangefinder_start(h, true));

    return err;
}

static ErrCode measure(Rangefinder_Handler *h, const Rangefinder_Roi *next_roi, uint32_t *dist, uint32_t *signal,
                       bool *error) {
    ErrCode err = ERR_SUCCESS;
    VL53L1X_Result_t results = {0};
    RETURN_IF_COND(h == NULL, ERR_PARAM_IS_NULL);

    int8_t status = 0;
    do {
        uint16_t timeout = TIMEOUT;
        uint8_t data_ready = 0;
        while (data_ready == 0) {
            RETURN_IF_COND(VL53L1X_CheckForDataReady(&h->vl53l1x, &data_ready) != 0, ERR_FAIL);
            timeout--;
            if (!timeout) {
                return ERR_FAIL;
            }
            delay_ms(1);
        }
        if (h->first_measure) {
            /* very first measurement after start is invalid: drop it and wait for the next one */
            RETURN_IF_COND(VL53L1X_ClearInterrupt(&h->vl53l1x) != 0, ERR_FAIL);
            h->first_measure = false;
            continue;
        }
        status |= VL53L1X_GetResult(&h->vl53l1x, &results);
        if (next_roi) {
            /* The new centre must be written before the interrupt is cleared: clearing it lets
             * the sensor start the next measurement, which then already uses the new centre */
            h->roi = *next_roi;
            status |= VL53L1X_SetROICenter(&h->vl53l1x, spad_number(next_roi->cx, next_roi->cy));
        }
        status |= VL53L1X_ClearInterrupt(&h->vl53l1x);
        break;
    } while (1);
    RETURN_IF_COND(status != 0, ERR_FAIL);

    if (results.Status != 0) {
        if (error) {
            *error = true;
        }
        if (dist) {
            *dist = RANGEFINDER_MAX_VALUE;
        }
        if (signal) {
            *signal = 0;
        }
    } else {
        if (error) {
            *error = false;
        }
        if (dist) {
            *dist = results.Distance;
        }
        if (signal) {
            *signal = ((uint32_t)results.SigPerSPAD * results.NumSPADs) >> 15;
        }
    }

    return err;
}

ErrCode rangefinder_measure(Rangefinder_Handler *h, uint32_t *dist, uint32_t *signal, bool *error) {
    return measure(h, NULL, dist, signal, error);
}

ErrCode rangefinder_measure_and_move(Rangefinder_Handler *h, const Rangefinder_Roi *next_roi, uint32_t *dist,
                                     bool *error) {
    return measure(h, next_roi, dist, NULL, error);
}
