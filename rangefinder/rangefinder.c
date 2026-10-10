#define FILE_ID "RA01"

#include "rangefinder.h"
#include "../supertimer/supertimer.h"
#include <unistd.h>

#define TIMEOUT 200

#define MAX_VALUE 4000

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

ErrCode rangefinder_measure(Rangefinder_Handler *h, uint32_t *dist, uint32_t *signal, bool *error) {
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
        status |= VL53L1X_ClearInterrupt(&h->vl53l1x);
        break;
    } while (1);
    RETURN_IF_COND(status != 0, ERR_FAIL);

    if (results.Status != 0) {
        if (error) {
            *error = true;
        }
        if (dist) {
            *dist = MAX_VALUE;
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