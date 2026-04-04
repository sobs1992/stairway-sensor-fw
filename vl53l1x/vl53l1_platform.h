/**
 *
 * Copyright (c) 2023 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#pragma once

#include "vl53l1_types.h"
#include "../i2c/i2c.h"
#include "../global.h"
#include "../supertimer/supertimer.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t id;
} VL53L1X_Dev;

ErrCode VL53L1_WaitBoot(VL53L1X_Dev *dev);

/** @brief VL53L1_WrByte() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrByte(VL53L1X_Dev *dev, uint16_t index, uint8_t data);
/** @brief VL53L1_WrWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrWord(VL53L1X_Dev *dev, uint16_t index, uint16_t data);
/** @brief VL53L1_WrDWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WrDWord(VL53L1X_Dev *dev, uint16_t index, uint32_t data);
/** @brief VL53L1_RdByte() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdByte(VL53L1X_Dev *dev, uint16_t index, uint8_t *pdata);
/** @brief VL53L1_RdWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdWord(VL53L1X_Dev *dev, uint16_t index, uint16_t *pdata);
/** @brief VL53L1_RdDWord() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_RdDWord(VL53L1X_Dev *dev, uint16_t index, uint32_t *pdata);
/** @brief VL53L1_WaitMs() definition.\n
 * To be implemented by the developer
 */
int8_t VL53L1_WaitMs(VL53L1X_Dev *dev, int32_t wait_ms);

int8_t VL53L1_WriteMulti(VL53L1X_Dev *dev, uint16_t index, uint8_t *pdata, uint32_t count);

int8_t VL53L1_ReadMulti(VL53L1X_Dev *dev, uint16_t index, uint8_t *pdata, uint32_t count);

#ifdef __cplusplus
}
#endif
