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

#define FILE_ID "VL01"

#include <stdio.h>
#include <unistd.h>

#include "vl53l1_platform.h"
#include "VL53L1X_api.h"

#define HTONS(x) (((x) << 8) | (((x) >> 8) & 0xFF))
#define NTOHS(x) HTONS(x)

#define HTONL(x)                                                                                                       \
    (((x) << 24 & 0xFF000000UL) | ((x) << 8 & 0x00FF0000UL) | ((x) >> 8 & 0x0000FF00UL) | ((x) >> 24 & 0x000000FFUL))
#define NTOHL(x) HTONL(x)

#define WAIT_BOOT_TIMEOUT 50

ErrCode VL53L1_WaitBoot(VL53L1X_Dev *dev) {
    ErrCode err = ERR_SUCCESS;
    uint8_t sensor_state = 0;
    uint16_t timeout = WAIT_BOOT_TIMEOUT;
    RETURN_IF_COND(dev == NULL, ERR_PARAM_IS_NULL);
    while (sensor_state == 0) {
        VL53L1X_BootState(dev, &sensor_state);
        timeout--;
        if (!timeout) {
            return ERR_FAIL;
        }
        VL53L1_WaitMs(dev, 1);
    }
    printf("VL53L1X Chip booted\n");
    return err;
}

int8_t VL53L1_WriteMulti(VL53L1X_Dev *dev, uint16_t RegisterAddress, uint8_t *pdata, uint32_t count) {
    ErrCode err = ERR_SUCCESS;
    TO_EXIT_IF_COND(dev == NULL, ERR_PARAM_IS_NULL);
    err = i2c_write16(dev->id, RegisterAddress, pdata, count);
EXIT:
    if (err != ERR_SUCCESS) {
        return -1;
    }
    return 0;
}

int8_t VL53L1_ReadMulti(VL53L1X_Dev *dev, uint16_t RegisterAddress, uint8_t *pdata, uint32_t count) {
    ErrCode err = ERR_SUCCESS;
    TO_EXIT_IF_COND(dev == NULL, ERR_PARAM_IS_NULL);
    err = i2c_read16(dev->id, RegisterAddress, pdata, count);
EXIT:
    if (err != ERR_SUCCESS) {
        return -1;
    }
    return 0;
}

int8_t VL53L1_RdWord(VL53L1X_Dev *dev, uint16_t index, uint16_t *data) {
    int8_t Status = 0;
    uint16_t my_data;

    Status = VL53L1_ReadMulti(dev, index, (uint8_t *)&my_data, 2);
    my_data = NTOHS(my_data);
    *data = my_data;
    return Status;
}

int8_t VL53L1_RdDWord(VL53L1X_Dev *dev, uint16_t index, uint32_t *data) {
    int8_t Status = 0;
    uint32_t my_data;

    Status = VL53L1_ReadMulti(dev, index, (uint8_t *)&my_data, 4);
    my_data = NTOHL(my_data);
    *data = my_data;
    return Status;
}

int8_t VL53L1_RdByte(VL53L1X_Dev *dev, uint16_t index, uint8_t *data) {
    return VL53L1_ReadMulti(dev, index, data, 1);
}

int8_t VL53L1_WrByte(VL53L1X_Dev *dev, uint16_t index, uint8_t data) {
    return VL53L1_WriteMulti(dev, index, (uint8_t *)&data, 1);
}

int8_t VL53L1_WrWord(VL53L1X_Dev *dev, uint16_t index, uint16_t data) {
    data = HTONS(data);
    return VL53L1_WriteMulti(dev, index, (uint8_t *)&data, 2);
}

int8_t VL53L1_WrDWord(VL53L1X_Dev *dev, uint16_t index, uint32_t data) {
    data = HTONL(data);
    return VL53L1_WriteMulti(dev, index, (uint8_t *)&data, 4);
}

int8_t VL53L1_WaitMs(VL53L1X_Dev *dev, int32_t wait_ms) {
    (void)dev;
    delay_ms(wait_ms);

    return 0;
}
