#include "settings.h"

ErrCode settings_write(uint16_t *buf, uint16_t size) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(buf == NULL, ERR_PARAM_IS_NULL);
    RETURN_IF_COND((size == 0) || (size * sizeof(uint16_t) > SETTINGS_MEM_SIZE), ERR_PARAM_INVALID);
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
    // ERASE
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = SETTINGS_BASE_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    while (FLASH->SR & FLASH_SR_BSY)
        ;
    FLASH->CR &= ~FLASH_CR_PER;
    if (FLASH->SR & FLASH_SR_PGERR) {
        FLASH->SR = FLASH_SR_PGERR;
        FLASH->CR |= FLASH_CR_LOCK;
        return ERR_FAIL;
    }
    FLASH->CR |= FLASH_CR_PG;
    for (uint16_t i = 0; i < size; i++) {
        *(uint16_t *)(SETTINGS_BASE_ADDR + i * 2) = buf[i];
        while (FLASH->SR & FLASH_SR_BSY)
            ;
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->CR |= FLASH_CR_LOCK;
    if (FLASH->SR & FLASH_SR_PGERR) {
        FLASH->SR = FLASH_SR_PGERR;
        return ERR_FAIL;
    }
    return err;
}

ErrCode settings_read(uint16_t *buf, uint16_t size) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(buf == NULL, ERR_PARAM_IS_NULL);
    RETURN_IF_COND((size == 0) || (size * sizeof(uint16_t) > SETTINGS_MEM_SIZE), ERR_PARAM_INVALID);
    for (uint16_t i = 0; i < size; i++) {
        buf[i] = *(uint16_t *)(SETTINGS_BASE_ADDR + i * 2);
    }
    return err;
}