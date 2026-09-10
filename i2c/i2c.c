#include "i2c.h"

#define CHECK_FLAG(i2c, flag, value)                                                                                   \
    {                                                                                                                  \
        uint32_t i = 0;                                                                                                \
        while ((i2c->ISR & flag) == value) {                                                                           \
            if (i2c->ISR & I2C_ISR_NACKF) {                                                                            \
                i2c->ICR = I2C_ICR_NACKCF;                                                                             \
                return ERR_FAIL;                                                                                       \
            }                                                                                                          \
            if (i2c->ISR & I2C_ISR_STOPF) {                                                                            \
                i2c->ICR = I2C_ICR_STOPCF;                                                                             \
            }                                                                                                          \
            if (i < 100000)                                                                                            \
                i++;                                                                                                   \
            else {                                                                                                     \
                i2c->CR1 &= ~I2C_CR1_PE;                                                                               \
                i2c->CR1 |= I2C_CR1_PE;                                                                                \
                return ERR_FAIL;                                                                                       \
            }                                                                                                          \
        }                                                                                                              \
    }

ErrCode i2c_read16(uint8_t id, uint16_t addr, uint8_t *buf, uint8_t length) {
    CHECK_FLAG(I2C1, I2C_ISR_BUSY, I2C_ISR_BUSY);

    I2C1->CR2 = (((uint32_t)(2) << 16)) | (id << 1);
    I2C1->CR2 |= I2C_CR2_START;
    CHECK_FLAG(I2C1, I2C_ISR_TXIS, 0);
    I2C1->TXDR = (addr >> 8) & 0xFF;
    CHECK_FLAG(I2C1, I2C_ISR_TXIS, 0);
    I2C1->TXDR = addr & 0xFF;
    CHECK_FLAG(I2C1, I2C_ISR_TC, 0);

    I2C1->CR2 = I2C_CR2_AUTOEND | I2C_CR2_RD_WRN | (((uint32_t)(length) << 16)) | (id << 1) | I2C_CR2_START;
    while (length) {
        length--;
        CHECK_FLAG(I2C1, I2C_ISR_RXNE, 0);
        *buf++ = I2C1->RXDR;
    }

    return ERR_SUCCESS;
}

ErrCode i2c_write16(uint8_t id, uint16_t addr, uint8_t *buf, uint16_t length) {
    CHECK_FLAG(I2C1, I2C_ISR_BUSY, I2C_ISR_BUSY);

    I2C1->CR2 = I2C_CR2_AUTOEND | (((uint32_t)(length + 2) << 16)) | (id << 1);
    I2C1->CR2 |= I2C_CR2_START;
    CHECK_FLAG(I2C1, I2C_ISR_TXIS, 0);
    I2C1->TXDR = (addr >> 8) & 0xFF;
    CHECK_FLAG(I2C1, I2C_ISR_TXIS, 0);
    I2C1->TXDR = addr & 0xFF;

    while (length) {
        length--;
        CHECK_FLAG(I2C1, I2C_ISR_TXIS, 0);
        I2C1->TXDR = *buf++;
    }

    return ERR_SUCCESS;
}

ErrCode i2c_init(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    GPIOA->MODER |= GPIO_MODER_MODER9_1 | GPIO_MODER_MODER10_1;
    GPIOA->OTYPER |= GPIO_OTYPER_OT_9 | GPIO_OTYPER_OT_10;
    GPIOA->PUPDR |= GPIO_PUPDR_PUPDR9_0 | GPIO_PUPDR_PUPDR10_0;
    GPIOA->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR9 | GPIO_OSPEEDER_OSPEEDR10;
    GPIOA->AFR[1] |= 0x440;

    I2C1->CR1 = I2C_CR1_DNF;
    // I2C1->TIMINGR = 0x10208EFB; // 10kHz
    I2C1->TIMINGR = 0x1042130F; // 100kHz
    // I2C1->TIMINGR = 0x00300208;   //400kHz
    I2C1->CR1 |= I2C_CR1_PE;

    return ERR_SUCCESS;
}