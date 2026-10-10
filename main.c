#include <stm32f0xx.h>
#include "i2c/i2c.h"
#include "rangefinder/rangefinder.h"
#include "supertimer/supertimer.h"
#include "settings/settings.h"
#include "RS485/rs485.h"

#define SENSOR_N            2
#define SENSOR_BASE_ADDR    0x30
#define RES_SIZE_BYTES      12
#define SETTINGS_SIZE_BYTES 2

#define LED_ON      GPIOA->BSRR = GPIO_BSRR_BS_5
#define LED_OFF     GPIOA->BSRR = GPIO_BSRR_BR_5
#define LED_TOGGLE  GPIOA->ODR ^= 1 << 5;
#define SHUT_O_HIGH GPIOA->BSRR = GPIO_BSRR_BS_6
#define SHUT_O_LOW  GPIOA->BSRR = GPIO_BSRR_BR_6
#define SHUT_1_HIGH GPIOA->BSRR = GPIO_BSRR_BS_7
#define SHUT_1_LOW  GPIOA->BSRR = GPIO_BSRR_BR_7

typedef struct {
    uint8_t sen_0_communication_error : 1;
    uint8_t sen_1_communication_error : 1;
    uint8_t sen_0_error : 1;
    uint8_t sen_1_error : 1;
    uint8_t res_1 : 4;
    uint8_t res_0 : 8;
} Error;

union modbus_variables {
    uint8_t data[RES_SIZE_BYTES];
#pragma pack(push, 1)
    struct {
        uint16_t id;
        uint16_t dist[2];
        uint16_t signal[2];
        Error error;
    };
#pragma pack(pop)
} res;

union {
    uint16_t data[SETTINGS_SIZE_BYTES / 2];
#pragma pack(push, 1)
    struct {
        uint8_t modbus_id;
    };
#pragma pack(pop)
} settings;

static Rangefinder_Handler r[SENSOR_N] = {0};
static volatile bool id_changed = false;

static void set_pll_48M(void) {
    RCC->CFGR |= RCC_CFGR_PLLMUL12;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY))
        ;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
}

static ErrCode sensors_init(uint8_t id) {
    ErrCode err = ERR_SUCCESS;

    for (uint32_t i = 0; i < SENSOR_N; i++) {
        if ((id == 0) && (i == 1)) {
            continue;
        }
        if ((id == 1) && (i == 0)) {
            continue;
        }

        if (i == 0) {
            SHUT_O_LOW;
            delay_ms(50);
            SHUT_O_HIGH;
            delay_ms(50);
        } else {
            SHUT_1_LOW;
            delay_ms(50);
            SHUT_1_HIGH;
            delay_ms(50);
        }
        RETURN_IF_ERROR(rangefinder_init(0x30 + i, &r[i]));
        RETURN_IF_ERROR(rangefinder_start(&r[i], true));
    }

    return err;
}

static ErrCode modbus_cb(uint16_t addr, uint16_t len) {
    ErrCode err = ERR_SUCCESS;
    switch (addr) {
        case (offsetof(union modbus_variables, id)): {
            if ((res.id == 0) || (res.id > 0xFF)) {
                res.id = 1;
            }
            modbus_slave_change_id(res.id);
            settings.modbus_id = res.id;
            id_changed = true;
        } break;
        default: {
        } break;
    }

    return err;
}

static ErrCode modbus_led_cb(bool led_state) {
    ErrCode err = ERR_SUCCESS;
    if (led_state) {
        LED_ON;
    } else {
        LED_OFF;
    }
    return err;
}

int main(void) {
    ErrCode err = ERR_SUCCESS;

    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    // USART for Modbus
    GPIOA->MODER |= GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1 | GPIO_MODER_MODER1_1;
    GPIOA->OSPEEDR = GPIO_OSPEEDER_OSPEEDR1 | GPIO_OSPEEDER_OSPEEDR2 | GPIO_OSPEEDER_OSPEEDR3;
    GPIOA->AFR[0] |= (1 << 8) | (1 << 12) | (1 << 4);
    // Led
    GPIOA->MODER |= GPIO_MODER_MODER5_0;
    GPIOA->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR5;
    // SHUT
    GPIOA->MODER |= GPIO_MODER_MODER6_0 | GPIO_MODER_MODER7_0;
    GPIOA->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR6 | GPIO_OSPEEDER_OSPEEDR7;

    SHUT_O_LOW;
    SHUT_1_LOW;

    memset(res.data, 0, sizeof(res.data));
    memset(settings.data, 0, sizeof(settings.data));

    set_pll_48M();
    SuperTimer_Init();

    LED_ON;

    IWDG->KR = 0x0000CCCC;
    IWDG->KR = 0x00005555;
    IWDG->PR = 4;
    IWDG->RLR = 2047;
    while (IWDG->SR)
        ;
    IWDG->KR = 0x0000AAAA;

    TO_EXIT_IF_ERROR(i2c_init());
    TO_EXIT_IF_ERROR(settings_read(settings.data, ARRAY_SIZE(settings.data)));

    res.id = settings.modbus_id;
    if ((res.id == 0) || (res.id == 0xFF)) {
        res.id = 1;
    }
    res.error.sen_0_communication_error = true;
    res.error.sen_1_communication_error = true;

    ModbusSlaveCb cb = {
        .led_cb = modbus_led_cb,
        .rx_cb = modbus_cb,
    };
    TO_EXIT_IF_ERROR(modbus_slave_change_id(res.id));
    TO_EXIT_IF_ERROR(modbus_slave_init(res.data, sizeof(res.data), &cb));

    LED_OFF;

    while (1) {
        IWDG->KR = 0x0000AAAA;
        if (id_changed) {
            id_changed = false;
            settings_write(settings.data, ARRAY_SIZE(settings.data));
        }
        if ((res.error.sen_0_communication_error) && (res.error.sen_1_communication_error)) {
            SHUT_O_LOW;
            SHUT_1_LOW;
            err = sensors_init(SENSOR_N);
            if (err == ERR_SUCCESS) {
                __disable_irq();
                res.error.sen_0_communication_error = false;
                res.error.sen_1_communication_error = false;
                __enable_irq();
            }
        }
        for (uint32_t i = 0; i < SENSOR_N; i++) {
            uint32_t dist = 0;
            uint32_t signal = 0;
            bool error = false;
            if ((res.error.sen_0_communication_error) && (i == 0)) {
                err = sensors_init(0);
            } else if ((res.error.sen_1_communication_error) && (i == 1)) {
                err = sensors_init(1);
            } else {
                err = ERR_SUCCESS;
            }
            if (err == ERR_SUCCESS) {
                err = rangefinder_measure(&r[i], &dist, &signal, &error);
            }
            __disable_irq();
            res.dist[i] = dist;
            res.signal[i] = signal;
            if (i == 0) {
                res.error.sen_0_error = error;
                res.error.sen_0_communication_error = (err != ERR_SUCCESS);
            } else {
                res.error.sen_1_error = error;
                res.error.sen_1_communication_error = (err != ERR_SUCCESS);
            }
            __enable_irq();
        }
    }

EXIT:
    while (1)
        ;
    return err;
}
