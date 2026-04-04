#include <stm32f0xx.h>
#include "../global.h"

//====================SLAVE=======================================
#define RS485_1IRQ	USART1_IRQHandler
#define RS485_1IRQn	USART1_IRQn
#define RS485_1_USART	USART1

typedef ErrCode (*receive_cb)(uint16_t addr, uint16_t len);
typedef ErrCode (*led_cb)(bool led_state);

typedef struct {
    receive_cb rx_cb;
    led_cb led_cb;
} ModbusSlaveCb;

ErrCode modbus_slave_init(uint8_t *array, uint16_t size, ModbusSlaveCb *cb);
ErrCode modbus_slave_change_id(uint8_t id);
