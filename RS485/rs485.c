#include "rs485.h"
#include <string.h>

#define REQUEST_MAX_SIZE    20
#define RESPONSE_MAX_SIZE   255

typedef enum {
    MODBUSERROR_NO_ERROR,
    MODBUSERROR_ILLEGAL_FUNCTION,
    MODBUSERROR_ILLEGAL_DATA_ADDRESS,
    MODBUSERROR_ILLEGAL_DATA_VALUE,
    MODBUSERROR_SLAVE_DEVICE_FAILURE,
} ModbusError;

static uint8_t *data_buf = NULL;
static uint16_t data_buf_size = 0;
static uint8_t input_data[REQUEST_MAX_SIZE] = { 0 };
static uint8_t transive[RESPONSE_MAX_SIZE] = { 0 };
static uint8_t input_data_counter = 0;
static uint8_t input_skip = 0;
static uint8_t modbus_addr = 1;
static ModbusSlaveCb cbs = { 0 };


void USART_Write(USART_TypeDef* USARTx, uint8_t data){
    USARTx->TDR = data;
    while (!(USARTx->ISR & USART_ISR_TC));
    USARTx->ICR |= USART_ICR_TCCF;
}

static uint16_t crc_chk(uint8_t* dat, uint8_t length){
    uint16_t reg_crc = 0xFFFF;
    while(length--){
        reg_crc ^= *dat++;
        for(uint16_t j = 0; j < 8; j++){
            if(reg_crc & 0x01) reg_crc = (reg_crc >> 1) ^ 0xA001; // LSB(b0)=1
            else reg_crc = reg_crc >> 1;
        }
    }
    return reg_crc;
}

static void Swap_Bytes(uint8_t *mas, uint16_t len){
    uint16_t i;
    uint8_t temp;
    for (i = 0; i < len - 1; i += 2){
        temp = mas[i];
        mas[i] = mas[i+1];
        mas[i+1] = temp;
    }
}

static void Swap_HalfWords(uint16_t *mas, uint16_t len){
    uint16_t i;
    uint16_t temp;
    for (i = 0; i < len - 1; i += 2){
        temp = mas[i];
        mas[i] = mas[i+1];
        mas[i+1] = temp;
    }
}

void TIM16_IRQHandler(void){
    ErrCode err = ERR_SUCCESS;
    uint16_t length = 0;
    ModbusError modbus_error = MODBUSERROR_NO_ERROR;
    TIM16->CNT = 0;
    TIM16->SR &= ~TIM_SR_UIF;
    TIM16->CR1 &= ~TIM_CR1_CEN;

    TO_EXIT_IF_COND(input_skip, ERR_FAIL);
    TO_EXIT_IF_COND(input_data_counter < 3, ERR_FAIL);
    uint16_t crc = crc_chk(input_data, input_data_counter - 2);
    TO_EXIT_IF_COND(crc != (input_data[input_data_counter - 2] | (input_data[input_data_counter - 1] << 8)), ERR_FAIL);
    TO_EXIT_IF_COND((input_data[0] != modbus_addr) && (input_data[0] != 0xFF), ERR_FAIL);
    if (cbs.led_cb){
        cbs.led_cb(true);
    }
    transive[0] = input_data[0];
    transive[1] = input_data[1];
    uint16_t start = ((input_data[2] << 8) | input_data[3]) * 2;
    switch (input_data[1]) {
    case 3:
    case 4:{
        length = input_data[5] * 2;
        transive[2] = length;
        if(start + length > data_buf_size){
            modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
            break;
        }
        memcpy(&transive[3], &data_buf[start], length);
        Swap_Bytes(&transive[3], length);
        crc = crc_chk(transive, length + 3);
        transive[length + 3] = crc;
        transive[length + 4] = crc >> 8;
    } break;
    case 6:{
        data_buf[start] = input_data[5];
        data_buf[start + 1] = input_data[4];
        if(start + length > data_buf_size){
            modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
            break;
        }
        length = 3;
        memcpy(transive, input_data, 8);
        if (cbs.rx_cb){
            err = cbs.rx_cb(start, 2);
        }
    } break;
    case 16:{
        length = input_data[5] * 2;
        if(start + length > data_buf_size){
            modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
            break;
        }
        Swap_Bytes(&input_data[7], length);
        memcpy(&data_buf[start], &input_data[7], length);
        memcpy(transive, input_data, 6);
        crc = crc_chk(transive, 6);
        transive[6] = crc;
        transive[7] = crc >> 8;
        if (cbs.rx_cb){
            err = cbs.rx_cb(start, length);
        }
    } break;
    default:{
        modbus_error = MODBUSERROR_ILLEGAL_FUNCTION;
    } break;
    }
    if (modbus_error != MODBUSERROR_NO_ERROR){
        transive[1] |= 0x80;
        transive[2] = modbus_error;
        crc = crc_chk(transive, 3);
        transive[3] = crc;
        transive[4] = crc >> 8;
        length = 0;
    }

    for (uint16_t i = 0; i < length + 5; i++){
        USART_Write(RS485_1_USART, transive[i]);
    }
    if (cbs.led_cb){
        cbs.led_cb(false);
    }
EXIT:
    input_skip = 0;
    memset(input_data, 0, sizeof(input_data));
    input_data_counter = 0;
}

void RS485_1IRQ(void){
    if (USART1->ISR & USART_ISR_CMF){
        USART1->ICR |= USART_ICR_CMCF;
    }
    if (USART1->ISR & USART_ISR_ORE){
        USART1->ICR |= USART_ICR_ORECF;
    }
    if (USART1->ISR & USART_ISR_CTS){
        USART1->ICR |= USART_ICR_CTSCF;
    }
    if (USART1->ISR & USART_ISR_NE){
        USART1->ICR |= USART_ICR_NCF;
    }
    if (USART1->ISR & USART_ISR_FE){
        USART1->ICR |= USART_ICR_FECF;
    }
    if (USART1->ISR & USART_ISR_PE){
        USART1->ICR |= USART_ICR_PECF;
    }

    if (USART1->ISR & USART_ISR_RXNE){
        uint8_t temp = RS485_1_USART->RDR;
        TIM16->CR1 |= TIM_CR1_CEN;
        if (!input_skip){
            if (input_data_counter > REQUEST_MAX_SIZE - 1){
                input_skip = 1;
                return;
            }
            input_data[input_data_counter] = temp;
            input_data_counter++;
        }
    }
}

ErrCode modbus_slave_init(uint8_t *array, uint16_t size, ModbusSlaveCb *cb){
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(array == NULL, ERR_PARAM_INVALID);
    RETURN_IF_COND(size == 0, ERR_PARAM_INVALID);

    if (cb){
        cbs = *cb;
    }

    data_buf = array;
    data_buf_size = size;

    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_TIM16EN;

    GPIOA->MODER |= GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1 | GPIO_MODER_MODER1_1;
    GPIOA->OSPEEDR = GPIO_OSPEEDER_OSPEEDR1 | GPIO_OSPEEDER_OSPEEDR2 | GPIO_OSPEEDER_OSPEEDR3;
    GPIOA->AFR[0] |= (1 << 8) | (1 << 12) | (1 << 4);

    USART1->BRR = 0x1388;
    USART1->CR2 = USART_CR2_STOP_1;
    USART1->CR3 = USART_CR3_DEM | USART_CR3_OVRDIS;
    USART1->CR1 = USART_CR1_RXNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_DEAT | USART_CR1_DEDT;

    TIM16->PSC = 4800 - 1;
    TIM16->ARR = 1000;
    TIM16->DIER |= TIM_DIER_UIE;
    NVIC_SetPriority(TIM16_IRQn, 1);
    NVIC_EnableIRQ(TIM16_IRQn);

    NVIC_SetPriority(RS485_1IRQn, 0);
    NVIC_EnableIRQ(RS485_1IRQn);

    return err;
}

ErrCode modbus_slave_change_id(uint8_t id){
    ErrCode err = ERR_SUCCESS;
    modbus_addr = id;
    return err;
}
