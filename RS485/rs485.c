#include "rs485.h"
#include <string.h>

#define REQUEST_MAX_SIZE  20
#define RESPONSE_MAX_SIZE 255

typedef enum {
    MODBUSERROR_NO_ERROR,
    MODBUSERROR_ILLEGAL_FUNCTION,
    MODBUSERROR_ILLEGAL_DATA_ADDRESS,
    MODBUSERROR_ILLEGAL_DATA_VALUE,
    MODBUSERROR_SLAVE_DEVICE_FAILURE,
} ModbusError;

static uint8_t *data_buf = NULL;
static uint16_t data_buf_size = 0;
static uint8_t input_data[REQUEST_MAX_SIZE] = {0};
static uint8_t copy_in_buf[REQUEST_MAX_SIZE] = {0};
static uint8_t transive[RESPONSE_MAX_SIZE] = {0};
static uint8_t modbus_addr = 1;
static ModbusSlaveCb cbs = {0};
static uint16_t last_buf_size = 0;

static uint16_t crc_chk(uint8_t *dat, uint8_t length) {
    uint16_t reg_crc = 0xFFFF;
    while (length--) {
        reg_crc ^= *dat++;
        for (uint16_t j = 0; j < 8; j++) {
            if (reg_crc & 0x01)
                reg_crc = (reg_crc >> 1) ^ 0xA001; // LSB(b0)=1
            else
                reg_crc = reg_crc >> 1;
        }
    }
    return reg_crc;
}

static void Swap_Bytes(uint8_t *mas, uint16_t len) {
    uint16_t i;
    uint8_t temp;
    for (i = 0; i < len - 1; i += 2) {
        temp = mas[i];
        mas[i] = mas[i + 1];
        mas[i + 1] = temp;
    }
}

void DMA1_Ch2_3_DMA2_Ch1_2_IRQHandler(void) {
    if (DMA1->ISR & DMA_ISR_TCIF2) {
        DMA1->IFCR = DMA_IFCR_CTCIF2;
        if (cbs.led_cb) {
            cbs.led_cb(false);
        }
    }
}

void USART1_IRQHandler(void) {
    ErrCode err = ERR_SUCCESS;
    if (USART1->ISR & USART_ISR_CMF) {
        USART1->ICR |= USART_ICR_CMCF;
    }
    if (USART1->ISR & USART_ISR_ORE) {
        USART1->ICR |= USART_ICR_ORECF;
    }
    if (USART1->ISR & USART_ISR_CTS) {
        USART1->ICR |= USART_ICR_CTSCF;
    }
    if (USART1->ISR & USART_ISR_NE) {
        USART1->ICR |= USART_ICR_NCF;
    }
    if (USART1->ISR & USART_ISR_FE) {
        USART1->ICR |= USART_ICR_FECF;
    }
    if (USART1->ISR & USART_ISR_PE) {
        USART1->ICR |= USART_ICR_PECF;
    }

    if (USART1->ISR & USART_ISR_IDLE) {
        USART1->ICR = USART_ICR_IDLECF;
        uint16_t buf_size = DMA1_Channel3->CNDTR;
        uint16_t a = REQUEST_MAX_SIZE - last_buf_size;
        uint16_t b = REQUEST_MAX_SIZE - buf_size;
        last_buf_size = buf_size;
        uint16_t in_length = 0;
        if (a < b) {
            in_length = b - a;
            memcpy(copy_in_buf, &input_data[a], in_length);
        } else {
            in_length = REQUEST_MAX_SIZE - a + b;
            memcpy(copy_in_buf, &input_data[a], REQUEST_MAX_SIZE - a);
            memcpy(&copy_in_buf[REQUEST_MAX_SIZE - a], &input_data[0], b);
        }

        ModbusError modbus_error = MODBUSERROR_NO_ERROR;
        TO_EXIT_IF_COND((in_length < 8) || (in_length > REQUEST_MAX_SIZE), ERR_FAIL);
        uint16_t crc = crc_chk(copy_in_buf, in_length - 2);
        TO_EXIT_IF_COND(crc != (copy_in_buf[in_length - 2] | (copy_in_buf[in_length - 1] << 8)), ERR_FAIL);
        TO_EXIT_IF_COND((copy_in_buf[0] != modbus_addr) && (copy_in_buf[0] != 0xFF), ERR_FAIL);
        if (cbs.led_cb) {
            cbs.led_cb(true);
        }
        transive[0] = copy_in_buf[0];
        transive[1] = copy_in_buf[1];
        uint16_t start = ((copy_in_buf[2] << 8) | copy_in_buf[3]) * 2;
        uint16_t quantity = (copy_in_buf[4] << 8) | copy_in_buf[5];
        uint16_t length = 0;
        switch (copy_in_buf[1]) {
            case 3:
            case 4: {
                if (in_length != 8) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_VALUE;
                    break;
                }
                length = quantity * 2;
                if ((quantity == 0) || ((uint32_t)start + length > data_buf_size)) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
                    break;
                }
                transive[2] = length;
                memcpy(&transive[3], &data_buf[start], length);
                Swap_Bytes(&transive[3], length);
                crc = crc_chk(transive, length + 3);
                transive[length + 3] = crc;
                transive[length + 4] = crc >> 8;
            } break;
            case 6: {
                if (in_length != 8) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_VALUE;
                    break;
                }
                if ((uint32_t)start + 2 > data_buf_size) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
                    break;
                }
                data_buf[start] = copy_in_buf[5];
                data_buf[start + 1] = copy_in_buf[4];
                memcpy(transive, copy_in_buf, 8); // echo of the request
                length = 3;
                if (cbs.rx_cb) {
                    err = cbs.rx_cb(start, 2);
                }
            } break;
            case 16: {
                length = quantity * 2;
                if ((quantity == 0) || ((uint32_t)start + length > data_buf_size)) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_ADDRESS;
                    break;
                }
                if ((copy_in_buf[6] != length) || (in_length != 9 + length)) {
                    modbus_error = MODBUSERROR_ILLEGAL_DATA_VALUE;
                    break;
                }
                Swap_Bytes(&copy_in_buf[7], length);
                memcpy(&data_buf[start], &copy_in_buf[7], length);
                memcpy(transive, copy_in_buf, 6);
                crc = crc_chk(transive, 6);
                transive[6] = crc;
                transive[7] = crc >> 8;
                if (cbs.rx_cb) {
                    err = cbs.rx_cb(start, length);
                }
                length = 3;
            } break;
            default: {
                modbus_error = MODBUSERROR_ILLEGAL_FUNCTION;
            } break;
        }
        if (modbus_error != MODBUSERROR_NO_ERROR) {
            transive[1] |= 0x80;
            transive[2] = modbus_error;
            crc = crc_chk(transive, 3);
            transive[3] = crc;
            transive[4] = crc >> 8;
            length = 0;
        }

        DMA1_Channel2->CCR &= ~(DMA_CCR_EN);
        DMA1_Channel2->CNDTR = length + 5;
        DMA1_Channel2->CCR |= DMA_CCR_EN;
    }
EXIT:
    return;
}

ErrCode modbus_slave_init(uint8_t *array, uint16_t size, ModbusSlaveCb *cb) {
    ErrCode err = ERR_SUCCESS;
    RETURN_IF_COND(array == NULL, ERR_PARAM_INVALID);
    RETURN_IF_COND(size == 0, ERR_PARAM_INVALID);

    if (cb) {
        cbs = *cb;
    }

    data_buf = array;
    data_buf_size = size;

    RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_DMAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
#if 0
    GPIOA->MODER |= GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1 | GPIO_MODER_MODER1_1;
    GPIOA->OSPEEDR = GPIO_OSPEEDER_OSPEEDR1 | GPIO_OSPEEDER_OSPEEDR2 | GPIO_OSPEEDER_OSPEEDR3;
    GPIOA->AFR[0] |= (1 << 8) | (1 << 12) | (1 << 4);
#endif
    DMA1_Channel2->CMAR = (uint32_t)transive;
    DMA1_Channel2->CPAR = (uint32_t)&USART1->TDR;
    DMA1_Channel2->CCR = DMA_CCR_PL_1 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE;

    DMA1_Channel3->CMAR = (uint32_t)input_data;
    DMA1_Channel3->CPAR = (uint32_t)&USART1->RDR;
    DMA1_Channel3->CNDTR = REQUEST_MAX_SIZE;
    DMA1_Channel3->CCR = DMA_CCR_PL_1 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    last_buf_size = REQUEST_MAX_SIZE;

    USART1->BRR = 0x1388;
    USART1->CR2 = 0;
    USART1->CR3 = USART_CR3_DEM | USART_CR3_OVRDIS;
    USART1->CR1 = USART_CR1_IDLEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_DEAT | USART_CR1_DEDT;
    USART1->CR3 |= USART_CR3_DMAR | USART_CR3_DMAT;

    NVIC_EnableIRQ(DMA1_Ch2_3_DMA2_Ch1_2_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);

    return err;
}

ErrCode modbus_slave_change_id(uint8_t id) {
    ErrCode err = ERR_SUCCESS;
    modbus_addr = id;
    return err;
}
