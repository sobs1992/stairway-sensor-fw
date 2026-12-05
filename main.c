#include <stm32f0xx.h>
#include "i2c/i2c.h"
#include "rangefinder/rangefinder.h"
#include "supertimer/supertimer.h"
#include "settings/settings.h"
#include "RS485/rs485.h"

#define SENSOR_N            2
#define SENSOR_BASE_ADDR    0x30
#define SCAN_ZONES_MAX      16
#define RES_SIZE_BYTES      (28 * 2)
#define SETTINGS_SIZE_BYTES 10

/* Scan mode turns itself off when the master stops writing the mode register */
#define SCAN_KEEPALIVE_MS 30000
/* Neighbouring scan windows are this many SPADs apart */
#define SCAN_STEP 4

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

typedef enum {
    MODE_NORMAL = 0,
    MODE_SCAN_0 = 1, /* scan rangefinder #0 */
    MODE_SCAN_1 = 2, /* scan rangefinder #1 */
} Mode;

/* Every field is one or more 16-bit Modbus registers, see README */
union modbus_variables {
    uint8_t data[RES_SIZE_BYTES];
#pragma pack(push, 1)
    struct {
        uint16_t id;                         /* 0 */
        uint16_t dist[2];                    /* 1, 2 */
        uint16_t signal[2];                  /* 3, 4 */
        Error error;                         /* 5 */
        uint16_t roi_size[2];                /* 6, 7: width << 8 | height */
        uint16_t roi_center[2];              /* 8, 9: cx << 8 | cy */
        uint16_t mode;                       /* 10: Mode */
        uint16_t scan_info;                  /* 11: columns << 12 | rows << 8 | frame counter */
        uint16_t scan_dist[SCAN_ZONES_MAX]; /* 12..27: row by row, mm */
    };
#pragma pack(pop)
} res;

union {
    uint16_t data[SETTINGS_SIZE_BYTES / 2];
#pragma pack(push, 1)
    struct {
        uint8_t modbus_id;
        uint8_t reserved;
        uint16_t roi_size[2];
        uint16_t roi_center[2];
    };
#pragma pack(pop)
} settings;

typedef struct {
    int8_t sensor; /* scanned rangefinder, -1 when not scanning */
    uint8_t cols;
    uint8_t rows;
    uint8_t col; /* zone being measured */
    uint8_t row;
    uint8_t frame;
    uint8_t x0[4]; /* window origins along each axis */
    uint8_t y0[4];
    uint64_t keepalive_ts;
} Scan;

static Rangefinder_Handler r[SENSOR_N] = {0};
static Scan scan = {.sensor = -1};
static volatile bool id_changed = false;
static volatile bool roi_changed = false;
static volatile bool mode_written = false;

static bool overlaps(uint16_t addr, uint16_t len, uint16_t field_addr, uint16_t field_len) {
    return (addr < field_addr + field_len) && (field_addr < addr + len);
}

static uint16_t roi_pack_size(const Rangefinder_Roi *roi) {
    return (roi->w << 8) | roi->h;
}

static uint16_t roi_pack_center(const Rangefinder_Roi *roi) {
    return (roi->cx << 8) | roi->cy;
}

static void roi_unpack(Rangefinder_Roi *roi, uint16_t size, uint16_t center) {
    roi->w = size >> 8;
    roi->h = size & 0xFF;
    roi->cx = center >> 8;
    roi->cy = center & 0xFF;
}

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

/* Called from the USART interrupt after a write: only take note, the main loop does the work */
static ErrCode modbus_cb(uint16_t addr, uint16_t len) {
    ErrCode err = ERR_SUCCESS;
    if (overlaps(addr, len, offsetof(union modbus_variables, id), sizeof(res.id))) {
        if ((res.id == 0) || (res.id > 0xFF)) {
            res.id = 1;
        }
        modbus_slave_change_id(res.id);
        settings.modbus_id = res.id;
        id_changed = true;
    }
    if (overlaps(addr, len, offsetof(union modbus_variables, roi_size),
                 sizeof(res.roi_size) + sizeof(res.roi_center))) {
        roi_changed = true;
    }
    if (overlaps(addr, len, offsetof(union modbus_variables, mode), sizeof(res.mode))) {
        mode_written = true;
    }

    return err;
}

/* Window origins along one axis: 0, 4, 8, ... and the last one pressed against the far edge */
static uint8_t scan_axis(uint8_t size, uint8_t *origins) {
    uint8_t n = 0;
    uint8_t last = RANGEFINDER_SPAD_GRID - size;
    for (uint8_t p = 0; p < last; p += SCAN_STEP) {
        origins[n++] = p;
    }
    origins[n++] = last;
    return n;
}

static void scan_zone_roi(uint8_t col, uint8_t row, Rangefinder_Roi *roi) {
    *roi = r[scan.sensor].roi;
    rangefinder_roi_from_origin(roi, scan.x0[col], scan.y0[row]);
}

/* Restores the working ROI of the scanned rangefinder and goes back to normal ranging */
static void scan_stop(void) {
    if (scan.sensor < 0) {
        return;
    }
    uint8_t i = scan.sensor;
    scan.sensor = -1;
    Rangefinder_Roi roi = {0};
    __disable_irq();
    roi_unpack(&roi, res.roi_size[i], res.roi_center[i]);
    res.mode = MODE_NORMAL;
    res.scan_info = 0;
    __enable_irq();
    if (rangefinder_set_roi(&r[i], &roi) != ERR_SUCCESS) {
        res.error.sen_0_communication_error |= (i == 0);
        res.error.sen_1_communication_error |= (i == 1);
    }
    /* the other rangefinder kept ranging unread: its pending result is stale */
    r[i ^ 1].first_measure = true;
}

static ErrCode scan_start(uint8_t sensor) {
    ErrCode err = ERR_SUCCESS;
    scan.sensor = sensor;
    /* The scan windows have the size of the working ROI, so the picture shows what it sees */
    scan.cols = scan_axis(r[sensor].roi.w, scan.x0);
    scan.rows = scan_axis(r[sensor].roi.h, scan.y0);
    scan.col = 0;
    scan.row = 0;
    for (uint32_t i = 0; i < SCAN_ZONES_MAX; i++) {
        res.scan_dist[i] = RANGEFINDER_MAX_VALUE;
    }
    __disable_irq();
    res.scan_info = (scan.cols << 12) | (scan.rows << 8) | scan.frame;
    __enable_irq();

    Rangefinder_Roi roi;
    scan_zone_roi(0, 0, &roi);
    /* rangefinder_set_roi() changes the stored working ROI, scan_stop() puts it back */
    err = rangefinder_set_roi(&r[sensor], &roi);
    if (err != ERR_SUCCESS) {
        scan.sensor = -1;
        /* rangefinder_set_roi() has already stored the zone window: put the working one back,
         * the reinitialisation after the failure applies whatever is stored */
        __disable_irq();
        roi_unpack(&r[sensor].roi, res.roi_size[sensor], res.roi_center[sensor]);
        res.scan_info = 0;
        __enable_irq();
    }
    return err;
}

/* One zone per call: measures the current zone and moves the window to the next one */
static ErrCode scan_step(void) {
    ErrCode err = ERR_SUCCESS;
    /* next zone, row by row; counters instead of zone / cols: Cortex-M0 has no divider */
    uint8_t next_col = scan.col + 1;
    uint8_t next_row = scan.row;
    if (next_col == scan.cols) {
        next_col = 0;
        next_row++;
        if (next_row == scan.rows) {
            next_row = 0;
        }
    }
    Rangefinder_Roi next_roi;
    scan_zone_roi(next_col, next_row, &next_roi);

    uint32_t dist = 0;
    bool error = false;
    RETURN_IF_ERROR(rangefinder_measure_and_move(&r[scan.sensor], &next_roi, &dist, &error));
    __disable_irq();
    res.scan_dist[scan.row * scan.cols + scan.col] = dist;
    if ((next_col == 0) && (next_row == 0)) {
        scan.frame++;
        res.scan_info = (scan.cols << 12) | (scan.rows << 8) | scan.frame;
    }
    __enable_irq();
    scan.col = next_col;
    scan.row = next_row;
    return err;
}

/* Validates the ROI registers, applies them to the rangefinders and saves them */
static void roi_update(void) {
    Rangefinder_Roi roi[SENSOR_N];
    __disable_irq();
    for (uint32_t i = 0; i < SENSOR_N; i++) {
        roi_unpack(&roi[i], res.roi_size[i], res.roi_center[i]);
        rangefinder_roi_normalize(&roi[i]);
        /* write back what is really used, so the master reads the corrected values */
        res.roi_size[i] = roi_pack_size(&roi[i]);
        res.roi_center[i] = roi_pack_center(&roi[i]);
    }
    __enable_irq();

    int8_t scanned = scan.sensor;
    scan_stop();
    for (uint32_t i = 0; i < SENSOR_N; i++) {
        if ((settings.roi_size[i] == res.roi_size[i]) && (settings.roi_center[i] == res.roi_center[i])) {
            continue;
        }
        settings.roi_size[i] = res.roi_size[i];
        settings.roi_center[i] = res.roi_center[i];
        if (rangefinder_set_roi(&r[i], &roi[i]) != ERR_SUCCESS) {
            res.error.sen_0_communication_error |= (i == 0);
            res.error.sen_1_communication_error |= (i == 1);
        }
        id_changed = true; /* any settings change is saved by the same path */
    }
    if (scanned >= 0) {
        scan_start(scanned); /* restart with the new window size */
    }
}

static void mode_update(void) {
    uint16_t mode = res.mode;
    scan.keepalive_ts = get_time_ms();
    if ((mode == MODE_SCAN_0) || (mode == MODE_SCAN_1)) {
        uint8_t sensor = mode - MODE_SCAN_0;
        if (scan.sensor == sensor) {
            return; /* keepalive only */
        }
        scan_stop();
        if (scan_start(sensor) != ERR_SUCCESS) {
            res.mode = MODE_NORMAL;
        }
    } else {
        scan_stop();
    }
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
    for (uint32_t i = 0; i < SENSOR_N; i++) {
        /* erased flash (0xFFFF) or an older firmware's settings turn into the full array */
        roi_unpack(&r[i].roi, settings.roi_size[i], settings.roi_center[i]);
        rangefinder_roi_normalize(&r[i].roi);
        res.roi_size[i] = roi_pack_size(&r[i].roi);
        res.roi_center[i] = roi_pack_center(&r[i].roi);
    }
    res.mode = MODE_NORMAL;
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
        if (roi_changed) {
            roi_changed = false;
            roi_update();
        }
        if (mode_written) {
            mode_written = false;
            mode_update();
        }
        if (id_changed) {
            id_changed = false;
            settings_write(settings.data, ARRAY_SIZE(settings.data));
        }
        if (scan.sensor >= 0) {
            if ((get_time_ms() - scan.keepalive_ts > SCAN_KEEPALIVE_MS) || (scan_step() != ERR_SUCCESS)) {
                /* forgotten by the master or the rangefinder failed: back to normal work,
                 * the normal path below reinitialises a rangefinder that stopped responding */
                scan_stop();
            }
            if (scan.sensor >= 0) {
                /* the pair does not detect while scanning: report "nothing in range" */
                __disable_irq();
                res.dist[0] = RANGEFINDER_MAX_VALUE;
                res.dist[1] = RANGEFINDER_MAX_VALUE;
                res.signal[0] = 0;
                res.signal[1] = 0;
                __enable_irq();
                continue;
            }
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
