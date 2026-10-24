# Stairway sensor firmware

Firmware for the distance sensor board of the automatic stairway lighting.
The board is built on an STM32F030F4 and two VL53L1X time-of-flight
rangefinders. It is a Modbus RTU slave on the RS485 bus that the
[controller](https://github.com/sobs1992/stairway-controller-fw) polls.

Part of the [stairway](https://github.com/sobs1992/stairway) project:

- [stairway-controller-fw](https://github.com/sobs1992/stairway-controller-fw): Raspberry Pi Pico W controller
- **stairway-sensor-fw**: this repository
- [stairway-schematic](https://github.com/sobs1992/stairway-schematic): schematic and PCB

## Hardware

| Signal                          | STM32F030F4 pin |
|---------------------------------|-----------------|
| RS485 TX / RX (USART1)          | PA2 / PA3       |
| RS485 direction (hardware DE)   | PA1             |
| I2C SCL / SDA (VL53L1X)         | PA9 / PA10      |
| VL53L1X #0 / #1 XSHUT           | PA6 / PA7       |
| Status LED                      | PA5             |

The rangefinders share the I2C bus and are given addresses 0x30 and 0x31 at
startup using XSHUT. A rangefinder that stops responding is reinitialised on
the fly. An independent watchdog is enabled.

## Modbus

9600 baud, 8N1. The default address is 1. The address is stored in flash and
can be changed by writing register 0. The controller expects 1 for the bottom
board and 2 for the top one.

| Register | Contents                                    |
|----------|---------------------------------------------|
| 0        | Modbus address (writable)                   |
| 1, 2     | distance from rangefinder #0, #1, mm        |
| 3, 4     | signal level from rangefinder #0, #1        |
| 5        | error flags: bit 0/1 = no communication with #0/#1, bit 2/3 = measurement error on #0/#1 |

## Building and flashing

The project is made for [SEGGER Embedded Studio](https://www.segger.com/products/development-tools/embedded-studio/):
open `stairway_sensor.emProject`, build, and flash with a J-Link over SWD.
Build output goes to `Output/`.

## Layout

| Directory      | Contents                                   |
|----------------|--------------------------------------------|
| `RS485/`       | USART driver and Modbus RTU slave          |
| `rangefinder/` | rangefinder wrapper                        |
| `vl53l1x/`     | ST VL53L1X ULD driver                      |
| `i2c/`         | I2C driver                                 |
| `settings/`    | settings in flash                          |
| `supertimer/`  | timers and delays                          |
| `CMSIS_5/`, `STM32F0xx/` | CMSIS and device files           |
