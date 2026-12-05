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
| 6, 7     | ROI size of #0, #1: width << 8 \| height, 4..16 (writable, saved) |
| 8, 9     | ROI centre of #0, #1: x << 8 \| y, 0..15 (writable, saved) |
| 10       | mode: 0 = normal, 1 / 2 = scan #0 / #1 (writable) |
| 11       | scan: columns << 12 \| rows << 8 \| frame counter |
| 12..27   | scan distances, mm, row by row (`columns` x `rows` used) |

### Region of interest

Each rangefinder ranges in a window (ROI) of its 16x16 SPAD array. The window
is set by its size and centre in SPAD coordinates (x to the right, y downwards,
as in the ST SPAD map; for even sizes the centre is `x0 + w / 2`,
`y0 + (h - 1) / 2`). The default is the whole array: 16x16 centred at (8, 7).
A smaller window narrows the field of view and shortens the range.

The board corrects written values to a valid window (sides 4..16, the window
inside the array), so read the registers back to see what is used. The ROI is
kept in flash and applied again after every rangefinder reinitialisation.

### Scan

Writing 1 or 2 to register 10 makes the board slide a window of the working ROI
size over the array of that rangefinder, 4 SPADs apart (up to 4 x 4 positions),
one position per measurement (100 ms), and put the distances into registers
12..27. The frame counter in register 11 increments after each full pass.
While scanning, the pair does not detect: registers 1..4 report 4000 mm and no
signal. The board returns to normal work if register 10 is not written for 30 s,
so the master has to repeat the write to keep scanning.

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
