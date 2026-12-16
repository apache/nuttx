/****************************************************************************
 * boards/arm/stm32h7/weact-stm32h743/src/weact-stm32h743.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __BOARDS_ARM_STM32H7_WEACT_STM32H743_SRC_WEACT_STM32H743_H
#define __BOARDS_ARM_STM32H7_WEACT_STM32H743_SRC_WEACT_STM32H743_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

#define HAVE_USBDEV          1
#define HAVE_USBHOST         1

/* procfs File System */

#ifdef CONFIG_FS_PROCFS
#  ifdef CONFIG_NSH_PROC_MOUNTPOINT
#    define STM32_PROCFS_MOUNTPOINT CONFIG_NSH_PROC_MOUNTPOINT
#  else
#    define STM32_PROCFS_MOUNTPOINT "/proc"
#  endif
#endif

/* Can't support USB host or device features if USB OTG FS is not enabled */

#ifndef CONFIG_STM32_OTGFS
#  undef HAVE_USBDEV
#  undef HAVE_USBHOST
#endif

/* Can't support USB device if USB device is not enabled */

#ifndef CONFIG_USBDEV
#  undef HAVE_USBDEV
#endif

/* Can't support USB host is USB host is not enabled */

#ifndef CONFIG_USBHOST
#  undef HAVE_USBHOST
#endif

/* Check if we should enable the USB monitor before starting NSH */

#ifndef CONFIG_USBMONITOR
#  undef HAVE_USBMONITOR
#endif

#ifndef HAVE_USBDEV
#  undef CONFIG_USBDEV_TRACE
#endif

#ifndef HAVE_USBHOST
#  undef CONFIG_USBHOST_TRACE
#endif

#if !defined(CONFIG_USBDEV_TRACE) && !defined(CONFIG_USBHOST_TRACE)
#  undef HAVE_USBMONITOR
#endif

#if !defined(CONFIG_STM32_PROGMEM) || !defined(CONFIG_MTD_PROGMEM)
#  undef HAVE_PROGMEM_CHARDEV
#endif

/* Check if we can support the RTC driver */

#define HAVE_RTC_DRIVER 1
#if !defined(CONFIG_RTC) || !defined(CONFIG_RTC_DRIVER)
#  undef HAVE_RTC_DRIVER
#endif

/* LED
 *
 * The WeAct STM32H743 board has only one Blue LED (E3) controlled by GPIO.
 * LED E3: connected to PC3
 */

#define GPIO_LD1       (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                        GPIO_OUTPUT_CLEAR | GPIO_PORTE | GPIO_PIN3)

/* BUTTONS
 *
 * The pushbutton K1 is connected to GPIO PC13.
 */

#define GPIO_BTN_USER  (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | GPIO_PORTC | GPIO_PIN13)

/* LCD ST7735 */

#define GPIO_LCD_DC     (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                         GPIO_OUTPUT_CLEAR | GPIO_PORTE | GPIO_PIN13)

#define GPIO_LCD_CS     (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                         GPIO_OUTPUT_CLEAR | GPIO_PORTE | GPIO_PIN11)

#define GPIO_LCD_LED     (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                          GPIO_OUTPUT_CLEAR | GPIO_PORTE | GPIO_PIN10)

/* Morse Micro HaLow module (Quectel FGH100M) on SPI1
 *
 *   PA4 - CS       GPIO output, idle high
 *   PA2 - RESET_N  GPIO output, held low (in reset) at boot
 *   PA3 - WAKE     GPIO output, active high
 *   PA1 - SPI_IRQ  GPIO input, active low, EXTI1
 *   PA0 - BUSY     GPIO input, active high, EXTI0
 */

#define GPIO_HALOW_CS    (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_100MHz | \
                          GPIO_OUTPUT_SET | GPIO_PORTA | GPIO_PIN4)
#define GPIO_HALOW_RESET (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                          GPIO_OUTPUT_CLEAR | GPIO_PORTA | GPIO_PIN2)
#define GPIO_HALOW_WAKE  (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                          GPIO_OUTPUT_CLEAR | GPIO_PORTA | GPIO_PIN3)
#define GPIO_HALOW_IRQ   (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                          GPIO_PORTA | GPIO_PIN1)
#define GPIO_HALOW_BUSY  (GPIO_INPUT | GPIO_PULLDOWN | GPIO_EXTI | \
                          GPIO_PORTA | GPIO_PIN0)

/* IIS3DWB10IS vibration sensor on SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI)
 *
 *   PC4 - CS       GPIO output, idle high
 *   PC5 - INT1     GPIO input, FIFO watermark, active high, EXTI5
 *
 * The pull-down holds INT1 low while the pin is open-drain, before the
 * driver configures it.
 */

#define GPIO_IIS3DWB10IS_CS   (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_25MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTC | GPIO_PIN4)
#define GPIO_IIS3DWB10IS_INT1 (GPIO_INPUT | GPIO_PULLDOWN | GPIO_EXTI | \
                               GPIO_PORTC | GPIO_PIN5)

#define IIS3DWB10IS_SPI_BUS   1

/* Wi-Fi co-processor (esp-hosted protocol) on SPI2
 *
 *   PB12 - CS          GPIO output, idle high
 *   PD8  - RESET       GPIO output, the co-processor restarts on the rising
 *                      edge: the line rests high
 *   PD9  - DATA READY  GPIO input, active high, EXTI9
 *   PD10 - HANDSHAKE   GPIO input, active high, EXTI10
 *
 * The co-processor releases its outputs during a reset: the pull-downs keep
 * the two inputs inactive meanwhile.
 */

#define GPIO_ESP_HOSTED_CS        (GPIO_OUTPUT | GPIO_PUSHPULL | \
                                   GPIO_SPEED_100MHz | GPIO_OUTPUT_SET | \
                                   GPIO_PORTB | GPIO_PIN12)
#define GPIO_ESP_HOSTED_RESET     (GPIO_OUTPUT | GPIO_PUSHPULL | \
                                   GPIO_SPEED_2MHz | GPIO_OUTPUT_SET | \
                                   GPIO_PORTD | GPIO_PIN8)
#define GPIO_ESP_HOSTED_DATAREADY (GPIO_INPUT | GPIO_PULLDOWN | GPIO_EXTI | \
                                   GPIO_PORTD | GPIO_PIN9)
#define GPIO_ESP_HOSTED_HANDSHAKE (GPIO_INPUT | GPIO_PULLDOWN | GPIO_EXTI | \
                                   GPIO_PORTD | GPIO_PIN10)

/* SD Card
 *
 * PD4  Card detected pin
 */

#if defined(CONFIG_STM32_SDMMC1)
#  define HAVE_SDIO
#endif

#if defined(CONFIG_DISABLE_MOUNTPOINT) || !defined(CONFIG_MMCSD_SDIO)
#  undef HAVE_SDIO
#endif

/* The Wi-Fi co-processor takes the bus of the SD card */

#ifdef CONFIG_WL_ESP_HOSTED_SDIO
#  undef HAVE_SDIO
#endif

#define GPIO_SDIO_NCD     (GPIO_INPUT|GPIO_FLOAT|GPIO_EXTI|GPIO_PORTD|GPIO_PIN4) /* PD4 */

#define SDIO_SLOTNO        0
#define SDIO_MINOR         0

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_spidev_initialize
 *
 * Description:
 *   Called to configure SPI chip select GPIO pins for the Mikroe Clicker2
 *   STM32 board.
 *
 ****************************************************************************/

void weak_function stm32_spidev_initialize(void);

/****************************************************************************
 * Name: stm32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 ****************************************************************************/

int stm32_bringup(void);

#ifdef CONFIG_IEEE80211_MORSE
int stm32_morse_initialize(void);
#endif

#ifdef CONFIG_WL_ESP_HOSTED
int stm32_esp_hosted_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_iis3dwb10is_initialize
 *
 * Description:
 *   Register the IIS3DWB10IS vibration sensor as /dev/uorb/sensor_accel0.
 *
 ****************************************************************************/

#ifdef CONFIG_SENSORS_IIS3DWB10IS
int stm32_iis3dwb10is_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_dma_alloc_init
 *
 * Description:
 *   Called to create a FAT DMA allocator.
 *
 * Returned Value:
 *   0 on success or -ENOMEM
 *
 ****************************************************************************/

#if defined (CONFIG_FAT_DMAMEMORY)
int stm32_dma_alloc_init(void);
#endif

/****************************************************************************
 * Name: stm32_sdio_initialize
 *
 * Description:
 *   Initialize SDIO-based MMC/SD card support.
 *
 ****************************************************************************/

#ifdef HAVE_SDIO
int stm32_sdio_initialize(void);
#endif

#endif /* __BOARDS_ARM_STM32H7_WEACT_STM32H743_SRC_WEACT_STM32H743_H */
