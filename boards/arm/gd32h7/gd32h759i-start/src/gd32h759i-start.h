/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32h759i-start.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H759I_START_SRC_GD32H759I_START_H
#define __BOARDS_ARM_GD32H7_GD32H759I_START_SRC_GD32H759I_START_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Chip select of the SD card on SPI3: PE11 (Arduino D10), active low */

#define GPIO_SPI3_CS_SD (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                         GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_E | \
                         GPIO_CFG_PIN_11)

/* LEDs: PC9 to PC12, active high (schematic page 2) */

#define GPIO_LED1   (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                     GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                     GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                     GPIO_CFG_PIN_9)
#define GPIO_LED2   (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                     GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                     GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                     GPIO_CFG_PIN_10)
#define GPIO_LED3   (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                     GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                     GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                     GPIO_CFG_PIN_11)
#define GPIO_LED4   (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                     GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                     GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                     GPIO_CFG_PIN_12)

/* Key K2: PD15, low when pressed, external pull-up (schematic page 2) */

#define GPIO_KEY_K2 (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                     GPIO_CFG_EXTI | GPIO_CFG_PORT_D | GPIO_CFG_PIN_15)

/* USBHS0 VBUS: PB13 drives the enable input of the SP2526A power switch
 * U5 (active high, 10 k pull-down; schematic page 7).  Off at reset.
 */

#define GPIO_USBHS0_VBUS (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                          GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                          GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_B | \
                          GPIO_CFG_PIN_13)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization.
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library through board_app_initialize().
 *
 ****************************************************************************/

int gd32_bringup(void);

/****************************************************************************
 * Name: gd32_usbhost_setup
 *
 * Description:
 *   Register the USB host class drivers, initialize the USBHS0 host
 *   controller and start the thread that waits for connections.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_USBHS0) && defined(CONFIG_USBHOST)
int gd32_usbhost_setup(void);
#endif

/****************************************************************************
 * Name: gd32_pwm_setup
 *
 * Description:
 *   Register the PWM devices of the board (/dev/pwm0: TIMER2).
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_PWM
int gd32_pwm_setup(void);
#endif

/****************************************************************************
 * Name: gd32_adc_setup
 *
 * Description:
 *   Register /dev/adc0: ADC0 converting IN2 (PF11) and IN6 (PF12).
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ADC0
int gd32_adc_setup(void);
#endif

/****************************************************************************
 * Name: gd32_dac_setup
 *
 * Description:
 *   Register /dev/dac0: DAC0 OUT0 (PA4) and OUT1 (PA5).
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_DAC0
int gd32_dac_setup(void);
#endif

/****************************************************************************
 * Name: gd32_spi_setup
 *
 * Description:
 *   Initialize SPI3 on the Arduino header and register the SD card slot
 *   on it (CONFIG_MMCSD_SPI) as /dev/mmcsd0.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_SPI3
int gd32_spi_setup(void);
#endif

/****************************************************************************
 * Name: gd32_dma_alloc_init
 *
 * Description:
 *   Create the pool of cache-line aligned sector buffers that the FAT file
 *   system takes with CONFIG_FAT_DMAMEMORY.
 *
 ****************************************************************************/

#ifdef CONFIG_FAT_DMAMEMORY
int gd32_dma_alloc_init(void);
#endif

/****************************************************************************
 * Name: gd32_sdio_setup
 *
 * Description:
 *   Initialize SDIO1 and register the SD card slot on it as /dev/mmcsd0,
 *   or /dev/mmcsd1 when the SD card on SPI3 is also enabled.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO1) && defined(CONFIG_MMCSD_SDIO)
int gd32_sdio_setup(void);
#endif

/****************************************************************************
 * Name: gd32_i2s_setup
 *
 * Description:
 *   Initialize I2S5 and register it as /dev/audio/pcm0 (CONFIG_AUDIO_I2S)
 *   and /dev/i2schar0 (CONFIG_AUDIO_I2SCHAR).
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_I2S5
int gd32_i2s_setup(void);
#endif

/****************************************************************************
 * Name: gd32_ospi_setup
 *
 * Description:
 *   Initialize the quad SPI NOR flash on OSPI0: register it as
 *   /dev/qspiflash and mount it as LittleFS on /flash, or map it at
 *   0x90000000 with CONFIG_GD32H759I_START_OSPI_MEMMAP.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25)
int gd32_ospi_setup(void);
#endif

/****************************************************************************
 * Name: gd32_ospimmap_initialize
 *
 * Description:
 *   Once the flash is mapped in memory, take the length of the logo and
 *   print it, both read in place at 0x90000000.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H759I_START_OSPI_LOGO
int gd32_ospimmap_initialize(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_GD32H7_GD32H759I_START_SRC_GD32H759I_START_H */
