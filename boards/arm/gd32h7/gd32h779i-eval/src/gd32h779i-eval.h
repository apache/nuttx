/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32h779i-eval.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H779I_EVAL_SRC_GD32H779I_EVAL_H
#define __BOARDS_ARM_GD32H7_GD32H779I_EVAL_SRC_GD32H779I_EVAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_GD32H7_EXMC_SDRAM) && !defined(CONFIG_GD32H7_DCI) && \
    (defined(CONFIG_GD32H7_I2C2) || defined(CONFIG_GD32H7_SDIO0))
#  error "The SDRAM uses the pins of I2C2 (PH8) and SDIO0 (PC11)"
#endif

#if defined(CONFIG_GD32H7_DCI) && \
    (defined(CONFIG_GD32H7_SDIO0) || defined(CONFIG_GD32H7_OSPI0) || \
     defined(CONFIG_GD32H7_USART0))
#  error "The camera uses pins of SDIO0 (PC8), OSPI0 (PB6) and USART0 (PA10)"
#endif

#if defined(CONFIG_GD32H7_TLI) && defined(CONFIG_GD32H7_OSPI0)
#  error "The LCD uses a pin of OSPI0 (PD6)"
#endif

#if defined(CONFIG_GD32H7_TLI) && defined(CONFIG_GD32H7_USART0)
#  error "The LCD uses the TX pin of USART0 (PA9): use the USB console"
#endif

#if defined(CONFIG_GD32H7_EXMC_SDRAM) && defined(CONFIG_GD32H7_USBHS1)
#  error "The SDRAM uses the DP pin of USBHS1 (PB15)"
#endif

#if defined(CONFIG_GD32H7_TLI) && defined(CONFIG_USBHOST)
#  error "The LCD uses the pins of the VBUS switch (PA6 and PB10)"
#endif

#if defined(CONFIG_GD32H7_EXMC_SDRAM) && defined(CONFIG_GD32H7_CAN)
#  error "The SDRAM uses the pins of CAN0 (PH13, PH14) and CAN2 (PF6, PF7)"
#endif

#if defined(CONFIG_GD32H7_DCI) && defined(CONFIG_GD32H7_CAN0)
#  error "The camera uses the RX pin of CAN0 (PH14)"
#endif

#if defined(CONFIG_GD32H7_TLI) && defined(CONFIG_GD32H7_CAN1)
#  error "The LCD uses the RX pin of CAN1 (PB5)"
#endif

#if defined(CONFIG_INPUT_GT9XX) && defined(CONFIG_ARCH_BUTTONS)
#  error "The touch panel uses the pin of the Wakeup key (PA0)"
#endif

#if defined(CONFIG_GD32H7_DAC0_OUT0) && defined(CONFIG_GD32H7_DCI)
#  error "The camera uses the pin of DAC0 OUT0 (PA4)"
#endif

#if defined(CONFIG_GD32H7_DAC0_OUT1) && defined(CONFIG_GD32H7_TLI)
#  error "The LCD uses the pin of DAC0 OUT1 (PA5)"
#endif

#if defined(CONFIG_GD32H7_ADC1) && defined(CONFIG_GD32H7_TLI)
#  error "The LCD uses the pin of ADC1 IN19 (PA5)"
#endif

/* LEDs: LED1 on PE2 and LED2 on PH7, active high (schematic V1.0, page
 * 18).  PH7 is also the I2C2 SCL line: JP19 selects the LED (1-2) or the
 * I2C bus (2-3).
 */

#define GPIO_LED1       (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                         GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_E | \
                         GPIO_CFG_PIN_2)
#define GPIO_LED2       (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                         GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_H | \
                         GPIO_CFG_PIN_7)

/* Keys (schematic V1.0, page 18), with external resistors:
 *
 *   K2 Wakeup  PA0   high when pressed  (JP26 2-3)
 *   K3 Tamper  PC13  low when pressed
 *   K4 User    PF8   low when pressed   (JP61 2-3)
 */

#define GPIO_KEY_WAKEUP (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                         GPIO_CFG_EXTI | GPIO_CFG_PORT_A | GPIO_CFG_PIN_0)
#define GPIO_KEY_TAMPER (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                         GPIO_CFG_EXTI | GPIO_CFG_PORT_C | GPIO_CFG_PIN_13)
#define GPIO_KEY_USER   (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                         GPIO_CFG_EXTI | GPIO_CFG_PORT_F | GPIO_CFG_PIN_8)

/* RESET of the esp-hosted Wi-Fi co-processor on PB8 (extension header JP10,
 * pin 33), high when idle.  PB8 is also the LCD data line B6.
 */

#define GPIO_ESP_HOSTED_RESET (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                               GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                               GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_B | \
                               GPIO_CFG_PIN_8)

/* LCD backlight on PC4 (JP28 1-2), active high */

#define GPIO_LCD_BACKLIGHT (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                            GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                            GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_C | \
                            GPIO_CFG_PIN_4)

/* GT911 touch controller of the LCD module, on the pins that the schematic
 * names after SPI5: SDA on PG14 (JP23 1-2), SCL on PG12 (JP24 1-2), INT on
 * PG13 (JP25 1-2) and RST on PA0 (JP26 1-2).  INT is driven low during the
 * reset to select the I2C address 0x5d.
 */

#define GPIO_TOUCH_SCL  (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_OD | \
                         GPIO_CFG_PUPD_PULLUP | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_G | \
                         GPIO_CFG_PIN_12)
#define GPIO_TOUCH_SDA  (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_OD | \
                         GPIO_CFG_PUPD_PULLUP | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_G | \
                         GPIO_CFG_PIN_14)
#define GPIO_TOUCH_INT  (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                         GPIO_CFG_EXTI | GPIO_CFG_PORT_G | \
                         GPIO_CFG_PIN_13)
#define GPIO_TOUCH_INT_LOW (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                            GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                            GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_G | \
                            GPIO_CFG_PIN_13)
#define GPIO_TOUCH_RST  (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                         GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                         GPIO_CFG_PIN_0)

/* VBUS of the USB host port: the enable inputs of the SP2526A power switch
 * U8, active high.  PA6 (JP50 2-3) is the one of the USB0 connector (CN2)
 * and PB10 (JP51 2-3) the one of the USB1 connector (CN3).
 */

#ifdef CONFIG_GD32H7_USBHOST_USBHS1
#  define GPIO_USBHOST_VBUS (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                             GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                             GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_B | \
                             GPIO_CFG_PIN_10)
#else
#  define GPIO_USBHOST_VBUS (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                             GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                             GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                             GPIO_CFG_PIN_6)
#endif

/* RESET# of the octal NOR flash on PC5 (JP72 2-3), active low */

#define GPIO_OSPI_RESET (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                         GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                         GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                         GPIO_CFG_PIN_5)

/* Chip select of the GD25Q16 flash on SPI5: PA0, active low (JP26 1-2) */

#define GPIO_SPI5_CS_FLASH (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                            GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_60MHZ | \
                            GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_A | \
                            GPIO_CFG_PIN_0)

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
 * Name: gd32_reset_cause_latch
 *
 * Description:
 *   Save and clear the reset flags, at the start of the bring-up.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARDCTL_RESET_CAUSE
void gd32_reset_cause_latch(void);
#endif

/****************************************************************************
 * Name: gd32_sdio_setup
 *
 * Description:
 *   Initialize SDIO0 and register the micro SD socket on it as
 *   /dev/mmcsd0.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO0) && defined(CONFIG_MMCSD_SDIO)
int gd32_sdio_setup(void);
#endif

/****************************************************************************
 * Name: gd32_ospi_setup
 *
 * Description:
 *   Register the GD25X512ME octal NOR flash on OSPI0 as /dev/ospiflash, and
 *   mount it on /flash if it holds a LittleFS file system.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25X512ME)
int gd32_ospi_setup(void);
#endif

/****************************************************************************
 * Name: gd32_touchscreen_initialize
 *
 * Description:
 *   Reset the GT911 touch controller of the LCD module and register it as
 *   /dev/input0.
 *
 ****************************************************************************/

#ifdef CONFIG_INPUT_GT9XX
int gd32_touchscreen_initialize(void);
#endif

/****************************************************************************
 * Name: gd32_camera_setup
 *
 * Description:
 *   Start the clock of the OV2640 camera module and register it on the DCI
 *   as /dev/video.
 *
 * Input Parameters:
 *   i2c - The I2C2 bus
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_DCI) && defined(CONFIG_VIDEO_OV2640_SENSOR)
struct i2c_master_s;
int gd32_camera_setup(struct i2c_master_s *i2c);
#endif

/****************************************************************************
 * Name: gd32_usbhost_setup
 *
 * Description:
 *   Register the USB host class drivers, initialize the USB host controller
 *   and start the thread that waits for connections.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_USBHS) && defined(CONFIG_USBHOST)
int gd32_usbhost_setup(void);
#endif

/****************************************************************************
 * Name: gd32_adc_setup
 *
 * Description:
 *   Register /dev/adc0: ADC2 converting IN0 (PC2_C, trimmer VR1) and IN1
 *   (PC3_C, extension header JP7), and /dev/adc1: ADC1 converting IN19
 *   (PA5, extension header JP8), VREFINT and VBAT / 4.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_ADC1) || defined(CONFIG_GD32H7_ADC2)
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
 *   Initialize SPI5 and register the GD25Q16 flash on it as /dev/spiflash.
 *   With CONFIG_FS_LITTLEFS the flash is also mounted on /flash, and
 *   formatted if it has no LittleFS file system.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_SPI5
int gd32_spi_setup(void);
#endif

/****************************************************************************
 * Name: gd32_i2s_setup
 *
 * Description:
 *   Initialize I2S1 and the CS4344 DAC of the headphone jack J2 as
 *   /dev/audio/pcm0.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_I2S1) && defined(CONFIG_AUDIO_CS4344)
int gd32_i2s_setup(void);
#endif

/****************************************************************************
 * Name: gd32_sai_setup
 *
 * Description:
 *   Initialize SAI1 and the CS4344 DAC of the headphone jack J3 as
 *   /dev/audio/pcm1.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SAI1) && defined(CONFIG_AUDIO_CS4344)
int gd32_sai_setup(void);
#endif

/****************************************************************************
 * Name: gd32_hpdf_setup
 *
 * Description:
 *   Initialize the HPDF with the PDM microphones U11 and U12 as
 *   /dev/audio/pcm_in0.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_HPDF) && defined(CONFIG_AUDIO_I2S)
int gd32_hpdf_setup(void);
#endif

/****************************************************************************
 * Name: gd32_esp_hosted_initialize
 *
 * Description:
 *   Configure the RESET line of the Wi-Fi co-processor and register its
 *   network driver on UART6.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_WL_ESP_HOSTED_UART
int gd32_esp_hosted_initialize(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_GD32H7_GD32H779I_EVAL_SRC_GD32H779I_EVAL_H */
