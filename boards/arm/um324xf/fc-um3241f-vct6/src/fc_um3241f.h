/****************************************************************************
 * boards/arm/um324xf/fc-um3241f-vct6/src/fc_um3241f.h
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

#ifndef __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_SRC_FC_UM3241F_H
#define __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_SRC_FC_UM3241F_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <stdint.h>
#include <stdbool.h>

#include "um324xf_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define FC_PROCFS_MOUNTPOINT "/proc"
#define FC_FLASH_MOUNTPOINT  "/data"

/* Status LEDs (active-low: anodes to 3V3, cathodes to PC4 / PC5) */

#define GPIO_LED_BLUE  (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                        GPIO_OUTPUT_SET | GPIO_PORTC | GPIO_PIN4)
#define GPIO_LED_GREEN (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                        GPIO_OUTPUT_SET | GPIO_PORTC | GPIO_PIN5)

/* PB7 is PCB-strapped to PB6 (UART0_TX); keep PB7 floating high-Z input */

#define GPIO_PB7_STRAP (GPIO_INPUT | GPIO_FLOAT | GPIO_PORTB | GPIO_PIN7)

/* SPI Chip-Select Pins (active-low) */

#define GPIO_SPI0_CS_OSD      (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTA | GPIO_PIN4)
#define GPIO_SPI1_CS_W25Q128  (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTC | GPIO_PIN15)
#define GPIO_SPI2_CS_ICM42688 (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTC | GPIO_PIN14)
#define GPIO_SPI3_CS_W25Q32   (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTE | GPIO_PIN4)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

int um324xf_bringup(void);

#ifdef CONFIG_SPI
void um324xf_spidev_initialize(void);
#endif

#ifdef CONFIG_UM324XF_USBDEV
void um324xf_usbdev_boardinit(void);
#endif

#endif /* __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_SRC_FC_UM3241F_H */
