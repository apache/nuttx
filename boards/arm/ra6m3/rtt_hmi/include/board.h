/****************************************************************************
 * boards/arm/ra6m3/rtt_hmi/include/board.h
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

#ifndef __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H
#define __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************/

/* This is the canonical configuration:
 *   System Clock source      : PLL, 24 MHz XTAL / 2 x 20
 *   PLL(Hz)                  : 240000000
 *   ICLK(Hz)                 : 120000000
 *   PCLKA(Hz)                : 120000000 (SCI baud clock)
 *   PCLKB(Hz)                : 60000000
 *   PCLKC(Hz)                : 60000000
 *   PCLKD(Hz)                : 120000000
 *   FCLK(Hz)                 : 60000000
 */

/* Clock selection HOCO, MOCO, LOCO, MAIN OSC, PLL.
 * SCKSCR.CKSEL codes: 1 = MOCO, 3 = MAIN OSC, 5 = PLL.
 */

#define RA_CKSEL  5

#define RA_ICK_DIV       (1 << 24) /* SCKDIVCR.ICK: /2 -> ICLK 120 MHz */
#define RA_ICLK_FREQUENCY  120000000
#define RA_FCK_DIV       (2 << 28) /* SCKDIVCR.FCK: /4 -> FCLK 60 MHz */
#define RA_FCK_FREQUENCY  60000000
#define RA_PCKA_DIV      (1 << 12) /* SCKDIVCR.PCKA: /2 -> PCLKA 120 MHz */
#define RA_PCKA_FREQUENCY  120000000
#define RA_PCKB_DIV      (2 <<  8) /* SCKDIVCR.PCKB: /4 -> PCLKB 60 MHz */
#define RA_PCKB_FREQUENCY  60000000
#define RA_PCKC_DIV      (2 <<  4) /* SCKDIVCR.PCKC: /4 -> PCLKC 60 MHz */
#define RA_PCKC_FREQUENCY  60000000
#define RA_PCKD_DIV      (1 <<  0) /* SCKDIVCR.PCKD: /2 -> PCLKD 120 MHz */
#define RA_PCKD_FREQUENCY  120000000

/* Alternate function pin selections */

#define GPIO_SCI9_RX   GPIO_RXD9_MISO9_SCL9_1  /* P110 */
#define GPIO_SCI9_TX   GPIO_TXD9_MOSI9_SDA9_1  /* P109 */

/* ID_CODE */

#define IDCODE1   0xFFFFFFFF
#define IDCODE2   0xFFFFFFFF
#define IDCODE3   0xFFFFFFFF
#define IDCODE4   0xFFFFFFFF

#endif /* __BOARDS_ARM_RA6M3_RTT_HMI_INCLUDE_BOARD_H */
