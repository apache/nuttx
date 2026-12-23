/****************************************************************************
 * boards/tricore/tc4x/triboard-tc4x7-com/src/tc4x7.h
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

#ifndef __BOARDS_TRICORE_TC4X_TRIBOARD_TC4X7_COM_SRC_TC4X7_H
#define __BOARDS_TRICORE_TC4X_TRIBOARD_TC4X7_COM_SRC_TC4X7_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* TriBoard TC4X7 COM user LED connections (all blue, active LOW):
 *
 *   D402  P33.0  (SCR: P0.0)  blue  Low-active
 *   D403  P33.1  (SCR: P0.1)  blue  Low-active
 *   D404  P33.4  (SCR: P0.4)  blue  Low-active
 *   D405  P33.5  (SCR: P0.5)  blue  Low-active
 *   D406  P13.0              blue  Low-active
 *   D407  P13.1              blue  Low-active
 *   D408  P13.2              blue  Low-active
 *   D409  P13.3              blue  Low-active
 *
 *
 ****************************************************************************/

#define LED_PORT_P33     33
#define LED1_PIN         0
#define LED2_PIN         1
#define LED3_PIN         4
#define LED4_PIN         5
#define LED_PORT_P13     13
#define LED5_PIN         0
#define LED6_PIN         1
#define LED7_PIN         2
#define LED8_PIN         3

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Functions Definitions
 ****************************************************************************/

/****************************************************************************
 * Name: tc4x7_bringup
 *
 * Description:
 *   Bring up board features
 *
 ****************************************************************************/

#if defined(CONFIG_BOARDCTL) || defined(CONFIG_BOARD_LATE_INITIALIZE)
int tc4x7_bringup(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_TRICORE_TC4X_TRIBOARD_TC4X7_COM_SRC_TC4X7_H */
