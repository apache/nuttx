/****************************************************************************
 * boards/tricore/tc4x/a3g-tc4d7-lite/src/tc4d7.h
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

#ifndef __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_H
#define __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* User LEDs LED1 on P03.9 and LED2 on P03.10, on when low */

#define LED_PORT         3
#define LED1_PIN         9
#define LED2_PIN         10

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
 * Name: tc4d7_bringup
 *
 * Description:
 *   Bring up board features
 *
 ****************************************************************************/

#if defined(CONFIG_BOARDCTL) || defined(CONFIG_BOARD_LATE_INITIALIZE)
int tc4d7_bringup(void);
#endif

/****************************************************************************
 * Name: tc4d7_ethernet_initialize
 *
 * Description:
 *   Set up the RMII pins, the GETH and the PHY of the Ethernet
 *
 ****************************************************************************/

#ifdef CONFIG_TC4X_GETH
int tc4d7_ethernet_initialize(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_H */
