/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_ospi.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_OSPI_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_OSPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/spi/qspi.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board provides, in board.h, the pins of OSPI0 as OSPIM port 0
 * signals, chosen among the GPIO_OSPIM_P0_*_Pxy definitions of the pinmap:
 *
 *   GPIO_OSPI0_SCK, GPIO_OSPI0_CSN, GPIO_OSPI0_IO0 .. GPIO_OSPI0_IO3
 *   GPIO_OSPI0_IO4 .. GPIO_OSPI0_IO7 with CONFIG_GD32H7_OSPI0_OCTAL
 *
 * The OSPI kernel clock is the AHB clock, BOARD_HCLK_FREQUENCY.
 */

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_ospi_initialize
 *
 * Description:
 *   Initialize an OSPI controller as a QSPI controller (indirect mode,
 *   polled) and return the lower half for the NOR flash drivers.  OSPI0
 *   is routed to OSPIM port 0.
 *
 * Input Parameters:
 *   intf - Interface number, 0 for OSPI0
 *
 * Returned Value:
 *   The QSPI device on success, NULL on failure
 *
 ****************************************************************************/

struct qspi_dev_s *gd32_ospi_initialize(int intf);

/****************************************************************************
 * Name: gd32_ospi_enter_memorymapped
 *
 * Description:
 *   Put the controller into memory-mapped mode: the memory is read in
 *   place through its window (0x90000000 for OSPI0), read-only, up to
 *   CONFIG_GD32H7_OSPI0_SIZE_LOG2.  The QSPI command and memory operations
 *   fail with -EBUSY until gd32_ospi_exit_memorymapped().  The window is
 *   opened in the MPU (normal memory, write-through, not executable) and
 *   the D-cache is cleaned and invalidated, so data programmed since an
 *   earlier memory-mapped session is seen.
 *
 *   The controller has no timeout counter: after an access CSN stays low
 *   until the next access or until the mode is left.
 *
 * Input Parameters:
 *   dev     - QSPI device
 *   meminfo - The read transfer used to fetch the memory (flags, cmd,
 *             addrlen and dummies)
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure
 *
 ****************************************************************************/

int gd32_ospi_enter_memorymapped(struct qspi_dev_s *dev,
                                 const struct qspi_meminfo_s *meminfo);

/****************************************************************************
 * Name: gd32_ospi_exit_memorymapped
 *
 * Description:
 *   Take the controller out of memory-mapped mode.  The window is closed
 *   in the MPU, then the controller is reset through the RCU and set up
 *   again, because the memory-mapped mode cannot be stopped otherwise.
 *   Nothing may access the window at the same time.
 *
 * Input Parameters:
 *   dev - QSPI device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void gd32_ospi_exit_memorymapped(struct qspi_dev_s *dev);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_OSPI_H */
