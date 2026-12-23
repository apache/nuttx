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

#include <stdbool.h>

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
 * and the pins of OSPI1, among the GPIO_OSPIM_P1_*_Pxy definitions, or the
 * GPIO_OSPIM_P0_*_Pxy ones with CONFIG_GD32H7_OSPI1_PORT0:
 *
 *   GPIO_OSPI1_SCK, GPIO_OSPI1_CSN, GPIO_OSPI1_IO0 .. GPIO_OSPI1_IO3
 *   GPIO_OSPI1_IO4 .. GPIO_OSPI1_IO7 with CONFIG_GD32H7_OSPI1_OCTAL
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
 *   is routed to OSPIM port 0, OSPI1 to port 1 (or to port 0 with
 *   CONFIG_GD32H7_OSPI1_PORT0).
 *
 * Input Parameters:
 *   intf - Interface number, 0 for OSPI0, 1 for OSPI1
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
 *   place through its window (0x90000000 for OSPI0, 0x70000000 for
 *   OSPI1), read-only, up to CONFIG_GD32H7_OSPIn_SIZE_LOG2.  The QSPI
 *   command and memory operations fail with -EBUSY until
 *   gd32_ospi_exit_memorymapped().  The window is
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
 *   The reset also clears the CPDM of the controller, and the data are
 *   sampled on SCK again (see gd32_ospi_sampledelay).  Nothing may access
 *   the window at the same time.
 *
 * Input Parameters:
 *   dev - QSPI device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void gd32_ospi_exit_memorymapped(struct qspi_dev_s *dev);

/****************************************************************************
 * Name: gd32_ospi_sampledelay
 *
 * Description:
 *   Sample the read data with the SCK delayed by the CPDM in front of the
 *   OSPI (OSPI_DCFG0 RSCKDEN, with OSPI_CTL RCKDVMUX = 0), or with SCK.
 *   The CPDM must be on with a phase that the memory has been checked
 *   with (CPDMIOC_CALIBRATE, then a scan of the phases): a wrong phase
 *   reads wrong data.  While the CPDM samples its delay line (in its
 *   calibration and in each change of phase or step) its output clock
 *   stops, so the sample delay must be off then, and the first transfer
 *   with the delay after such a change reads late (2 SCK cycles measured
 *   at 30 MHz): run one transfer on SCK before turning the delay on.
 *
 *   The controller samples on SCK again after a reset (the end of the
 *   memory-mapped mode, a failed transfer), which also clears its CPDM,
 *   and after a change of the SCK frequency, for which the phase is no
 *   longer valid.
 *
 * Input Parameters:
 *   dev    - QSPI device
 *   enable - true: delayed clock of the CPDM; false: SCK
 *
 * Returned Value:
 *   Zero (OK) on success; -EBUSY in memory-mapped mode; a negated errno
 *   value on failure.
 *
 ****************************************************************************/

int gd32_ospi_sampledelay(struct qspi_dev_s *dev, bool enable);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_OSPI_H */
