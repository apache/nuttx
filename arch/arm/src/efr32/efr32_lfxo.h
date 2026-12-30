/****************************************************************************
 * arch/arm/src/efr32/efr32_lfxo.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_LFXO_H
#define __ARCH_ARM_SRC_EFR32_EFR32_LFXO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: efr32_lfxo_start
 *
 * Description:
 *   Start the LFXO with the 32.768 kHz crystal of the board, tuned by
 *   CONFIG_EFR32_LFXO_CTUNE and CONFIG_EFR32_LFXO_GAIN, and wait until it
 *   is ready (about 0.15 seconds).  The LFXO is then kept running.  Return
 *   at once if it already runs with these settings, because a software or
 *   watchdog reset does not stop it.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the crystal does not start, and
 *   then the LFXO is off.
 *
 ****************************************************************************/

int efr32_lfxo_start(void);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_LFXO_H */
