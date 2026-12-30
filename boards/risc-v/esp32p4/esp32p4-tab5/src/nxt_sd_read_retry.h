/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/nxt_sd_read_retry.h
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

#ifndef __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_NXT_SD_READ_RETRY_H
#define __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_NXT_SD_READ_RETRY_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

/* One recovery attempt for the observed early single-block READ fault.
 * This gate alone does not permit a retry: caller must stop the IDMAC,
 * verify quiescence, then confirm a clean CMD13 READY/TRAN response.
 * Never retry a write, partial transfer, CRC error or unknown DMA fault.
 */

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxt_sd_read_retry_eligible
 *
 * Description:
 *   Classify a stalled single-block read for one retry.
 *
 * Input Parameters:
 *   attempted - Previous retry flag
 *   single_read - Single-block read flag
 *   accepted - Command acceptance flag
 *   events - Controller events
 *   dma - IDMAC status
 *   ciu - Card interface byte count
 *   biu - Bus interface byte count
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static inline bool nxt_sd_read_retry_eligible(bool attempted,
                                              bool single_read,
                                              bool accepted,
                                              uint32_t events, uint32_t dma,
                                              uint32_t ciu, uint32_t biu)
{
  return !attempted && single_read && accepted && !events &&
         dma == UINT32_C(0x210) && !ciu && !biu;
}

/****************************************************************************
 * Name: nxt_sd_read_retry_ready
 *
 * Description:
 *   Check idle and card status before retrying the read.
 *
 * Input Parameters:
 *   fault_locked - Persistent controller failure flag
 *   quiescent - Controller idle flag
 *   status_result - Card status command result
 *   r1 - Card status word
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static inline bool nxt_sd_read_retry_ready(bool fault_locked,
                                           bool quiescent,
                                           int status_result, uint32_t r1)
{
  return !fault_locked && quiescent && status_result == 0 &&
         (r1 & UINT32_C(0x1f00)) == UINT32_C(0x0900);
}

#endif /* __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_NXT_SD_READ_RETRY_H */
