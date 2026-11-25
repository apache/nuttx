/****************************************************************************
 * drivers/net/phy/nxp/tja1120_fw.h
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

#ifndef __DRIVERS_NET_PHY_NXP_TJA1120_FW_H
#define __DRIVERS_NET_PHY_NXP_TJA1120_FW_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <stddef.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One MMD write in an initialization/errata sequence.  The device address
 * is stored per entry because TJA1120 sequences span MMD1 and MMD30.
 */

struct tja1120_mmd_reg_s
{
  uint8_t  devad;    /* 1 = PMA/PMD, 3 = PCS, 30 = NXP vendor */
  uint16_t reg;
  uint16_t value;
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* SJA1110 rev B workaround: enable write access to MDIO_MMD_PMAPMD.
 * Not described in the TJA1120 datasheet; gated by Kconfig.
 */

extern const struct tja1120_mmd_reg_s g_tja1120_sja1110_unlock[];
extern const size_t g_tja1120_sja1110_unlock_len;

/* ES silicon errata sequences (ES_TJA1120/1121 Rev.1.0, Section 3.1/3.2). */

extern const struct tja1120_mmd_reg_s g_tja1120_errata_nomacsec[];
extern const size_t g_tja1120_errata_nomacsec_len;

extern const struct tja1120_mmd_reg_s g_tja1120_errata_macsec[];
extern const size_t g_tja1120_errata_macsec_len;

#ifdef __cplusplus
}
#endif

#endif /* __DRIVERS_NET_PHY_NXP_TJA1120_FW_H */
