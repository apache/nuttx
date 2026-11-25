/****************************************************************************
 * drivers/net/phy/nxp/tja1120_fw.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "tja1120.h"
#include "tja1120_fw.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* SJA1110 rev B workaround.  Register writes are facts from the workaround
 * description; the table layout is local to this driver.
 */

const struct tja1120_mmd_reg_s g_tja1120_sja1110_unlock[] =
{
  { TJA1120_MMD_VEND1, 0x01f8, 1 },
  { TJA1120_MMD_VEND1, 0x01f9, 2 },
};

const size_t g_tja1120_sja1110_unlock_len =
  sizeof(g_tja1120_sja1110_unlock) /
  sizeof(g_tja1120_sja1110_unlock[0]);

/* TJA1120/TJA1121 ES errata, no MACsec (ES_TJA1120/1121 Rev.1.0 §3.1). */

const struct tja1120_mmd_reg_s g_tja1120_errata_nomacsec[] =
{
  { TJA1120_MMD_VEND1, 0x01f8, 0x4b95 },
  { TJA1120_MMD_VEND1, 0x01f9, 0xf3cd },
  { TJA1120_MMD_VEND1, 0x0476, 0x58a0 },
  { TJA1120_MMD_PMA,   0x8921, 0x0a3a },
  { TJA1120_MMD_PMA,   0x89f1, 0x16c1 },
  { TJA1120_MMD_VEND1, 0x01f8, 0x0000 },
  { TJA1120_MMD_VEND1, 0x01f9, 0x0000 },
};

const size_t g_tja1120_errata_nomacsec_len =
  sizeof(g_tja1120_errata_nomacsec) /
  sizeof(g_tja1120_errata_nomacsec[0]);

/* TJA1120/TJA1121 ES errata, with MACsec (ES_TJA1120/1121 Rev.1.0 §3.1). */

const struct tja1120_mmd_reg_s g_tja1120_errata_macsec[] =
{
  { TJA1120_MMD_VEND1, 0x01f8, 0x89c7 },
  { TJA1120_MMD_VEND1, 0x01f9, 0x0893 },
  { TJA1120_MMD_VEND1, 0x0476, 0x58a0 },
  { TJA1120_MMD_PMA,   0x8921, 0x0a3a },
  { TJA1120_MMD_PMA,   0x89f1, 0x16c1 },
  { TJA1120_MMD_VEND1, 0x01f8, 0x0000 },
  { TJA1120_MMD_VEND1, 0x01f9, 0x0000 },
};

const size_t g_tja1120_errata_macsec_len =
  sizeof(g_tja1120_errata_macsec) /
  sizeof(g_tja1120_errata_macsec[0]);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* This file only provides the TJA1120 errata/unlock register sequences;
 * there are no functions defined here.
 */
