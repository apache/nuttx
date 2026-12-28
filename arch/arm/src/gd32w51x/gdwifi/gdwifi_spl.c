/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_spl.c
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

/* The parts of the GigaDevice standard peripheral library that the SDK
 * sources of the Wi-Fi use (bsp_gd32w51x.c, bsp_wlan.c, rf_efuse.c).
 *
 * They are built through this file because their names (gd32w51x_dma.c,
 * gd32w51x_rtc.c, ...) are those of NuttX drivers: in libarch.a, where
 * members are named after the object file, one would replace the other.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/irq.h>

/* The clock and reset functions of the library change a register that NuttX
 * drivers in other tasks change too, and do not protect it: the CAU, HAU,
 * PKCAU and TRNG clocks are in the same one.
 */

#define rcu_periph_clock_enable   spl_rcu_clock_enable
#define rcu_periph_clock_disable  spl_rcu_clock_disable
#define rcu_periph_reset_enable   spl_rcu_reset_enable
#define rcu_periph_reset_disable  spl_rcu_reset_disable
#include "gd32w51x_rcu.c"
#undef rcu_periph_clock_enable
#undef rcu_periph_clock_disable
#undef rcu_periph_reset_enable
#undef rcu_periph_reset_disable

void rcu_periph_clock_enable(rcu_periph_enum periph);
void rcu_periph_clock_disable(rcu_periph_enum periph);
void rcu_periph_reset_enable(rcu_periph_reset_enum periph_reset);
void rcu_periph_reset_disable(rcu_periph_reset_enum periph_reset);

#include "gd32w51x_pmu.c"
#include "gd32w51x_cau.c"
#include "gd32w51x_cau_aes.c"
#include "gd32w51x_hau.c"
#include "gd32w51x_hau_sha_md5.c"
#include "gd32w51x_misc.c"
#include "gd32w51x_rtc.c"
#include "gd32w51x_exti.c"
#include "gd32w51x_dma.c"

/* The efuse controller is shared with the efuse device of NuttX: the two
 * entry points of the library take its lock.
 */

#ifdef CONFIG_GD32W51X_EFUSE
#  define SPL_STATUS   ErrStatus
#  define efuse_read   spl_efuse_read
#  define efuse_write  spl_efuse_write
#endif
#include "gd32w51x_efuse.c"
#undef efuse_read
#undef efuse_write

#include "gd32w51x_usart.c"
#include "gd32w51x_pkcau.c"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* The others are provided by the files included above */

void rcu_periph_clock_enable(rcu_periph_enum periph)
{
  irqstate_t flags = up_irq_save();

  spl_rcu_clock_enable(periph);
  up_irq_restore(flags);
}

void rcu_periph_clock_disable(rcu_periph_enum periph)
{
  irqstate_t flags = up_irq_save();

  spl_rcu_clock_disable(periph);
  up_irq_restore(flags);
}

void rcu_periph_reset_enable(rcu_periph_reset_enum periph_reset)
{
  irqstate_t flags = up_irq_save();

  spl_rcu_reset_enable(periph_reset);
  up_irq_restore(flags);
}

void rcu_periph_reset_disable(rcu_periph_reset_enum periph_reset)
{
  irqstate_t flags = up_irq_save();

  spl_rcu_reset_disable(periph_reset);
  up_irq_restore(flags);
}

#ifdef CONFIG_GD32W51X_EFUSE

/* From the gd32w51x_efuse.h of NuttX.  The library has a header of the same
 * name, with the same register names, and that is the one included here.
 */

int gd32_efuse_lock(void);
void gd32_efuse_unlock(void);

SPL_STATUS efuse_read(uint8_t type, uint8_t offset, uint8_t size,
                      uint8_t *buf)
{
  SPL_STATUS status;

  if (gd32_efuse_lock() < 0)
    {
      return ERROR;
    }

  status = spl_efuse_read(type, offset, size, buf);
  gd32_efuse_unlock();
  return status;
}

SPL_STATUS efuse_write(uint8_t type, uint8_t offset, uint8_t size,
                       uint8_t *buf)
{
  SPL_STATUS status;

  if (gd32_efuse_lock() < 0)
    {
      return ERROR;
    }

  status = spl_efuse_write(type, offset, size, buf);
  gd32_efuse_unlock();
  return status;
}

#endif /* CONFIG_GD32W51X_EFUSE */
