/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_lpdts.c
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

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/semaphore.h>
#include <nuttx/sensors/sensor.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/gd32h7_lpdts.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_lpdts.h"

#ifdef CONFIG_GD32H7_LPDTS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The counter measures the sensor clock against PCLK4 or the LXTAL, over
 * CONFIG_GD32H7_LPDTS_SPT periods of the slower of the two.  The count
 * stands for twice the period of the sensor clock: with both references
 * the same sensor gives the same frequency only with this factor of two,
 * and with PCLK4 the count follows the APB4 divider.
 */

#define LPDTS_SPT          CONFIG_GD32H7_LPDTS_SPT

#ifdef CONFIG_GD32H7_LPDTS_LXTAL
#  define LPDTS_CFG_REF    LPDTS_CFG_REFSEL
#else
#  define LPDTS_CFG_REF    0
#endif

#define LPDTS_CFG_INIT     (LPDTS_CFG_SPT(LPDTS_SPT) | LPDTS_CFG_REF)

/* The sensor is ready 350 us after it is enabled (datasheet).  A
 * measurement takes LPDTS_SPT periods of the LXTAL at most, below 0.5 ms.
 */

#define LPDTS_READY_US     1000
#define LPDTS_TIMEOUT      MSEC2TICK(10)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_lpdts_s
{
  struct sensor_lowerhalf_s lower; /* Lower half of the sensor driver */
  sem_t    done;                   /* Posted at the end of a measurement */
  uint16_t count;                  /* Counter value of the last measurement */
  float    t0;                     /* Calibration temperature, Celsius */
  float    f0;                     /* Sensor frequency at t0, Hz */
  float    ramp;                   /* Hz per degree Celsius */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_lpdts_activate(struct sensor_lowerhalf_s *lower,
                               struct file *filep, bool enable);
static int gd32_lpdts_fetch(struct sensor_lowerhalf_s *lower,
                            struct file *filep, char *buffer,
                            size_t buflen);
static int gd32_lpdts_get_info(struct sensor_lowerhalf_s *lower,
                               struct file *filep,
                               struct sensor_device_info_s *info);
static int gd32_lpdts_interrupt(int irq, void *context, void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_lpdts_ops =
{
  .activate = gd32_lpdts_activate,
  .fetch    = gd32_lpdts_fetch,
  .get_info = gd32_lpdts_get_info,
};

static struct gd32_lpdts_s g_lpdts =
{
  .lower =
  {
    .type    = SENSOR_TYPE_TEMPERATURE,
    .nbuffer = 1,
    .ops     = &g_lpdts_ops,
  },
  .done = SEM_INITIALIZER(0),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_lpdts_calibration
 *
 * Description:
 *   Read the factory calibration: the temperature T0, the frequency of the
 *   sensor at T0 (in units of 100 Hz) and its slope (Hz per degree).
 *
 ****************************************************************************/

static int gd32_lpdts_calibration(struct gd32_lpdts_s *priv)
{
  uint32_t sdata = getreg32(GD32H7_LPDTS_SDATA);
  uint32_t ramp  = getreg32(GD32H7_LPDTS_RDATA) & LPDTS_RDATA_RCVAL_MASK;

  switch (sdata & LPDTS_SDATA_VAL_MASK)
    {
      case LPDTS_SDATA_VAL_25C:
        priv->t0 = 25.0f;
        break;

      case LPDTS_SDATA_VAL_M40C:
        priv->t0 = -40.0f;
        break;

      default:
        return -EIO;
    }

  if (ramp == 0)
    {
      return -EIO;
    }

  priv->f0   = (float)((sdata & LPDTS_SDATA_FREQ_MASK) * 100);
  priv->ramp = (float)ramp;
  return OK;
}

/****************************************************************************
 * Name: gd32_lpdts_celsius
 *
 * Description:
 *   Convert a counter value to a temperature in degrees Celsius.
 *
 ****************************************************************************/

static float gd32_lpdts_celsius(struct gd32_lpdts_s *priv, uint16_t count)
{
  float freq;

#ifdef CONFIG_GD32H7_LPDTS_LXTAL
  freq = (float)BOARD_LXTAL_FREQUENCY * count / (2 * LPDTS_SPT);
#else
  freq = 2.0f * BOARD_PCLK4_FREQUENCY * LPDTS_SPT / count;
#endif

  return priv->t0 + (freq - priv->f0) / priv->ramp;
}

/****************************************************************************
 * Name: gd32_lpdts_activate
 *
 * Description:
 *   Power the sensor on for the first user and off after the last one.
 *
 ****************************************************************************/

static int gd32_lpdts_activate(struct sensor_lowerhalf_s *lower,
                               struct file *filep, bool enable)
{
  struct gd32_lpdts_s *priv = (struct gd32_lpdts_s *)lower;
  int ret;
  int i;

  if (!enable)
    {
      up_disable_irq(GD32H7_IRQ_LPDTS);
      putreg32(0, GD32H7_LPDTS_INTEN);
      putreg32(0, GD32H7_LPDTS_CFG);
      modifyreg32(GD32H7_RCU_APB4EN, RCU_APB4EN_LPDTSEN, 0);
      return OK;
    }

#ifdef CONFIG_GD32H7_LPDTS_LXTAL
  if ((getreg32(GD32H7_RCU_BDCTL) & RCU_BDCTL_LXTALSTB) == 0)
    {
      return -ENODEV;
    }
#endif

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_LPDTSEN);

  ret = gd32_lpdts_calibration(priv);
  if (ret < 0)
    {
      snerr("ERROR: No calibration: %08" PRIx32 " %08" PRIx32 "\n",
            getreg32(GD32H7_LPDTS_SDATA), getreg32(GD32H7_LPDTS_RDATA));
      modifyreg32(GD32H7_RCU_APB4EN, RCU_APB4EN_LPDTSEN, 0);
      return ret;
    }

  putreg32(LPDTS_CFG_INIT, GD32H7_LPDTS_CFG);
  putreg32(LPDTS_CFG_INIT | LPDTS_CFG_TSEN, GD32H7_LPDTS_CFG);

  for (i = 0; (getreg32(GD32H7_LPDTS_STAT) & LPDTS_STAT_TSRF) == 0; i++)
    {
      if (i >= LPDTS_READY_US)
        {
          putreg32(0, GD32H7_LPDTS_CFG);
          modifyreg32(GD32H7_RCU_APB4EN, RCU_APB4EN_LPDTSEN, 0);
          return -ETIMEDOUT;
        }

      up_udelay(1);
    }

  /* The end of measurement flag is only set with its interrupt enabled */

  putreg32(LPDTS_INT_ALL, GD32H7_LPDTS_INTC);
  putreg32(LPDTS_INT_EM, GD32H7_LPDTS_INTEN);
  up_enable_irq(GD32H7_IRQ_LPDTS);
  return OK;
}

/****************************************************************************
 * Name: gd32_lpdts_fetch
 *
 * Description:
 *   Measure the temperature once and return it as a struct sensor_temp.
 *
 ****************************************************************************/

static int gd32_lpdts_fetch(struct sensor_lowerhalf_s *lower,
                            struct file *filep, char *buffer,
                            size_t buflen)
{
  struct gd32_lpdts_s *priv = (struct gd32_lpdts_s *)lower;
  struct sensor_temp temp;
  int ret;

  if (buflen < sizeof(temp))
    {
      return -EINVAL;
    }

  nxsem_reset(&priv->done, 0);

  /* The measurement runs while TRGS is set; the interrupt clears it */

  modifyreg32(GD32H7_LPDTS_CFG, 0, LPDTS_CFG_TRGS);

  ret = nxsem_tickwait_uninterruptible(&priv->done, LPDTS_TIMEOUT);
  if (ret < 0)
    {
      modifyreg32(GD32H7_LPDTS_CFG, LPDTS_CFG_TRGS, 0);
      return ret;
    }

  if (priv->count == 0)
    {
      return -EIO;
    }

  temp.timestamp   = sensor_get_timestamp();
  temp.temperature = gd32_lpdts_celsius(priv, priv->count);

  memcpy(buffer, &temp, sizeof(temp));
  return sizeof(temp);
}

/****************************************************************************
 * Name: gd32_lpdts_get_info
 ****************************************************************************/

static int gd32_lpdts_get_info(struct sensor_lowerhalf_s *lower,
                               struct file *filep,
                               struct sensor_device_info_s *info)
{
  /* Datasheet: 22 uA, error from -9.6 to +1.53 degrees */

  memset(info, 0, sizeof(*info));
  info->version   = 1;
  info->power     = 0.022f;
  info->max_range = 165.0f;
  info->min_delay = 500;
  strlcpy(info->name, "LPDTS", sizeof(info->name));
  strlcpy(info->vendor, "GigaDevice", sizeof(info->vendor));
  return OK;
}

/****************************************************************************
 * Name: gd32_lpdts_interrupt
 ****************************************************************************/

static int gd32_lpdts_interrupt(int irq, void *context, void *arg)
{
  struct gd32_lpdts_s *priv = arg;
  uint32_t stat = getreg32(GD32H7_LPDTS_STAT);

  putreg32(stat & LPDTS_INT_ALL, GD32H7_LPDTS_INTC);

  if ((stat & LPDTS_INT_EM) != 0)
    {
      modifyreg32(GD32H7_LPDTS_CFG, LPDTS_CFG_TRGS, 0);
      priv->count = getreg32(GD32H7_LPDTS_DATA) & LPDTS_DATA_COVAL_MASK;
      nxsem_post(&priv->done);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_lpdts_register
 ****************************************************************************/

int gd32_lpdts_register(int devno)
{
  int ret;

  ret = irq_attach(GD32H7_IRQ_LPDTS, gd32_lpdts_interrupt, &g_lpdts);
  if (ret < 0)
    {
      return ret;
    }

  ret = sensor_register(&g_lpdts.lower, devno);
  if (ret < 0)
    {
      irq_detach(GD32H7_IRQ_LPDTS);
    }

  return ret;
}

#endif /* CONFIG_GD32H7_LPDTS */
