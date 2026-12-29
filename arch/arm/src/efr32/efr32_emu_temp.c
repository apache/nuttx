/****************************************************************************
 * arch/arm/src/efr32/efr32_emu_temp.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/sensors/sensor.h>

#include <arch/irq.h>

#include "arm_internal.h"
#include "hardware/efr32_emu.h"
#include "efr32_emu_temp.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Limit for an average of 16 samples, which takes about 1.4 ms */

#define EMU_TEMP_TIMEOUT   MSEC2TICK(100)

/* The sensor reports steps of 0.25 K */

#define EMU_TEMP_STEP      0.25f
#define EMU_TEMP_ZERO_C    273.15f

/* Third order correction of the raw value, in degrees Celsius (reference
 * manual, section 12.3.12.1).  It removes the offset of the sensor, about
 * 3 degrees, and its non-linearity.
 */

#define EMU_TEMP_COEF3     -9.939e-7f
#define EMU_TEMP_COEF2     -1.526e-4f
#define EMU_TEMP_COEF1     1.040f
#define EMU_TEMP_COEF0     -3.577f

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct efr32_emu_temp_s
{
  struct sensor_lowerhalf_s lower; /* Must be the first field */
  sem_t done;                      /* Posted when the average is ready */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efr32_emu_temp_activate(FAR struct sensor_lowerhalf_s *lower,
                                   FAR struct file *filep, bool enable);
static int efr32_emu_temp_fetch(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, FAR char *buffer,
                                size_t buflen);
static int efr32_emu_temp_get_info(FAR struct sensor_lowerhalf_s *lower,
                                   FAR struct file *filep,
                                   FAR struct sensor_device_info_s *info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_emu_temp_ops =
{
  .activate = efr32_emu_temp_activate,
  .fetch    = efr32_emu_temp_fetch,
  .get_info = efr32_emu_temp_get_info,
};

static struct efr32_emu_temp_s g_emu_temp =
{
  .lower =
  {
    .type    = SENSOR_TYPE_TEMPERATURE,
    .nbuffer = 1,
    .ops     = &g_emu_temp_ops,
  },
  .done = SEM_INITIALIZER(0),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_emu_temp_convert
 *
 * Description:
 *   Convert a raw temperature to degrees Celsius and linearize it.
 *
 * Input Parameters:
 *   raw - The temperature in units of 0.25 K
 *
 * Returned Value:
 *   The temperature of the die in degrees Celsius.
 *
 ****************************************************************************/

static float efr32_emu_temp_convert(uint32_t raw)
{
  float t = (float)raw * EMU_TEMP_STEP - EMU_TEMP_ZERO_C;

  return ((EMU_TEMP_COEF3 * t + EMU_TEMP_COEF2) * t + EMU_TEMP_COEF1) * t +
         EMU_TEMP_COEF0;
}

/****************************************************************************
 * Name: efr32_emu_temp_interrupt
 *
 * Description:
 *   EMU interrupt: an averaged measurement is ready.
 *
 * Input Parameters:
 *   irq     - The interrupt number
 *   context - The interrupted context (not used)
 *   arg     - The driver state
 *
 * Returned Value:
 *   Zero (OK).
 *
 ****************************************************************************/

static int efr32_emu_temp_interrupt(int irq, FAR void *context,
                                    FAR void *arg)
{
  FAR struct efr32_emu_temp_s *priv = arg;

  if ((getreg32(EFR32_EMU_IF) & EMU_INT_TEMPAVG) != 0)
    {
      putreg32(EMU_INT_TEMPAVG, EFR32_EMU_IF_CLR);
      nxsem_post(&priv->done);
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_emu_temp_activate
 *
 * Description:
 *   Enable the interrupt for the first user and disable it after the last
 *   one.  The sensor itself always runs.
 *
 * Input Parameters:
 *   lower  - The lower half of the sensor driver
 *   filep  - The open file (not used)
 *   enable - True to enable, false to disable
 *
 * Returned Value:
 *   Zero (OK).
 *
 ****************************************************************************/

static int efr32_emu_temp_activate(FAR struct sensor_lowerhalf_s *lower,
                                   FAR struct file *filep, bool enable)
{
  if (enable)
    {
      putreg32(EMU_INT_TEMPAVG, EFR32_EMU_IF_CLR);
      putreg32(EMU_INT_TEMPAVG, EFR32_EMU_IEN_SET);
      up_enable_irq(EFR32_IRQ_EMU);
    }
  else
    {
      up_disable_irq(EFR32_IRQ_EMU);
      putreg32(EMU_INT_TEMPAVG, EFR32_EMU_IEN_CLR);
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_emu_temp_fetch
 *
 * Description:
 *   Measure the temperature, averaged over 16 samples (the reset value of
 *   EMU_CTRL.TEMPAVGNUM).  The upper half serializes the calls.
 *
 * Input Parameters:
 *   lower  - The lower half of the sensor driver
 *   filep  - The open file (not used)
 *   buffer - Receives one struct sensor_temp
 *   buflen - The size of the buffer
 *
 * Returned Value:
 *   The size of the sample on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int efr32_emu_temp_fetch(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, FAR char *buffer,
                                size_t buflen)
{
  FAR struct efr32_emu_temp_s *priv = (FAR struct efr32_emu_temp_s *)lower;
  struct sensor_temp temp;
  uint32_t raw;
  float celsius;
  int ret;

  if (buflen < sizeof(temp))
    {
      return -EINVAL;
    }

  /* Drop the end of a measurement that timed out */

  nxsem_reset(&priv->done, 0);

  putreg32(EMU_CMD_TEMPAVGREQ, EFR32_EMU_CMD);

  ret = nxsem_tickwait_uninterruptible(&priv->done, EMU_TEMP_TIMEOUT);
  if (ret < 0)
    {
      return ret;
    }

  raw     = (getreg32(EFR32_EMU_TEMP) & EMU_TEMP_TEMPAVG_MASK) >>
            EMU_TEMP_TEMPAVG_SHIFT;
  celsius = efr32_emu_temp_convert(raw);

  memset(&temp, 0, sizeof(temp));
  temp.timestamp   = sensor_get_timestamp();
  temp.temperature = sensor_data_ftof(celsius);

  memcpy(buffer, &temp, sizeof(temp));
  return sizeof(temp);
}

/****************************************************************************
 * Name: efr32_emu_temp_get_info
 *
 * Description:
 *   Describe the sensor (datasheet, table 4.35).
 *
 * Input Parameters:
 *   lower - The lower half of the sensor driver
 *   filep - The open file (not used)
 *   info  - Receives the description
 *
 * Returned Value:
 *   Zero (OK).
 *
 ****************************************************************************/

static int efr32_emu_temp_get_info(FAR struct sensor_lowerhalf_s *lower,
                                   FAR struct file *filep,
                                   FAR struct sensor_device_info_s *info)
{
  memset(info, 0, sizeof(*info));
  info->version    = 1;
  info->max_range  = sensor_data_ftof(125.0f);
  info->resolution = sensor_data_ftof(EMU_TEMP_STEP);
  strlcpy(info->name, "EMU temperature", sizeof(info->name));
  strlcpy(info->vendor, "Silicon Labs", sizeof(info->vendor));
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_emu_temp_register
 *
 * Description:
 *   Register the temperature sensor of the EMU, which measures the die, as
 *   /dev/uorb/sensor_temp<devno>.
 *
 * Input Parameters:
 *   devno - The number of the topic: 0 for /dev/uorb/sensor_temp0
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int efr32_emu_temp_register(int devno)
{
  int ret;

  ret = irq_attach(EFR32_IRQ_EMU, efr32_emu_temp_interrupt, &g_emu_temp);
  if (ret < 0)
    {
      return ret;
    }

  ret = sensor_register(&g_emu_temp.lower, devno);
  if (ret < 0)
    {
      irq_detach(EFR32_IRQ_EMU);
    }

  return ret;
}
