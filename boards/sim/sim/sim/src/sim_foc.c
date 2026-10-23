/****************************************************************************
 * boards/sim/sim/sim/src/sim_foc.c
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

#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <arch/board/board.h>

#include <nuttx/hrtimer.h>
#include <nuttx/motor/foc/foc_dummy.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SIM_FOC_PERIOD    ((uint64_t)CONFIG_SIM_FOC_LOOP_INTERVAL * \
                           NSEC_PER_MSEC)

/****************************************************************************
 * Private Data
 ****************************************************************************/

static hrtimer_t g_foc_hrtimer; /* hrtimer for event loop */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uint64_t sim_foc_interrupt(const hrtimer_t *hrtimer,
                                  uint64_t expired)
{
  foc_dummy_update();

  return SIM_FOC_PERIOD;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sim_foc_setup
 *
 * Description:
 *   Initialize the FOC device.
 *
 * Returned Value:
 *   0 on success, a negated errno value on failure
 *
 ****************************************************************************/

int sim_foc_setup(void)
{
  struct foc_dev_s *foc[CONFIG_MOTOR_FOC_INST];
  static bool           initialized = false;
  int                   ret         = OK;
  int                   i           = 0;
  char                  devpath[20];

  mtrinfo("sim_foc_setup\n");

  /* Initialize only once */

  if (!initialized)
    {
      /* Register devices */

      for (i = 0; i < CONFIG_MOTOR_FOC_INST; i += 1)
        {
          /* Initialize arch specific FOC lower-half */

          foc[i] = foc_dummy_initialize(i);
          if (foc[i] == NULL)
            {
              ret = -errno;
              mtrerr("Failed to initialize sim FOC%d: %d\n", i, ret);
              goto errout;
            }

          DEBUGASSERT(foc[i]->lower);

          /* Get devpath for FOC */

          snprintf(devpath, sizeof(devpath), "/dev/foc%d", i);

          /* Register FOC device */

          ret = foc_register(devpath, foc[i]);
          if (ret < 0)
            {
              mtrerr("Failed to register FOC device %s: %d\n",
                     devpath, ret);
              goto errout;
            }
        }

      hrtimer_start(&g_foc_hrtimer, sim_foc_interrupt, 0,
                    HRTIMER_MODE_REL);
      initialized = true;
    }

errout:
  return ret;
}
