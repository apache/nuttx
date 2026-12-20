/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_tmu.c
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

#include <nuttx/math/cordic.h>

#include "arm_internal.h"
#include "gd32h7_tmu.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_tmu.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The TMU is a CORDIC co-processor */

struct gd32_tmu_s
{
  struct cordic_lowerhalf_s lower;  /* Must be the first member */
  bool                      inuse;  /* True: registered */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_tmu_calc(FAR struct cordic_lowerhalf_s *lower,
                         FAR struct cordic_calc_s *calc);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct cordic_ops_s g_gd32_tmu_ops =
{
  .calc = gd32_tmu_calc,
};

static struct gd32_tmu_s g_gd32_tmu =
{
  .lower =
    {
      .ops = &g_gd32_tmu_ops,
    },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_tmu_calc
 *
 * Description:
 *   Run one calculation.  The arguments and the results are q1.31.  The
 *   angles are in units of pi.  The scaling factor follows the other
 *   CORDIC drivers: 2^0 for the circular functions and 2^1 for the
 *   hyperbolic functions, the logarithm and the square root.
 *
 ****************************************************************************/

static int gd32_tmu_calc(FAR struct cordic_lowerhalf_s *lower,
                         FAR struct cordic_calc_s *calc)
{
  uint32_t cs;
  bool     twoargs;
  bool     tworesults;

  DEBUGASSERT(lower != NULL && calc != NULL);

  switch (calc->func)
    {
      case CORDIC_CALC_FUNC_COS:
        cs         = TMU_CS_MODE_COS | TMU_CS_FACTOR(0);
        twoargs    = true;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_SIN:
        cs         = TMU_CS_MODE_SIN | TMU_CS_FACTOR(0);
        twoargs    = true;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_PHASE:
        cs         = TMU_CS_MODE_ATAN2 | TMU_CS_FACTOR(0);
        twoargs    = true;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_MOD:
        cs         = TMU_CS_MODE_MODULUS | TMU_CS_FACTOR(0);
        twoargs    = true;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_ARCTAN:
        cs         = TMU_CS_MODE_ATAN | TMU_CS_FACTOR(0);
        twoargs    = false;
        tworesults = false;
        break;

      case CORDIC_CALC_FUNC_HCOS:
        cs         = TMU_CS_MODE_COSH | TMU_CS_FACTOR(1);
        twoargs    = false;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_HSIN:
        cs         = TMU_CS_MODE_SINH | TMU_CS_FACTOR(1);
        twoargs    = false;
        tworesults = true;
        break;

      case CORDIC_CALC_FUNC_HARCTAN:
        cs         = TMU_CS_MODE_ATANH | TMU_CS_FACTOR(1);
        twoargs    = false;
        tworesults = false;
        break;

      case CORDIC_CALC_FUNC_LN:
        cs         = TMU_CS_MODE_LN | TMU_CS_FACTOR(1);
        twoargs    = false;
        tworesults = false;
        break;

      case CORDIC_CALC_FUNC_SQRT:
        cs         = TMU_CS_MODE_SQRT | TMU_CS_FACTOR(1);
        twoargs    = false;
        tworesults = false;
        break;

      default:
        return -EINVAL;
    }

  /* Bits 4-7 hold the number of iterations and keep their reset value */

  cs |= TMU_CS_RESERVED_RESET;

  if (twoargs)
    {
      cs |= TMU_CS_INUM;
    }

  tworesults = tworesults && calc->res2_incl;
  if (tworesults)
    {
      cs |= TMU_CS_ONUM;
    }

  putreg32(cs, GD32H7_TMU_CS);

  /* The last argument starts the calculation */

  putreg32((uint32_t)calc->arg1, GD32H7_TMU_IDATA);
  if (twoargs)
    {
      putreg32((uint32_t)calc->arg2, GD32H7_TMU_IDATA);
    }

  /* The bus waits for the result: no need to poll ENDF.  Reading all the
   * results clears ENDF.
   */

  calc->res1 = (cordic_num_t)getreg32(GD32H7_TMU_ODATA);
  calc->res2 = tworesults ? (cordic_num_t)getreg32(GD32H7_TMU_ODATA) : 0;

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_tmu_register
 *
 * Description:
 *   Enable the clock of the trigonometric math unit (TMU) and register it
 *   as a CORDIC device.
 *
 ****************************************************************************/

int gd32_tmu_register(FAR const char *path)
{
  int ret;

  if (g_gd32_tmu.inuse)
    {
      return -EBUSY;
    }

  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_TMUEN);

  ret = cordic_register(path, &g_gd32_tmu.lower);
  if (ret < 0)
    {
      modifyreg32(GD32H7_RCU_AHB2EN, RCU_AHB2EN_TMUEN, 0);
      return ret;
    }

  g_gd32_tmu.inuse = true;
  return OK;
}
