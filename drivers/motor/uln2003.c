/****************************************************************************
 * drivers/motor/uln2003.c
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

/* Lower-half stepper driver for unipolar 4-phase motors (e.g. 28BYJ-48)
 * driven through a ULN2003 Darlington array.  Unlike the A4988 or DRV8825,
 * the ULN2003 has no step/direction logic: it only exposes one input per
 * coil (IN1..IN4), so the commutation sequence is generated here.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/motor/uln2003.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ULN2003_NSEQ 8  /* Number of entries of the half-step sequence */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct uln2003_dev_s
{
  FAR const struct uln2003_ops_s *ops; /* Board specific operations */
  uint8_t index;                       /* Position in the sequence table */
  bool    halfstep;                    /* true: half-step, false: full-step */
  bool    released;                    /* true: all the coils are off */
  bool    auto_idle;                   /* Release the coils when not moving */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int uln2003_setup(FAR struct stepper_lowerhalf_s *dev);
static int uln2003_shutdown(FAR struct stepper_lowerhalf_s *dev);
static int uln2003_work(FAR struct stepper_lowerhalf_s *dev,
                        FAR struct stepper_job_s const *param);
static int uln2003_update_status(FAR struct stepper_lowerhalf_s *dev);
static int uln2003_clear(FAR struct stepper_lowerhalf_s *dev, uint8_t fault);
static int uln2003_idle(FAR struct stepper_lowerhalf_s *dev, uint8_t idle);
static int uln2003_microstepping(FAR struct stepper_lowerhalf_s *dev,
                                 uint16_t resolution);
static int uln2003_ioctl(FAR struct stepper_lowerhalf_s *dev, int cmd,
                         unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct stepper_ops_s g_uln2003_ops =
{
  uln2003_setup,          /* setup */
  uln2003_shutdown,       /* shutdown */
  uln2003_work,           /* work */
  uln2003_update_status,  /* update status */
  uln2003_clear,          /* clear */
  uln2003_idle,           /* idle */
  uln2003_microstepping,  /* microstepping */
  uln2003_ioctl           /* ioctl */
};

/* Half-step (8 beats) sequence.  The odd entries, with two phases on, are
 * the full-step sequence.
 */

static const uint8_t g_uln2003_seq[ULN2003_NSEQ] =
{
  ULN2003_IN1,
  ULN2003_IN1 | ULN2003_IN2,
  ULN2003_IN2,
  ULN2003_IN2 | ULN2003_IN3,
  ULN2003_IN3,
  ULN2003_IN3 | ULN2003_IN4,
  ULN2003_IN4,
  ULN2003_IN4 | ULN2003_IN1
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: uln2003_energize
 *
 * Description:
 *   Apply the pattern of the current position to the coils.
 *
 ****************************************************************************/

static void uln2003_energize(FAR struct uln2003_dev_s *priv)
{
  priv->ops->phases(g_uln2003_seq[priv->index]);
  priv->released = false;
}

/****************************************************************************
 * Name: uln2003_release
 *
 * Description:
 *   Switch off all the coils: no holding torque, no current.
 *
 ****************************************************************************/

static void uln2003_release(FAR struct uln2003_dev_s *priv)
{
  priv->ops->phases(0);
  priv->released = true;
}

static int uln2003_setup(FAR struct stepper_lowerhalf_s *dev)
{
  FAR struct uln2003_dev_s *priv = (FAR struct uln2003_dev_s *)dev->priv;

  if (!priv->auto_idle)
    {
      uln2003_energize(priv);
      dev->status.state = STEPPER_STATE_READY;
    }

  return 0;
}

static int uln2003_shutdown(FAR struct stepper_lowerhalf_s *dev)
{
  FAR struct uln2003_dev_s *priv = (FAR struct uln2003_dev_s *)dev->priv;

  uln2003_release(priv);
  dev->status.state = STEPPER_STATE_IDLE;

  return 0;
}

static int uln2003_work(FAR struct stepper_lowerhalf_s *dev,
                        FAR struct stepper_job_s const *job)
{
  FAR struct uln2003_dev_s *priv = (FAR struct uln2003_dev_s *)dev->priv;
  useconds_t delay;
  int32_t count;
  int32_t i;
  int inc;

  if (job->steps == 0)
    {
      /* Nothing to do */

      return 0;
    }

  if (job->speed == 0)
    {
      return -EINVAL;
    }

  /* Compute delay between steps */

  delay = USEC_PER_SEC / job->speed;
  if (delay < 1)
    {
      delay = 1;
      stpwarn("Delay is clamped to 1 us\n");
    }

  stpinfo("Delay is %lu us\n", (unsigned long)delay);

  /* A full-step is two entries of the half-step sequence */

  inc = priv->halfstep ? 1 : 2;

  /* Set direction */

  if (job->steps > 0)
    {
      count = job->steps;
    }
  else
    {
      count = -job->steps;
      inc = ULN2003_NSEQ - inc;
    }

  if (priv->released)
    {
      /* Hold the current position and let the rotor settle on it */

      uln2003_energize(priv);
      up_udelay(delay);
    }

  dev->status.state = STEPPER_STATE_RUN;
  for (i = 0; i < count; ++i)
    {
      priv->index = (priv->index + inc) % ULN2003_NSEQ;
      priv->ops->phases(g_uln2003_seq[priv->index]);
      up_udelay(delay);
    }

  if (priv->auto_idle)
    {
      uln2003_release(priv);
      dev->status.state = STEPPER_STATE_IDLE;
    }
  else
    {
      dev->status.state = STEPPER_STATE_READY;
    }

  /* Update steps done (open loop: missed steps cannot be detected) */

  dev->status.position += job->steps;

  return 0;
}

static int uln2003_update_status(FAR struct stepper_lowerhalf_s *dev)
{
  /* No state to fetch */

  return 0;
}

static int uln2003_clear(FAR struct stepper_lowerhalf_s *dev, uint8_t fault)
{
  /* No fault to clear ever */

  dev->status.fault &= ~fault;

  return 0;
}

static int uln2003_idle(FAR struct stepper_lowerhalf_s *dev, uint8_t idle)
{
  FAR struct uln2003_dev_s *priv = (FAR struct uln2003_dev_s *)dev->priv;

  switch (idle)
    {
      case STEPPER_AUTO_IDLE:
        {
          priv->auto_idle = true;
          uln2003_release(priv);
          dev->status.state = STEPPER_STATE_IDLE;
        }
        break;

      case STEPPER_ENABLE_IDLE:
        {
          priv->auto_idle = false;
          uln2003_release(priv);
          dev->status.state = STEPPER_STATE_IDLE;
        }
        break;

      case STEPPER_DISABLE_IDLE:
        {
          priv->auto_idle = false;
          uln2003_energize(priv);
          dev->status.state = STEPPER_STATE_READY;
        }
        break;

      default:
        {
          return -EINVAL;
        }
    }

  return 0;
}

static int uln2003_microstepping(FAR struct stepper_lowerhalf_s *dev,
                                 uint16_t resolution)
{
  FAR struct uln2003_dev_s *priv = (FAR struct uln2003_dev_s *)dev->priv;

  switch (resolution)
    {
      case 1:
        {
          priv->halfstep = false;

          /* Full-step only uses the entries with two phases on.  If the
           * rotor rests on a single phase, align it on the next entry (this
           * half-step is not accounted in the position).
           */

          if ((priv->index & 1) == 0)
            {
              priv->index++;
              if (!priv->released)
                {
                  uln2003_energize(priv);
                }
            }
        }
        break;

      case 2:
        {
          priv->halfstep = true;
        }
        break;

      default:
        {
          return -EINVAL;
        }
    }

  return 0;
}

static int uln2003_ioctl(FAR struct stepper_lowerhalf_s *dev, int cmd,
                         unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int uln2003_register(FAR const char *devpath,
                     FAR const struct uln2003_ops_s *ops)
{
  FAR struct uln2003_dev_s *priv;
  FAR struct stepper_lowerhalf_s *lower;
  int ret = 0;

  /* Sanity check */

  DEBUGASSERT(ops != NULL && ops->phases != NULL);

  /* Initialize the uln2003 dev structure */

  priv = kmm_zalloc(sizeof(struct uln2003_dev_s));
  if (priv == NULL)
    {
      stperr("Failed to allocate instance\n");
      return -ENOMEM;
    }

  priv->ops = ops;
  priv->index = 1;        /* First entry of the full-step sequence */
  priv->halfstep = false; /* Full-step by default */
  priv->released = true;

  lower = kmm_zalloc(sizeof(struct stepper_lowerhalf_s));
  if (lower == NULL)
    {
      stperr("Failed to allocate instance\n");
      kmm_free(priv);
      return -ENOMEM;
    }

  lower->priv = priv;
  lower->status.fault = STEPPER_FAULT_CLEAR;
  lower->status.state = STEPPER_STATE_IDLE;
  lower->status.position = 0;
  lower->ops = &g_uln2003_ops;

  /* Initialize lower layer (only once) and keep the coils off until the
   * device is opened.
   */

  if (priv->ops->initialize != NULL)
    {
      priv->ops->initialize();
    }

  priv->ops->phases(0);

  /* Register the character driver */

  ret = stepper_register(devpath, lower);
  if (ret < 0)
    {
      stperr("Failed to register driver: %d\n", ret);
      kmm_free(priv);
      kmm_free(lower);
      return ret;
    }

  stpinfo("uln2003 registered at %s\n", devpath);
  return ret;
}
