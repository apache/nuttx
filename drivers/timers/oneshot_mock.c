/****************************************************************************
 * drivers/timers/oneshot_mock.c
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
#include <syslog.h>

#include <nuttx/compiler.h>
#include <nuttx/fs/fs.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/oneshot.h>
#include <nuttx/timers/oneshot_test.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct oneshot_mock_s
{
  struct oneshot_lowerhalf_s lower;
  spinlock_t lock;
  clkcnt_t count;
  clkcnt_t deadline;
  bool active;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static clkcnt_t oneshot_mock_current(
  FAR struct oneshot_lowerhalf_s *lower);
static clkcnt_t oneshot_mock_max_delay(
  FAR struct oneshot_lowerhalf_s *lower);
static void oneshot_mock_start(FAR struct oneshot_lowerhalf_s *lower,
                               clkcnt_t delay);
static void oneshot_mock_start_absolute(
  FAR struct oneshot_lowerhalf_s *lower, clkcnt_t expected);
static void oneshot_mock_cancel(FAR struct oneshot_lowerhalf_s *lower);
static int oneshot_mock_cancel_remaining(
  FAR struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining);
static int oneshot_mock_ioctl(FAR struct file *filep, int cmd,
                              unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct oneshot_mock_s g_oneshot_mock;

static const struct oneshot_operations_s g_oneshot_mock_ops =
{
  .current          = oneshot_mock_current,
  .start            = oneshot_mock_start,
  .start_absolute   = oneshot_mock_start_absolute,
  .cancel           = oneshot_mock_cancel,
  .max_delay        = oneshot_mock_max_delay,
  .cancel_remaining = oneshot_mock_cancel_remaining,
};

static const struct file_operations g_oneshot_mock_fops =
{
  .ioctl = oneshot_mock_ioctl,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: oneshot_mock_current
 ****************************************************************************/

static clkcnt_t oneshot_mock_current(
  FAR struct oneshot_lowerhalf_s *lower)
{
  FAR struct oneshot_mock_s *mock = (FAR struct oneshot_mock_s *)lower;
  irqstate_t flags;
  clkcnt_t count;

  flags = spin_lock_irqsave(&mock->lock);
  count = mock->count;
  spin_unlock_irqrestore(&mock->lock, flags);

  return count;
}

/****************************************************************************
 * Name: oneshot_mock_max_delay
 ****************************************************************************/

static clkcnt_t oneshot_mock_max_delay(
  FAR struct oneshot_lowerhalf_s *lower)
{
  UNUSED(lower);
  return UINT64_MAX;
}

/****************************************************************************
 * Name: oneshot_mock_start
 ****************************************************************************/

static void oneshot_mock_start(FAR struct oneshot_lowerhalf_s *lower,
                               clkcnt_t delay)
{
  FAR struct oneshot_mock_s *mock = (FAR struct oneshot_mock_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&mock->lock);
  mock->deadline = mock->count + delay;
  mock->active   = true;
  spin_unlock_irqrestore(&mock->lock, flags);
}

/****************************************************************************
 * Name: oneshot_mock_start_absolute
 ****************************************************************************/

static void oneshot_mock_start_absolute(
  FAR struct oneshot_lowerhalf_s *lower, clkcnt_t expected)
{
  FAR struct oneshot_mock_s *mock = (FAR struct oneshot_mock_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&mock->lock);
  mock->deadline = expected;
  mock->active   = true;
  spin_unlock_irqrestore(&mock->lock, flags);
}

/****************************************************************************
 * Name: oneshot_mock_cancel
 ****************************************************************************/

static void oneshot_mock_cancel(FAR struct oneshot_lowerhalf_s *lower)
{
  FAR struct oneshot_mock_s *mock = (FAR struct oneshot_mock_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&mock->lock);
  mock->active = false;
  spin_unlock_irqrestore(&mock->lock, flags);
}

/****************************************************************************
 * Name: oneshot_mock_cancel_remaining
 ****************************************************************************/

static int oneshot_mock_cancel_remaining(
  FAR struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining)
{
  FAR struct oneshot_mock_s *mock = (FAR struct oneshot_mock_s *)lower;
  irqstate_t flags;

  if (remaining == NULL)
    {
      return -EINVAL;
    }

  flags = spin_lock_irqsave(&mock->lock);
  if (mock->active && mock->deadline > mock->count)
    {
      *remaining = mock->deadline - mock->count;
    }
  else
    {
      *remaining = 0;
    }

  mock->active = false;
  spin_unlock_irqrestore(&mock->lock, flags);

  return OK;
}

/****************************************************************************
 * Name: oneshot_mock_ioctl
 ****************************************************************************/

static int oneshot_mock_ioctl(FAR struct file *filep, int cmd,
                              unsigned long arg)
{
  FAR struct oneshot_mock_s *mock = filep->f_inode->i_private;
  FAR clkcnt_t *user_count = (FAR clkcnt_t *)(uintptr_t)arg;
  irqstate_t flags;
  clkcnt_t count;

  if (user_count == NULL)
    {
      return -EINVAL;
    }

  switch (cmd)
    {
      case ONESHOT_MOCKIOC_SET_COUNT:
        {
          count = *user_count;
          flags = spin_lock_irqsave(&mock->lock);
          mock->count = count;
          spin_unlock_irqrestore(&mock->lock, flags);
          return OK;
        }

      case ONESHOT_MOCKIOC_GET_COUNT:
        {
          flags = spin_lock_irqsave(&mock->lock);
          count = mock->count;
          spin_unlock_irqrestore(&mock->lock, flags);
          *user_count = count;
          return OK;
        }

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: oneshot_mock_initialize
 *
 * Description:
 *   Initialize the mock oneshot lower half and register its test devices.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int oneshot_mock_initialize(void)
{
  int ret;

  spin_lock_init(&g_oneshot_mock.lock);
  g_oneshot_mock.lower.ops = &g_oneshot_mock_ops;
  oneshot_count_init(&g_oneshot_mock.lower, 1000);

  ret = register_driver(ONESHOT_MOCK_CONTROL_PATH, &g_oneshot_mock_fops,
                        0600, &g_oneshot_mock);
  if (ret < 0)
    {
      return ret;
    }

  ret = oneshot_register(ONESHOT_MOCK_DEVICE_PATH, &g_oneshot_mock.lower);
  if (ret < 0)
    {
      int cleanup_ret = unregister_driver(ONESHOT_MOCK_CONTROL_PATH);

      if (cleanup_ret < 0)
        {
          syslog(LOG_ERR, "oneshot mock control cleanup failed: %d\n",
                 cleanup_ret);
        }
    }

  return ret;
}
