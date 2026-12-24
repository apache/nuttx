/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_hwsem.c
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

#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/fs/fs.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>

#include <arch/chip/hwsem.h>

#include "arm_internal.h"
#include "hardware/gd32h7_hwsem.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_hwsem.h"

#ifdef CONFIG_GD32H7_HWSEM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Value of a semaphore locked by the Cortex-M7 */

#define HWSEM_CM7_LOCK(pid)  (HWSEM_CTL_LK | \
                              (HWSEM_MID_CM7 << HWSEM_CTL_MID_SHIFT) | \
                              ((uint32_t)(pid) << HWSEM_CTL_PID_SHIFT))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32h7_hwsem_s
{
  bool     init;                          /* Clock on, interrupt attached */
#ifdef CONFIG_GD32H7_HWSEM_IRQ
  uint8_t  nwaiters[GD32H7_HWSEM_NSEMS];  /* Threads waiting for each */
  sem_t    waitsem[GD32H7_HWSEM_NSEMS];   /* Wakes them on the release */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32h7_hwsem_ioctl(struct file *filep, int cmd,
                              unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32h7_hwsem_s g_hwsem;

static const struct file_operations g_hwsem_fops =
{
  .ioctl = gd32h7_hwsem_ioctl,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_GD32H7_HWSEM_IRQ
/****************************************************************************
 * Name: gd32h7_hwsem_interrupt
 *
 * Description:
 *   A semaphore was released: mask its interrupt and wake its waiters.
 *
 ****************************************************************************/

static int gd32h7_hwsem_interrupt(int irq, void *context, void *arg)
{
  struct gd32h7_hwsem_s *priv = arg;
  uint32_t intf;
  int i;

  intf = getreg32(GD32H7_HWSEM_INTF);
  putreg32(intf, GD32H7_HWSEM_INTC);
  modifyreg32(GD32H7_HWSEM_INTEN, intf, 0);

  for (i = 0; i < GD32H7_HWSEM_NSEMS; i++)
    {
      if ((intf & HWSEM_SEM(i)) != 0)
        {
          while (priv->nwaiters[i] > 0)
            {
              priv->nwaiters[i]--;
              nxsem_post(&priv->waitsem[i]);
            }
        }
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: gd32h7_hwsem_initialize
 *
 * Description:
 *   Turn the HWSEM clock on and attach the release interrupt the first
 *   time the HWSEM is used.
 *
 ****************************************************************************/

static int gd32h7_hwsem_initialize(void)
{
  struct gd32h7_hwsem_s *priv = &g_hwsem;
  irqstate_t flags;
  int ret = OK;
#ifdef CONFIG_GD32H7_HWSEM_IRQ
  int i;
#endif

  flags = enter_critical_section();
  if (!priv->init)
    {
      modifyreg32(GD32H7_RCU_AHB4EN, 0, RCU_AHB4EN_HWSEMEN);

#ifdef CONFIG_GD32H7_HWSEM_IRQ
      for (i = 0; i < GD32H7_HWSEM_NSEMS; i++)
        {
          nxsem_init(&priv->waitsem[i], 0, 0);
        }

      putreg32(0, GD32H7_HWSEM_INTEN);
      ret = irq_attach(GD32H7_IRQ_HWSEM, gd32h7_hwsem_interrupt, priv);
      if (ret >= 0)
        {
          up_enable_irq(GD32H7_IRQ_HWSEM);
        }
#endif

      priv->init = ret >= 0;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_hwsem_ioctl
 ****************************************************************************/

static int gd32h7_hwsem_ioctl(struct file *filep, int cmd,
                              unsigned long arg)
{
  const struct hwsem_lock_s *lock =
    (const struct hwsem_lock_s *)(uintptr_t)arg;

  switch (cmd)
    {
      case HWSEMIOC_TRYLOCK:
      case HWSEMIOC_LOCK:
      case HWSEMIOC_UNLOCK:
        if (lock == NULL)
          {
            return -EINVAL;
          }

        if (cmd == HWSEMIOC_TRYLOCK)
          {
            return gd32h7_hwsem_trylock(lock->sem, lock->pid);
          }
        else if (cmd == HWSEMIOC_LOCK)
          {
            return gd32h7_hwsem_lock(lock->sem, lock->pid);
          }

        return gd32h7_hwsem_unlock(lock->sem, lock->pid);

      case HWSEMIOC_READLOCK:
        return gd32h7_hwsem_readlock((unsigned int)arg);

      case HWSEMIOC_GETSTATE:
        return gd32h7_hwsem_state((struct hwsem_state_s *)(uintptr_t)arg);

      case HWSEMIOC_SETKEY:
        if (arg > UINT16_MAX)
          {
            return -EINVAL;
          }

        gd32h7_hwsem_setkey((uint16_t)arg);
        return OK;

      case HWSEMIOC_GETKEY:
        if (arg == 0)
          {
            return -EINVAL;
          }

        *(uint16_t *)(uintptr_t)arg = gd32h7_hwsem_getkey();
        return OK;

      case HWSEMIOC_UNLOCKALL:
        if (arg > UINT16_MAX)
          {
            return -EINVAL;
          }

        return gd32h7_hwsem_unlockall((uint16_t)arg);

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_hwsem_trylock
 ****************************************************************************/

int gd32h7_hwsem_trylock(unsigned int sem, unsigned int pid)
{
  int ret;

  if (sem >= GD32H7_HWSEM_NSEMS || pid == 0 || pid > 0xff)
    {
      return -EINVAL;
    }

  ret = gd32h7_hwsem_initialize();
  if (ret < 0)
    {
      return ret;
    }

  putreg32(HWSEM_CM7_LOCK(pid), GD32H7_HWSEM_CTL(sem));
  if (getreg32(GD32H7_HWSEM_CTL(sem)) != HWSEM_CM7_LOCK(pid))
    {
      return -EBUSY;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32h7_hwsem_lock
 ****************************************************************************/

int gd32h7_hwsem_lock(unsigned int sem, unsigned int pid)
{
#ifdef CONFIG_GD32H7_HWSEM_IRQ
  struct gd32h7_hwsem_s *priv = &g_hwsem;
  irqstate_t flags;
#endif
  int ret;

  ret = gd32h7_hwsem_trylock(sem, pid);
  if (ret != -EBUSY)
    {
      if (ret == OK)
        {
          putreg32(HWSEM_SEM(sem), GD32H7_HWSEM_INTC);
        }

      return ret;
    }

  for (; ; )
    {
      /* Clear the release flag before the next try: a release after it
       * sets the flag again and raises the interrupt once enabled.
       */

      putreg32(HWSEM_SEM(sem), GD32H7_HWSEM_INTC);
      ret = gd32h7_hwsem_trylock(sem, pid);
      if (ret != -EBUSY)
        {
          return ret;
        }

#ifdef CONFIG_GD32H7_HWSEM_IRQ
      flags = enter_critical_section();
      priv->nwaiters[sem]++;
      modifyreg32(GD32H7_HWSEM_INTEN, 0, HWSEM_SEM(sem));
      ret = nxsem_wait(&priv->waitsem[sem]);
      if (ret < 0)
        {
          if (priv->nwaiters[sem] > 0)
            {
              priv->nwaiters[sem]--;
            }

          leave_critical_section(flags);
          return ret;
        }

      leave_critical_section(flags);
#else
      ret = nxsig_usleep(CONFIG_USEC_PER_TICK);
      if (ret < 0)
        {
          return ret;
        }
#endif
    }
}

/****************************************************************************
 * Name: gd32h7_hwsem_readlock
 ****************************************************************************/

int gd32h7_hwsem_readlock(unsigned int sem)
{
  int ret;

  if (sem >= GD32H7_HWSEM_NSEMS)
    {
      return -EINVAL;
    }

  ret = gd32h7_hwsem_initialize();
  if (ret < 0)
    {
      return ret;
    }

  /* The read locks the semaphore if it was free */

  if (getreg32(GD32H7_HWSEM_RLK(sem)) != HWSEM_CM7_LOCK(0))
    {
      return -EBUSY;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32h7_hwsem_unlock
 ****************************************************************************/

int gd32h7_hwsem_unlock(unsigned int sem, unsigned int pid)
{
  int ret;

  if (sem >= GD32H7_HWSEM_NSEMS || pid > 0xff)
    {
      return -EINVAL;
    }

  ret = gd32h7_hwsem_initialize();
  if (ret < 0)
    {
      return ret;
    }

  putreg32(HWSEM_CM7_LOCK(pid) & ~HWSEM_CTL_LK, GD32H7_HWSEM_CTL(sem));
  if ((getreg32(GD32H7_HWSEM_CTL(sem)) & HWSEM_CTL_LK) != 0)
    {
      return -EPERM;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32h7_hwsem_state
 ****************************************************************************/

int gd32h7_hwsem_state(struct hwsem_state_s *state)
{
  uint32_t regval;
  int ret;

  if (state == NULL || state->sem >= GD32H7_HWSEM_NSEMS)
    {
      return -EINVAL;
    }

  ret = gd32h7_hwsem_initialize();
  if (ret < 0)
    {
      return ret;
    }

  /* CTLx: reading RLKx would lock the semaphore */

  regval = getreg32(GD32H7_HWSEM_CTL(state->sem));
  state->locked = (regval & HWSEM_CTL_LK) != 0;
  state->mid    = (regval & HWSEM_CTL_MID_MASK) >> HWSEM_CTL_MID_SHIFT;
  state->pid    = (regval & HWSEM_CTL_PID_MASK) >> HWSEM_CTL_PID_SHIFT;
  return OK;
}

/****************************************************************************
 * Name: gd32h7_hwsem_setkey
 ****************************************************************************/

void gd32h7_hwsem_setkey(uint16_t key)
{
  gd32h7_hwsem_initialize();
  putreg32((uint32_t)key << HWSEM_KEY_SHIFT, GD32H7_HWSEM_KEY);
}

/****************************************************************************
 * Name: gd32h7_hwsem_getkey
 ****************************************************************************/

uint16_t gd32h7_hwsem_getkey(void)
{
  gd32h7_hwsem_initialize();
  return (getreg32(GD32H7_HWSEM_KEY) & HWSEM_KEY_MASK) >> HWSEM_KEY_SHIFT;
}

/****************************************************************************
 * Name: gd32h7_hwsem_unlockall
 ****************************************************************************/

int gd32h7_hwsem_unlockall(uint16_t key)
{
  gd32h7_hwsem_initialize();
  putreg32(((uint32_t)key << HWSEM_UNLK_KEY_SHIFT) |
           (HWSEM_MID_CM7 << HWSEM_UNLK_MID_SHIFT), GD32H7_HWSEM_UNLK);

  return gd32h7_hwsem_getkey() == key ? OK : -EPERM;
}

/****************************************************************************
 * Name: gd32h7_hwsem_register
 ****************************************************************************/

int gd32h7_hwsem_register(const char *path)
{
  int ret;

  ret = gd32h7_hwsem_initialize();
  if (ret < 0)
    {
      return ret;
    }

  return register_driver(path, &g_hwsem_fops, 0666, &g_hwsem);
}

#endif /* CONFIG_GD32H7_HWSEM */
