/****************************************************************************
 * arch/arm/src/pp502x/pp502x_i2c.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "hardware/pp502x_i2c.h"
#include "hardware/pp502x_sysctl.h"
#include "pp502x_i2c.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PP502X_I2C_MAXTRANSFER  4            /* Bytes in one transfer */
#define PP502X_I2C_RESET_USEC   10           /* Length of the reset pulse */
#define PP502X_I2C_TIMEOUT      SEC2TICK(1)  /* Longest wait for idle */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pp502x_i2cdev_s
{
  struct i2c_master_s dev;  /* Generic I2C device */
  mutex_t lock;             /* Only one thread can access at a time */
  int refs;                 /* Reference count */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pp502x_i2c_transfer(struct i2c_master_s *dev,
                               struct i2c_msg_s *msgs, int count);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2c_ops_s g_pp502x_i2c_ops =
{
  .transfer = pp502x_i2c_transfer,
};

static struct pp502x_i2cdev_s g_i2c0dev =
{
  .dev.ops = &g_pp502x_i2c_ops,
  .lock    = NXMUTEX_INITIALIZER,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_i2c_reset
 *
 * Description:
 *   Reset the controller and set the divider of the bus clock.  The
 *   divider is written as a word: a byte store changes other bytes too.
 *
 ****************************************************************************/

static void pp502x_i2c_reset(void)
{
  modifyreg32(PP502X_DEV_RS, 0, PP502X_DEV_I2C);
  up_udelay(PP502X_I2C_RESET_USEC);
  modifyreg32(PP502X_DEV_RS, PP502X_DEV_I2C, 0);
  putreg32(CONFIG_PP502X_I2C_CLKDIV, PP502X_I2C_CLKDIV);
}

/****************************************************************************
 * Name: pp502x_i2c_waitidle
 *
 * Description:
 *   Wait for the controller to finish the transfer in progress.  A
 *   controller that stays busy is reset, so that the next transfer does
 *   not wait for it again.
 *
 ****************************************************************************/

static int pp502x_i2c_waitidle(void)
{
  clock_t start = clock_systime_ticks();

  while ((getreg8(PP502X_I2C_STATUS) & PP502X_I2C_STATUS_BUSY) != 0)
    {
      if (clock_systime_ticks() - start > PP502X_I2C_TIMEOUT)
        {
          /* The thread may have been suspended after the last read */

          if ((getreg8(PP502X_I2C_STATUS) & PP502X_I2C_STATUS_BUSY) == 0)
            {
              break;
            }

          i2cerr("ERROR: Controller busy, reset\n");
          pp502x_i2c_reset();
          return -ETIMEDOUT;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: pp502x_i2c_xfer
 *
 * Description:
 *   One controller transfer of 1 to 4 bytes to or from the slave.  Returns
 *   -ENXIO when the slave did not acknowledge.
 *
 ****************************************************************************/

static int pp502x_i2c_xfer(uint8_t addr, bool read, uint8_t *buffer,
                           size_t length)
{
  uint8_t ctrl;
  size_t i;
  int ret;

  ret = pp502x_i2c_waitidle();
  if (ret < 0)
    {
      return ret;
    }

  putreg8((addr << PP502X_I2C_ADDR_SHIFT) |
          (read ? PP502X_I2C_ADDR_READ : 0), PP502X_I2C_ADDR);

  /* SEND is set in a write of its own, and the data of a write is loaded
   * before its count.
   */

  ctrl = getreg8(PP502X_I2C_CTRL) &
         ~(PP502X_I2C_CTRL_READ | PP502X_I2C_CTRL_LEN_MASK |
           PP502X_I2C_CTRL_SEND);
  if (read)
    {
      ctrl |= PP502X_I2C_CTRL_READ |
              ((length - 1) << PP502X_I2C_CTRL_LEN_SHIFT);
      putreg8(ctrl, PP502X_I2C_CTRL);
    }
  else
    {
      putreg8(ctrl, PP502X_I2C_CTRL);
      for (i = 0; i < length; i++)
        {
          putreg8(buffer[i], PP502X_I2C_DATA(i));
        }

      ctrl |= (length - 1) << PP502X_I2C_CTRL_LEN_SHIFT;
      putreg8(ctrl, PP502X_I2C_CTRL);
    }

  putreg8(ctrl | PP502X_I2C_CTRL_SEND, PP502X_I2C_CTRL);

  ret = pp502x_i2c_waitidle();
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg8(PP502X_I2C_STATUS) & PP502X_I2C_STATUS_NACK) != 0)
    {
      return -ENXIO;
    }

  if (read)
    {
      for (i = 0; i < length; i++)
        {
          buffer[i] = getreg8(PP502X_I2C_DATA(i));
        }
    }

  return OK;
}

/****************************************************************************
 * Name: pp502x_i2c_check
 *
 * Description:
 *   Refuse the messages that the controller cannot transfer.
 *
 ****************************************************************************/

static int pp502x_i2c_check(struct i2c_msg_s *msgs, int count)
{
  size_t total = 0;
  int i;

  for (i = 0; i < count; i++)
    {
      if ((msgs[i].flags & I2C_M_TEN) != 0 || msgs[i].addr > 0x7f ||
          msgs[i].length <= 0)
        {
          i2cerr("ERROR: Invalid address 0x%x or length %zd\n",
                 msgs[i].addr, msgs[i].length);
          return -EINVAL;
        }

      if ((msgs[i].flags & I2C_M_READ) != 0)
        {
          if ((msgs[i].flags & I2C_M_NOSTART) != 0)
            {
              i2cerr("ERROR: I2C_M_NOSTART on a read\n");
              return -EINVAL;
            }

          continue;
        }

      if ((msgs[i].flags & I2C_M_NOSTART) == 0)
        {
          total = 0;
        }
      else if (i == 0 || (msgs[i - 1].flags & I2C_M_READ) != 0 ||
               msgs[i - 1].addr != msgs[i].addr)
        {
          i2cerr("ERROR: I2C_M_NOSTART with direction/address change\n");
          return -EINVAL;
        }

      total += msgs[i].length;
      if (total > PP502X_I2C_MAXTRANSFER)
        {
          i2cerr("ERROR: Write of more than %d bytes\n",
                 PP502X_I2C_MAXTRANSFER);
          return -EMSGSIZE;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: pp502x_i2c_transfer
 *
 * Description:
 *   Perform a sequence of I2C transfers.  Every controller transfer ends
 *   with a stop, so I2C_M_NOSTOP is not honoured: the next message begins
 *   with a start.  A write message and the I2C_M_NOSTART writes that
 *   continue it are one controller transfer of at most four bytes.  A read
 *   message is split into transfers of four bytes with a stop between
 *   them.  The frequency of a message is not used.
 *
 ****************************************************************************/

static int pp502x_i2c_transfer(struct i2c_master_s *dev,
                               struct i2c_msg_s *msgs, int count)
{
  struct pp502x_i2cdev_s *priv = (struct pp502x_i2cdev_s *)dev;
  uint8_t data[PP502X_I2C_MAXTRANSFER];
  size_t offset;
  size_t chunk;
  int ret;
  int i;

  ret = pp502x_i2c_check(msgs, count);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  i = 0;
  while (i < count && ret == OK)
    {
      if ((msgs[i].flags & I2C_M_READ) != 0)
        {
          for (offset = 0; offset < msgs[i].length && ret == OK;
               offset += chunk)
            {
              chunk = msgs[i].length - offset;
              if (chunk > PP502X_I2C_MAXTRANSFER)
                {
                  chunk = PP502X_I2C_MAXTRANSFER;
                }

              ret = pp502x_i2c_xfer(msgs[i].addr, true,
                                    msgs[i].buffer + offset, chunk);
            }

          i++;
        }
      else
        {
          uint8_t addr = msgs[i].addr;

          chunk = 0;
          do
            {
              memcpy(data + chunk, msgs[i].buffer, msgs[i].length);
              chunk += msgs[i].length;
              i++;
            }
          while (i < count && (msgs[i].flags & I2C_M_NOSTART) != 0);

          ret = pp502x_i2c_xfer(addr, false, data, chunk);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_i2cbus_initialize
 ****************************************************************************/

struct i2c_master_s *pp502x_i2cbus_initialize(int port)
{
  struct pp502x_i2cdev_s *priv = &g_i2c0dev;

  if (port != 0)
    {
      return NULL;
    }

  if (nxmutex_lock(&priv->lock) < 0)
    {
      return NULL;
    }

  if (priv->refs++ == 0)
    {
      modifyreg32(PP502X_DEV_EN, 0, PP502X_DEV_I2C);
      pp502x_i2c_reset();
    }

  nxmutex_unlock(&priv->lock);
  return &priv->dev;
}

/****************************************************************************
 * Name: pp502x_i2cbus_uninitialize
 ****************************************************************************/

int pp502x_i2cbus_uninitialize(struct i2c_master_s *dev)
{
  struct pp502x_i2cdev_s *priv = (struct pp502x_i2cdev_s *)dev;
  int ret;

  DEBUGASSERT(dev != NULL);

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->refs == 0)
    {
      ret = -EINVAL;
    }
  else if (--priv->refs == 0)
    {
      modifyreg32(PP502X_DEV_EN, PP502X_DEV_I2C, 0);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}
