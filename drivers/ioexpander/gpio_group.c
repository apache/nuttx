/****************************************************************************
 * drivers/ioexpander/gpio_group.c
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

#include <sys/types.h>
#include <assert.h>
#include <errno.h>
#include <string.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/ioexpander/ioexpander.h>
#include <nuttx/ioexpander/gpio_group.h>

#ifdef CONFIG_GPIO_GROUP

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* GPIO group device state */

struct gpio_group_dev_s
{
  FAR struct ioexpander_dev_s *ioe;    /* I/O expander that owns the pins */
  mutex_t lock;                        /* Serializes group access */
  uint8_t npins;                       /* Number of pins in the group */
  uint8_t pins[GPIO_GROUP_MAXPINS];    /* I/O expander pin IDs */
  bool values[GPIO_GROUP_MAXPINS];     /* Per-pin scratch for multi-pin ops */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t gpio_group_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen);
static ssize_t gpio_group_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_gpio_group_ops =
{
  NULL,             /* open */
  NULL,             /* close */
  gpio_group_read,  /* read */
  gpio_group_write, /* write */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gpio_group_read
 *
 * Description:
 *   Read all pins of the group into one uint32_t, bit i from pins[i].
 *
 ****************************************************************************/

static ssize_t gpio_group_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct gpio_group_dev_s *priv = inode->i_private;
  uint32_t bits = 0;
  int ret;
  int i;

  if (buflen < sizeof(bits))
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_IOEXPANDER_MULTIPIN
  ret = IOEXP_MULTIREADPIN(priv->ioe, priv->pins, priv->values,
                           priv->npins);
#else
  for (i = 0, ret = OK; i < priv->npins && ret >= 0; i++)
    {
      ret = IOEXP_READPIN(priv->ioe, priv->pins[i], &priv->values[i]);
    }
#endif

  if (ret >= 0)
    {
      for (i = 0; i < priv->npins; i++)
        {
          bits |= (uint32_t)priv->values[i] << i;
        }
    }

  nxmutex_unlock(&priv->lock);

  if (ret < 0)
    {
      return ret;
    }

  memcpy(buffer, &bits, sizeof(bits));
  return sizeof(bits);
}

/****************************************************************************
 * Name: gpio_group_write
 *
 * Description:
 *   Drive all pins of the group from one uint32_t, bit i to pins[i].
 *
 ****************************************************************************/

static ssize_t gpio_group_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct gpio_group_dev_s *priv = inode->i_private;
  uint32_t bits;
  int ret;
  int i;

  if (buflen < sizeof(bits))
    {
      return -EINVAL;
    }

  memcpy(&bits, buffer, sizeof(bits));

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < priv->npins; i++)
    {
      priv->values[i] = (bits >> i) & 1;
    }

#ifdef CONFIG_IOEXPANDER_MULTIPIN
  ret = IOEXP_MULTIWRITEPIN(priv->ioe, priv->pins, priv->values,
                            priv->npins);
#else
  for (i = 0, ret = OK; i < priv->npins && ret >= 0; i++)
    {
      ret = IOEXP_WRITEPIN(priv->ioe, priv->pins[i], priv->values[i]);
    }
#endif

  nxmutex_unlock(&priv->lock);
  return ret < 0 ? ret : sizeof(bits);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gpio_group_register
 *
 * Description:
 *   Register a character driver that accesses a fixed group of I/O
 *   expander pins at once.
 *
 ****************************************************************************/

int gpio_group_register(FAR struct ioexpander_dev_s *ioe,
                        FAR const uint8_t *pins, uint8_t npins,
                        int direction, FAR const char *path)
{
  FAR struct gpio_group_dev_s *priv;
  int ret;
  int i;

  DEBUGASSERT(ioe != NULL && pins != NULL && path != NULL);

  if (npins == 0 || npins > GPIO_GROUP_MAXPINS)
    {
      return -EINVAL;
    }

  priv = kmm_zalloc(sizeof(struct gpio_group_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->ioe   = ioe;
  priv->npins = npins;
  memcpy(priv->pins, pins, npins);
  nxmutex_init(&priv->lock);

  for (i = 0; i < npins; i++)
    {
      ret = IOEXP_SETDIRECTION(ioe, pins[i], direction);
      if (ret < 0)
        {
          goto errout;
        }
    }

  ret = register_driver(path, &g_gpio_group_ops, 0666, priv);
  if (ret < 0)
    {
      goto errout;
    }

  return OK;

errout:
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}

#endif /* CONFIG_GPIO_GROUP */
