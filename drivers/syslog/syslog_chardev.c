/****************************************************************************
 * drivers/syslog/syslog_chardev.c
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
#include <stdbool.h>
#include <string.h>
#include <poll.h>
#include <errno.h>
#include <syslog.h>

#include <fcntl.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/syslog/syslog.h>

#include "syslog.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_SYSLOG_CHARDEV

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t syslog_chardev_write(FAR struct file *filep,
                                    FAR const char *buffer, size_t buflen);
#ifdef CONFIG_SYSLOG_IOCTL
static int syslog_chardev_ioctl(FAR struct file *filep,
                                int cmd, unsigned long arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_syslog_fops =
{
  NULL,                 /* open */
  NULL,                 /* close */
  NULL,                 /* read */
  syslog_chardev_write, /* write */
  NULL,                 /* seek */
#ifdef CONFIG_SYSLOG_IOCTL
  syslog_chardev_ioctl, /* ioctl */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_chardev_write
 ****************************************************************************/

static ssize_t syslog_chardev_write(FAR struct file *filep,
                                    FAR const char *buffer, size_t len)
{
  /* Check if opened with O_DIRECT - bypass syslog stream */

#ifdef CONFIG_ARCH_LOWPUTC
  if (filep->f_oflags & O_DIRECT)
    {
      up_nputs(buffer, len);
    }
  else /* Default path: use syslog stream */
#endif
    {
      struct lib_syslograwstream_s stream;

      lib_syslograwstream_open(&stream);
      lib_stream_puts(&stream.common, buffer, len);
      lib_syslograwstream_close(&stream);
    }

  return len;
}

#ifdef CONFIG_SYSLOG_IOCTL
static int syslog_chardev_ioctl(FAR struct file *filep,
                                int cmd, unsigned long arg)
{
  FAR struct syslog_channel_info_s *info;
  FAR syslog_channel_t *channel = NULL;
  int i;

  if (arg == 0)
    {
      return -EINVAL;
    }

  if (cmd == SYSLOGIOC_GETCHANNELS)
    {
      info = (FAR struct syslog_channel_info_s *)arg;

      for (i = 0; i < CONFIG_SYSLOG_MAX_CHANNELS; i++)
        {
          channel = g_syslog_channel[i];
          if (channel == NULL || channel->sc_name[0] == '\0')
            {
              break;
            }

          strlcpy(info[i].sc_name, channel->sc_name,
                  sizeof(info[i].sc_name));
          info[i].sc_disable =
                  channel->sc_state & SYSLOG_CHANNEL_DISABLE;
        }
    }
  else if (cmd == SYSLOGIOC_SETFILTER)
    {
      info = (FAR struct syslog_channel_info_s *)arg;

      for (i = 0; i < CONFIG_SYSLOG_MAX_CHANNELS; i++)
        {
          if (g_syslog_channel[i] == NULL)
            {
              continue;
            }

          if (strncmp(g_syslog_channel[i]->sc_name, info->sc_name,
                      sizeof(info->sc_name)) == 0)
            {
              channel = g_syslog_channel[i];
              break;
            }
        }

      if (channel == NULL)
        {
          return -ENOENT;
        }

      channel->sc_state = info->sc_disable ?
                          channel->sc_state | SYSLOG_CHANNEL_DISABLE :
                          channel->sc_state & ~SYSLOG_CHANNEL_DISABLE;
    }
#ifdef CONFIG_SYSLOG_STATS
  else if (cmd == SYSLOGIOC_GETSTATS)
    {
      FAR struct syslog_channel_stats_s *stats =
        (FAR struct syslog_channel_stats_s *)arg;
      int cpu;

      for (i = 0; i < CONFIG_SYSLOG_MAX_CHANNELS; i++)
        {
          if (g_syslog_channel[i] == NULL)
            {
              continue;
            }

          if (strncmp(g_syslog_channel[i]->sc_name, stats->sc_name,
                      sizeof(stats->sc_name)) == 0)
            {
              channel = g_syslog_channel[i];
              break;
            }
        }

      if (channel == NULL)
        {
          return -ENOENT;
        }

      for (cpu = 0; cpu < CONFIG_NCPUS; cpu++)
        {
          stats->bytes[cpu] = atomic_read(&channel->sc_bytes[cpu]);
          stats->drop_bytes[cpu] = atomic_read(&channel->sc_drop_bytes[cpu]);
        }
    }
#endif
  else
    {
      return -ENOTTY;
    }

  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_register
 *
 * Description:
 *   Register a simple character driver at /dev/log whose write() method
 *   will transfer data to the SYSLOG device.  This can be useful if, for
 *   example, you want to redirect the output of a program to the SYSLOG.
 *
 *   NOTE that unlike other syslog output, this data is unformatted raw
 *   byte output with no time-stamping or any other SYSLOG features
 *   supported.
 *
 ****************************************************************************/

void syslog_register(void)
{
  register_driver("/dev/log", &g_syslog_fops, 0220, NULL);
}

#endif /* CONFIG_SYSLOG_CHARDEV */
