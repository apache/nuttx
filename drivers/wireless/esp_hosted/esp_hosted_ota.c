/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_ota.c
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

/* Update of the firmware of the co-processor: whatever is written to the
 * device goes to the memory that the co-processor is not running from.  When
 * the device is closed the co-processor checks the image, and restarts with
 * it if it is complete.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <debug.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define OTA_DEVPATH            "/dev/esp_hosted_fw"

/* Firmware in each command.  It has to fit in one frame. */

#define OTA_CHUNK              1400

/* Length of the version, "255.255.255\n" at most */

#define OTA_VERSION_LEN        16

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Update in progress */

struct esph_ota_s
{
  bool       begun;              /* The co-processor is waiting for data */
  int        error;              /* First error, the update is lost */
  size_t     total;              /* Bytes sent */
  esph_rpc_t msg;
  PB_BYTES_ARRAY_T(OTA_CHUNK) chunk;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     esph_ota_open(FAR struct file *filep);
static int     esph_ota_close(FAR struct file *filep);
static ssize_t esph_ota_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen);
static ssize_t esph_ota_write(FAR struct file *filep,
                              FAR const char *buffer, size_t buflen);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_esph_ota_fops =
{
  esph_ota_open,   /* open */
  esph_ota_close,  /* close */
  esph_ota_read,   /* read */
  esph_ota_write,  /* write */
};

static mutex_t g_esph_ota_lock = NXMUTEX_INITIALIZER;
static FAR struct esph_ota_s *g_esph_ota;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_ota_command
 *
 * Description:
 *   Send a command that has no parameters.
 *
 ****************************************************************************/

static int esph_ota_command(FAR struct esph_dev_s *dev,
                            FAR struct esph_ota_s *ota, pb_size_t command)
{
  memset(&ota->msg, 0, sizeof(ota->msg));
  ota->msg.which_payload = command;
  return esph_rpc_call(dev, &ota->msg);
}

/****************************************************************************
 * Name: esph_ota_flush
 *
 * Description:
 *   Send the data in the buffer.
 *
 ****************************************************************************/

static int esph_ota_flush(FAR struct esph_dev_s *dev,
                          FAR struct esph_ota_s *ota)
{
  int ret;

  if (ota->chunk.size == 0)
    {
      return OK;
    }

  /* The co-processor may erase its memory here: do it only if there is
   * something to write.
   */

  if (!ota->begun)
    {
      ret = esph_ota_command(dev, ota, ESPH_RPC_REQ_OTA_BEGIN_TAG);
      if (ret < 0)
        {
          return ret;
        }

      ota->begun = true;
    }

  memset(&ota->msg, 0, sizeof(ota->msg));
  ota->msg.which_payload = ESPH_RPC_REQ_OTA_WRITE_TAG;
  ota->msg.payload.req_ota_write.ota_data =
    (FAR pb_bytes_array_t *)&ota->chunk;

  ret = esph_rpc_call(dev, &ota->msg);
  if (ret >= 0)
    {
      ota->total += ota->chunk.size;
      ota->chunk.size = 0;
    }

  return ret;
}

/****************************************************************************
 * Name: esph_ota_finish
 *
 * Description:
 *   Send the rest of the image and restart the co-processor with it.
 *
 ****************************************************************************/

static int esph_ota_finish(FAR struct esph_dev_s *dev,
                           FAR struct esph_ota_s *ota)
{
  int ret;

  if (ota->error >= 0)
    {
      ota->error = esph_ota_flush(dev, ota);
    }

  if (!ota->begun)
    {
      return ota->error;
    }

  /* Also after an error, for the co-processor to release its resources */

  ret = esph_ota_command(dev, ota, ESPH_RPC_REQ_OTA_END_TAG);
  if (ota->error < 0)
    {
      return ota->error;
    }

  if (ret >= 0)
    {
      ret = esph_ota_command(dev, ota, ESPH_RPC_REQ_OTA_ACTIVATE_TAG);
    }

  return ret;
}

/****************************************************************************
 * Name: esph_ota_open
 ****************************************************************************/

static int esph_ota_open(FAR struct file *filep)
{
  int ret;

  if ((filep->f_oflags & O_ACCMODE) == O_RDONLY)
    {
      return OK;
    }

  ret = nxmutex_lock(&g_esph_ota_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (g_esph_ota != NULL)
    {
      ret = -EBUSY;
    }
  else
    {
      g_esph_ota = kmm_zalloc(sizeof(struct esph_ota_s));
      if (g_esph_ota == NULL)
        {
          ret = -ENOMEM;
        }
    }

  nxmutex_unlock(&g_esph_ota_lock);
  return ret;
}

/****************************************************************************
 * Name: esph_ota_close
 ****************************************************************************/

static int esph_ota_close(FAR struct file *filep)
{
  FAR struct esph_dev_s *dev = filep->f_inode->i_private;
  size_t total;
  int ret;

  if ((filep->f_oflags & O_ACCMODE) == O_RDONLY)
    {
      return OK;
    }

  nxmutex_lock(&g_esph_ota_lock);

  ret   = esph_ota_finish(dev, g_esph_ota);
  total = g_esph_ota->total;
  kmm_free(g_esph_ota);
  g_esph_ota = NULL;

  nxmutex_unlock(&g_esph_ota_lock);

  /* Many programs ignore the result of close(), tell it in the log too */

  if (ret < 0)
    {
      syslog(LOG_ERR, "esp_hosted: firmware not updated: %d\n", ret);
    }
  else if (total > 0)
    {
      syslog(LOG_INFO, "esp_hosted: firmware updated, %zu bytes\n", total);
    }

  return ret;
}

/****************************************************************************
 * Name: esph_ota_read
 *
 * Description:
 *   Return the version of the firmware that is running.
 *
 ****************************************************************************/

static ssize_t esph_ota_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen)
{
  FAR struct esph_dev_s *dev = filep->f_inode->i_private;
  uint32_t version = dev->boot.version;
  char text[OTA_VERSION_LEN];
  size_t len;

  len = snprintf(text, sizeof(text), "%u.%u.%u\n",
                 (unsigned int)ESPH_VERSION_MAJOR(version),
                 (unsigned int)ESPH_VERSION_MINOR(version),
                 (unsigned int)ESPH_VERSION_PATCH(version));

  if (filep->f_pos >= len)
    {
      return 0;
    }

  len -= filep->f_pos;
  if (len > buflen)
    {
      len = buflen;
    }

  memcpy(buffer, text + filep->f_pos, len);
  filep->f_pos += len;
  return len;
}

/****************************************************************************
 * Name: esph_ota_write
 ****************************************************************************/

static ssize_t esph_ota_write(FAR struct file *filep,
                              FAR const char *buffer, size_t buflen)
{
  FAR struct esph_dev_s *dev = filep->f_inode->i_private;
  FAR struct esph_ota_s *ota;
  size_t done = 0;
  size_t len;
  int ret;

  ret = nxmutex_lock(&g_esph_ota_lock);
  if (ret < 0)
    {
      return ret;
    }

  ota = g_esph_ota;

  while (ota->error >= 0 && done < buflen)
    {
      len = OTA_CHUNK - ota->chunk.size;
      if (len > buflen - done)
        {
          len = buflen - done;
        }

      memcpy(ota->chunk.bytes + ota->chunk.size, buffer + done, len);
      ota->chunk.size += len;
      done += len;

      if (ota->chunk.size == OTA_CHUNK)
        {
          ota->error = esph_ota_flush(dev, ota);
        }
    }

  ret = ota->error;
  nxmutex_unlock(&g_esph_ota_lock);
  return ret < 0 ? ret : (ssize_t)done;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_ota_register
 *
 * Description:
 *   Register the device to update the firmware of the co-processor.
 *
 ****************************************************************************/

int esph_ota_register(FAR struct esph_dev_s *dev)
{
  return register_driver(OTA_DEVPATH, &g_esph_ota_fops, 0644, dev);
}
