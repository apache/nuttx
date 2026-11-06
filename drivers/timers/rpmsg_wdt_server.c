/****************************************************************************
 * drivers/timers/rpmsg_wdt_server.c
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

#include <debug.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/nuttx.h>
#include <nuttx/rpmsg/rpmsg.h>
#include <nuttx/timers/rpmsg_wdt.h>
#include <nuttx/timers/watchdog.h>

#include "rpmsg_wdt.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* rpmsg_wdt_export() arguments, the cpu the device is exported to */

struct rpmsg_wdt_export_s
{
  FAR const char *remotecpu;
  FAR const char *localpath;
};

/* One per remote cpu: its endpoint and its channel on the watchdog */

struct rpmsg_wdt_server_s
{
  struct rpmsg_endpoint ept;
  struct file           file;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int rpmsg_wdt_server_ept_cb(FAR struct rpmsg_endpoint *ept,
                                   FAR void *data, size_t len,
                                   uint32_t src, FAR void *priv)
{
  FAR struct rpmsg_wdt_server_s *server = priv;
  FAR struct rpmsg_wdt_msg_s *msg = data;
  struct watchdog_status_s status;
  int ret;

  DEBUGASSERT(len >= sizeof(*msg));

  switch (msg->command)
    {
      case RPMSG_WDT_START:
        ret = OK;
        if (msg->timeout != 0)
          {
            ret = file_ioctl(&server->file, WDIOC_SETTIMEOUT, msg->timeout);
          }

        if (ret >= 0)
          {
            ret = file_ioctl(&server->file, WDIOC_START, 0);
          }
        break;

      case RPMSG_WDT_STOP:
        ret = file_ioctl(&server->file, WDIOC_STOP, 0);
        break;

      case RPMSG_WDT_KEEPALIVE:
        ret = file_ioctl(&server->file, WDIOC_KEEPALIVE, 0);
        break;

      case RPMSG_WDT_SETTIMEOUT:
        ret = file_ioctl(&server->file, WDIOC_SETTIMEOUT, msg->timeout);
        break;

      case RPMSG_WDT_GETSTATUS:
        ret = file_ioctl(&server->file, WDIOC_GETSTATUS,
                         (unsigned long)(uintptr_t)&status);
        if (ret >= 0)
          {
            msg->flags    = status.flags;
            msg->timeout  = status.timeout;
            msg->timeleft = status.timeleft;
          }
        break;

      default:
        ret = -ENOSYS;
        break;
    }

  msg->result = ret;
  return rpmsg_send(ept, msg, sizeof(*msg));
}

/* The remote cpu is gone or no longer feeds on purpose: disarm its channel,
 * an armed channel would outlive the endpoint and reset this cpu.
 */

static void rpmsg_wdt_server_unbind(FAR struct rpmsg_endpoint *ept)
{
  FAR struct rpmsg_wdt_server_s *server = ept->priv;

  file_ioctl(&server->file, WDIOC_STOP, 0);
  rpmsg_destroy_ept(ept);
}

static void rpmsg_wdt_server_release(FAR struct rpmsg_endpoint *ept)
{
  FAR struct rpmsg_wdt_server_s *server = ept->priv;

  file_ioctl(&server->file, WDIOC_STOP, 0);
  file_close(&server->file);
  kmm_free(server);
}

static bool rpmsg_wdt_ns_match(FAR struct rpmsg_device *rdev,
                               FAR void *priv, FAR const char *name,
                               uint32_t dest)
{
  return !strncmp(name, RPMSG_WDT_NAME_PREFIX, RPMSG_WDT_NAME_PREFIX_LEN);
}

/* The endpoint name carries the device path, every remote cpu gets its own
 * open() of it, i.e. its own channel.
 */

static void rpmsg_wdt_ns_bind(FAR struct rpmsg_device *rdev,
                              FAR void *priv, FAR const char *name,
                              uint32_t dest)
{
  FAR const char *path = name + RPMSG_WDT_NAME_PREFIX_LEN;
  FAR struct rpmsg_wdt_server_s *server;
  int ret;

  server = kmm_zalloc(sizeof(*server));
  if (server == NULL)
    {
      return;
    }

  ret = file_open(&server->file, path, O_RDWR);
  if (ret < 0)
    {
      wderr("ERROR: open %s failed: %d\n", path, ret);
      kmm_free(server);
      return;
    }

  /* A channel is armed by open(), it waits for the remote START instead */

  file_ioctl(&server->file, WDIOC_STOP, 0);

  server->ept.priv       = server;
  server->ept.release_cb = rpmsg_wdt_server_release;

  ret = rpmsg_create_ept(&server->ept, rdev, name, RPMSG_ADDR_ANY, dest,
                         rpmsg_wdt_server_ept_cb, rpmsg_wdt_server_unbind);
  if (ret < 0)
    {
      wderr("ERROR: create ept %s for %s failed: %d\n", name,
            rpmsg_get_cpuname(rdev), ret);
      file_close(&server->file);
      kmm_free(server);
    }
}

/* Export to a remote cpu that only binds to the announced name, e.g. the
 * Linux driver: announce the endpoint as if the remote had asked for it.
 */

static void rpmsg_wdt_export_created(FAR struct rpmsg_device *rdev,
                                     FAR void *priv)
{
  FAR struct rpmsg_wdt_export_s *export = priv;
  char name[RPMSG_NAME_SIZE];

  if (!strcmp(export->remotecpu, rpmsg_get_cpuname(rdev)))
    {
      snprintf(name, sizeof(name), "%s%s", RPMSG_WDT_NAME_PREFIX,
               export->localpath);
      rpmsg_wdt_ns_bind(rdev, export, name, RPMSG_ADDR_ANY);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmsg_wdt_server_init
 ****************************************************************************/

int rpmsg_wdt_server_init(void)
{
  return rpmsg_register_callback(NULL, NULL, NULL, rpmsg_wdt_ns_match,
                                 rpmsg_wdt_ns_bind);
}

/****************************************************************************
 * Name: rpmsg_wdt_export
 ****************************************************************************/

int rpmsg_wdt_export(FAR const char *remotecpu, FAR const char *localpath)
{
  FAR struct rpmsg_wdt_export_s *export;
  int ret;

  DEBUGASSERT(remotecpu != NULL && localpath != NULL);

  if (strlen(localpath) + RPMSG_WDT_NAME_PREFIX_LEN >= RPMSG_NAME_SIZE)
    {
      return -ENAMETOOLONG;
    }

  export = kmm_zalloc(sizeof(*export));
  if (export == NULL)
    {
      return -ENOMEM;
    }

  export->remotecpu = remotecpu;
  export->localpath = localpath;

  ret = rpmsg_register_callback(export, rpmsg_wdt_export_created,
                                NULL, NULL, NULL);
  if (ret < 0)
    {
      kmm_free(export);
    }

  return ret;
}
