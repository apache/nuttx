/****************************************************************************
 * drivers/timers/rpmsg_wdt.c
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
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/kmalloc.h>
#include <nuttx/nuttx.h>
#include <nuttx/rpmsg/rpmsg.h>
#include <nuttx/semaphore.h>
#include <nuttx/timers/rpmsg_wdt.h>
#include <nuttx/timers/watchdog.h>

#include "rpmsg_wdt.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct rpmsg_wdt_client_s
{
  struct watchdog_lowerhalf_s lower;  /* Must be first */
  struct rpmsg_endpoint       ept;
  FAR void                   *handle; /* watchdog_register() */
  char                        cpuname[RPMSG_NAME_SIZE];
  char                        name[RPMSG_NAME_SIZE];
  char                        localpath[RPMSG_NAME_SIZE];
};

/* One per request, on the stack of the requester */

struct rpmsg_wdt_cookie_s
{
  sem_t                       sem;
  FAR struct rpmsg_wdt_msg_s *reply;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int rpmsg_wdt_start(FAR struct watchdog_lowerhalf_s *lower);
static int rpmsg_wdt_stop(FAR struct watchdog_lowerhalf_s *lower);
static int rpmsg_wdt_keepalive(FAR struct watchdog_lowerhalf_s *lower);
static int rpmsg_wdt_getstatus(FAR struct watchdog_lowerhalf_s *lower,
                               FAR struct watchdog_status_s *status);
static int rpmsg_wdt_settimeout(FAR struct watchdog_lowerhalf_s *lower,
                                uint32_t timeout);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct watchdog_ops_s g_rpmsg_wdt_ops =
{
  .start      = rpmsg_wdt_start,
  .stop       = rpmsg_wdt_stop,
  .keepalive  = rpmsg_wdt_keepalive,
  .getstatus  = rpmsg_wdt_getstatus,
  .settimeout = rpmsg_wdt_settimeout,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int rpmsg_wdt_request(FAR struct rpmsg_wdt_client_s *client,
                             uint32_t command, uint32_t timeout,
                             FAR struct rpmsg_wdt_msg_s *reply)
{
  struct rpmsg_wdt_cookie_s cookie;
  struct rpmsg_wdt_msg_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.command = command;
  msg.result  = -ENXIO;
  msg.timeout = timeout;
  msg.cookie  = (uintptr_t)&cookie;

  nxsem_init(&cookie.sem, 0, 0);
  cookie.reply = reply != NULL ? reply : &msg;

  ret = rpmsg_send(&client->ept, &msg, sizeof(msg));
  if (ret >= 0)
    {
      ret = rpmsg_wait(&client->ept, &cookie.sem);
      if (ret >= 0)
        {
          ret = cookie.reply->result;
        }
    }

  nxsem_destroy(&cookie.sem);
  return ret;
}

static int rpmsg_wdt_client_ept_cb(FAR struct rpmsg_endpoint *ept,
                                   FAR void *data, size_t len,
                                   uint32_t src, FAR void *priv)
{
  FAR struct rpmsg_wdt_msg_s *msg = data;
  FAR struct rpmsg_wdt_cookie_s *cookie;

  DEBUGASSERT(len >= sizeof(*msg));
  cookie = (FAR struct rpmsg_wdt_cookie_s *)(uintptr_t)msg->cookie;
  memcpy(cookie->reply, msg, sizeof(*msg));
  return rpmsg_post(ept, &cookie->sem);
}

static void rpmsg_wdt_ns_bound(FAR struct rpmsg_endpoint *ept)
{
  FAR struct rpmsg_wdt_client_s *client = ept->priv;

  if (client->handle != NULL)
    {
      return;
    }

  client->handle = watchdog_register(client->localpath, &client->lower);
  if (client->handle == NULL)
    {
      wderr("ERROR: register %s failed\n", client->localpath);
    }
}

static void rpmsg_wdt_device_created(FAR struct rpmsg_device *rdev,
                                     FAR void *priv)
{
  FAR struct rpmsg_wdt_client_s *client = priv;
  int ret;

  if (strcmp(client->cpuname, rpmsg_get_cpuname(rdev)))
    {
      return;
    }

  client->ept.priv        = client;
  client->ept.ns_bound_cb = rpmsg_wdt_ns_bound;
  rpmsg_set_priority(&client->ept, RPMSG_PRIO_RT);
  ret = rpmsg_create_ept(&client->ept, rdev, client->name,
                         RPMSG_ADDR_ANY, RPMSG_ADDR_ANY,
                         rpmsg_wdt_client_ept_cb, NULL);
  if (ret < 0)
    {
      wderr("ERROR: create ept %s failed: %d\n", client->name, ret);
    }
}

static void rpmsg_wdt_device_destroy(FAR struct rpmsg_device *rdev,
                                     FAR void *priv)
{
  FAR struct rpmsg_wdt_client_s *client = priv;

  if (strcmp(client->cpuname, rpmsg_get_cpuname(rdev)))
    {
      return;
    }

  rpmsg_destroy_ept(&client->ept);
  if (client->handle != NULL)
    {
      watchdog_unregister(client->handle);
      client->handle = NULL;
    }
}

static int rpmsg_wdt_start(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct rpmsg_wdt_client_s *client =
    (FAR struct rpmsg_wdt_client_s *)lower;

  return rpmsg_wdt_request(client, RPMSG_WDT_START, 0, NULL);
}

static int rpmsg_wdt_stop(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct rpmsg_wdt_client_s *client =
    (FAR struct rpmsg_wdt_client_s *)lower;

  return rpmsg_wdt_request(client, RPMSG_WDT_STOP, 0, NULL);
}

static int rpmsg_wdt_keepalive(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct rpmsg_wdt_client_s *client =
    (FAR struct rpmsg_wdt_client_s *)lower;

  return rpmsg_wdt_request(client, RPMSG_WDT_KEEPALIVE, 0, NULL);
}

static int rpmsg_wdt_getstatus(FAR struct watchdog_lowerhalf_s *lower,
                               FAR struct watchdog_status_s *status)
{
  FAR struct rpmsg_wdt_client_s *client =
    (FAR struct rpmsg_wdt_client_s *)lower;
  struct rpmsg_wdt_msg_s reply;
  int ret;

  ret = rpmsg_wdt_request(client, RPMSG_WDT_GETSTATUS, 0, &reply);
  if (ret >= 0)
    {
      status->flags    = reply.flags;
      status->timeout  = reply.timeout;
      status->timeleft = reply.timeleft;
    }

  return ret;
}

static int rpmsg_wdt_settimeout(FAR struct watchdog_lowerhalf_s *lower,
                                uint32_t timeout)
{
  FAR struct rpmsg_wdt_client_s *client =
    (FAR struct rpmsg_wdt_client_s *)lower;

  return rpmsg_wdt_request(client, RPMSG_WDT_SETTIMEOUT, timeout, NULL);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmsg_wdt_register
 ****************************************************************************/

int rpmsg_wdt_register(FAR const char *remotecpu,
                       FAR const char *remotepath,
                       FAR const char *localpath)
{
  FAR struct rpmsg_wdt_client_s *client;
  int ret;

  DEBUGASSERT(remotecpu != NULL && remotepath != NULL);
  DEBUGASSERT(strlen(remotepath) + RPMSG_WDT_NAME_PREFIX_LEN <
              RPMSG_NAME_SIZE);

  if (localpath == NULL)
    {
      localpath = remotepath;
    }

  DEBUGASSERT(strlen(localpath) < RPMSG_NAME_SIZE);

  client = kmm_zalloc(sizeof(*client));
  if (client == NULL)
    {
      return -ENOMEM;
    }

  client->lower.ops = &g_rpmsg_wdt_ops;
  strlcpy(client->cpuname, remotecpu, sizeof(client->cpuname));
  strlcpy(client->localpath, localpath, sizeof(client->localpath));
  snprintf(client->name, sizeof(client->name), "%s%s",
           RPMSG_WDT_NAME_PREFIX, remotepath);

  ret = rpmsg_register_callback(client, rpmsg_wdt_device_created,
                                rpmsg_wdt_device_destroy, NULL, NULL);
  if (ret < 0)
    {
      kmm_free(client);
    }

  return ret;
}
