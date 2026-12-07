/****************************************************************************
 * libs/libc/netdb/lib_getservbyportr.c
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

#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/net/ip.h>

#include <netdb.h>

#include "lib_netdb.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

static FAR const char *g_serv_aliases;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getservbyport_r
 ****************************************************************************/

int getservbyport_r(int port, FAR const char *proto,
                    FAR struct servent *result_buf, FAR char *buf,
                    size_t buflen, FAR struct servent **result)
{
  int host_port;
  int protocol;
  int i;

  if (result != NULL)
    {
      *result = NULL;
    }

  if (result_buf == NULL || result == NULL)
    {
      return EINVAL;
    }

  if (proto == NULL)
    {
      protocol = 0;
    }
  else if (strcmp(proto, "tcp") == 0)
    {
      protocol = IPPROTO_TCP;
    }
  else if (strcmp(proto, "udp") == 0)
    {
      protocol = IPPROTO_UDP;
    }
  else
    {
      return ENOENT;
    }

  /* Per POSIX, port is passed in network byte order; g_services_db stores
   * s_port in host byte order.
   */

  host_port = (int)NTOHS((uint16_t)port);

  for (i = 0; g_services_db[i].s_name != NULL; i++)
    {
      if (host_port == g_services_db[i].s_port &&
          (protocol == 0 || protocol == g_services_db[i].s_protocol))
        {
          if (buf != NULL && buflen > 0)
            {
              size_t namelen = strlen(g_services_db[i].s_name) + 1;

              if (buflen < namelen)
                {
                  return ERANGE;
                }

              memcpy(buf, g_services_db[i].s_name, namelen);
              result_buf->s_name = buf;
            }
          else
            {
              result_buf->s_name = (FAR char *)g_services_db[i].s_name;
            }

          result_buf->s_aliases = (FAR char **)&g_serv_aliases;
          result_buf->s_port    = (int)(uint16_t)port;
          result_buf->s_proto   =
            (g_services_db[i].s_protocol == IPPROTO_TCP) ? "tcp" : "udp";

          *result = result_buf;
          return 0;
        }
    }

  return ENOENT;
}

