/****************************************************************************
 * libs/libc/netdb/lib_dnsbind.c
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

#include <sys/time.h>
#include <unistd.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/net/dns.h>

#include "netdb/lib_dns.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_NET_SOCKOPTS
#  error CONFIG_NET_SOCKOPTS required by this logic
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dns_backoff_timeout
 *
 * Description:
 *   Calculate progressive timeout: (base timeout * 2^retry_count),
 *   capped at CONFIG_NETDB_DNSCLIENT_MAX_TIMEOUT when it is > 0.
 *
 ****************************************************************************/

static int dns_backoff_timeout(int timeout, int retry_count)
{
  int timeout_sec = timeout;

  if (retry_count > 0)
    {
      /* Apply exponential backoff with configurable maximum */

      timeout_sec = timeout_sec << retry_count;
      if (CONFIG_NETDB_DNSCLIENT_MAX_TIMEOUT > 0 &&
          timeout_sec > CONFIG_NETDB_DNSCLIENT_MAX_TIMEOUT)
        {
          timeout_sec = CONFIG_NETDB_DNSCLIENT_MAX_TIMEOUT;
        }
    }

  return timeout_sec;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dns_bind
 *
 * Description:
 *   Initialize the DNS resolver and return a socket bound to the DNS name
 *   server.  The name server was previously selected via dns_server().
 *
 * Input Parameters:
 *   family - Address family (AF_INET or AF_INET6)
 *   stream - Whether to use stream socket
 *   timeout - The receive and send timeout of the first attempt, in
 *     seconds
 *   retry_count - Current retry attempt (0 for first attempt)
 *
 * Returned Value:
 *   On success, the bound, non-negative socket descriptor is returned.  A
 *   negated errno value is returned on any failure.
 *
 ****************************************************************************/

int dns_bind(sa_family_t family, bool stream, int timeout, int retry_count)
{
  int stype = stream ? SOCK_STREAM : SOCK_DGRAM;
  struct timeval tv;
  int sd;
  int ret;

  /* Create a new socket */

  sd = socket(family, stype | SOCK_CLOEXEC, 0);
  if (sd < 0)
    {
      ret = -get_errno();
      nerr("ERROR: socket() failed: %d\n", ret);
      return ret;
    }

  /* Set up a receive timeout with progressive strategy */

  tv.tv_sec  = dns_backoff_timeout(timeout, retry_count);
  tv.tv_usec = 0;

  ret = setsockopt(sd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(struct timeval));
  if (ret >= 0)
    {
      /* Set up a send timeout with progressive strategy */

      tv.tv_sec  = dns_backoff_timeout(CONFIG_NETDB_DNSCLIENT_SEND_TIMEOUT,
                                       retry_count);
      tv.tv_usec = 0;

      ret = setsockopt(sd, SOL_SOCKET, SO_SNDTIMEO, &tv,
                       sizeof(struct timeval));
    }

  if (ret < 0)
    {
      ret = -get_errno();
      nerr("ERROR: setsockopt() failed: %d\n", ret);
      close(sd);
      return ret;
    }

  return sd;
}
