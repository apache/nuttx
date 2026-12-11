/****************************************************************************
 * libs/libc/netdb/lib_getnameinfo.c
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

#include <netdb.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <arpa/inet.h>
#include <assert.h>

#include "netdb/lib_netdb.h"

#define NI_VALID_FLAGS \
  (NI_NOFQDN | NI_NUMERICHOST | NI_NAMEREQD | NI_NUMERICSERV | \
   NI_NUMERICSCOPE | NI_DGRAM)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getnameinfo
 ****************************************************************************/

int getnameinfo(FAR const struct sockaddr *addr, socklen_t addrlen,
                FAR char *host, socklen_t hostlen,
                FAR char *serv, socklen_t servlen, int flags)
{
  char tmpbuf[CONFIG_NETDB_BUFSIZE];
  FAR const void *saddr;
  socklen_t saddr_len;
  int port;
  int ret;

  if ((flags & ~NI_VALID_FLAGS) != 0 ||
      ((flags & NI_NUMERICHOST) != 0 && (flags & NI_NAMEREQD) != 0))
    {
      return EAI_BADFLAGS;
    }

  if (addr == NULL)
    {
      return EAI_FAMILY;
    }

  if ((host == NULL || hostlen == 0) && (serv == NULL || servlen == 0))
    {
      return EAI_NONAME;
    }

  if (addr->sa_family == AF_INET && addrlen >= sizeof(struct sockaddr_in))
    {
      FAR const struct sockaddr_in *sa_in =
        (FAR const struct sockaddr_in *)addr;

      port      = sa_in->sin_port;
      saddr     = &sa_in->sin_addr;
      saddr_len = sizeof(sa_in->sin_addr);
    }
#ifdef CONFIG_NET_IPv6
  else if (addr->sa_family == AF_INET6 &&
           addrlen >= sizeof(struct sockaddr_in6))
    {
      FAR const struct sockaddr_in6 *sa_in6 =
        (FAR const struct sockaddr_in6 *)addr;

      port      = sa_in6->sin6_port;
      saddr     = &sa_in6->sin6_addr;
      saddr_len = sizeof(sa_in6->sin6_addr);
    }
#endif
  else
    {
      return EAI_FAMILY;
    }

  if (host != NULL && hostlen > 0 && (flags & NI_NUMERICHOST) == 0)
    {
      struct hostent hostent;
      FAR struct hostent *res = NULL;
      int error = 0;

      ret = gethostbyaddr_r(saddr, saddr_len, addr->sa_family, &hostent,
                            tmpbuf, sizeof(tmpbuf), &res, &error);
      if (ret == OK && res != NULL && res->h_name != NULL)
        {
          FAR char *dot;
          size_t len;

          if ((flags & NI_NOFQDN) != 0 &&
              (dot = strchr(res->h_name, '.')) != NULL)
            {
              len = dot - res->h_name;
            }
          else
            {
              len = strlen(res->h_name);
            }

          if (len + 1 > hostlen)
            {
              return EAI_OVERFLOW;
            }

          memcpy(host, res->h_name, len);
          host[len] = '\0';
        }
      else
        {
          if ((flags & NI_NAMEREQD) != 0)
            {
              switch (error)
                {
                  case HOST_NOT_FOUND:
                    return EAI_NONAME;

                  case NO_DATA:
                  case TRY_AGAIN:
                    return EAI_AGAIN;

                  case NO_RECOVERY:
                  default:
                    return EAI_FAIL;
                }
            }

          /* Fall back to numeric for the host name. */

          flags |= NI_NUMERICHOST;
        }
    }

  if (host != NULL && hostlen > 0 && (flags & NI_NUMERICHOST) != 0)
    {
      if (inet_ntop(addr->sa_family, saddr, host, hostlen) == NULL)
        {
          return get_errno() == ENOSPC ? EAI_OVERFLOW : EAI_SYSTEM;
        }
    }

  if (serv != NULL && servlen > 0 && (flags & NI_NUMERICSERV) == 0)
    {
      struct servent servent;
      FAR struct servent *result = NULL;

      ret = getservbyport_r(port, (flags & NI_DGRAM) != 0 ? "udp" : "tcp",
                            &servent, tmpbuf, sizeof(tmpbuf), &result);
      if (ret == OK && result != NULL && result->s_name != NULL)
        {
          size_t sz = strlen(result->s_name) + 1;

          if (sz > servlen)
            {
              return EAI_OVERFLOW;
            }

          memcpy(serv, result->s_name, sz);
        }
      else
        {
          /* Fall back to numeric for the service port. */

          flags |= NI_NUMERICSERV;
        }
    }

  if (serv != NULL && servlen > 0 && (flags & NI_NUMERICSERV) != 0)
    {
      ret = snprintf(serv, servlen, "%u", (unsigned int)NTOHS(port));
      if (ret < 0 || (socklen_t)ret >= servlen)
        {
          return EAI_OVERFLOW;
        }
    }

  return OK;
}

