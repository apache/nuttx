/****************************************************************************
 * libs/libc/netdb/lib_dnsdelserver.c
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
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <arpa/inet.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/dns.h>

#include "netdb/lib_dns.h"

#ifdef CONFIG_NETDB_DNSCLIENT

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_NETDB_RESOLVCONF
struct dns_del_ctx_s
{
  union dns_addr_u servers[CONFIG_NETDB_DNSSERVER_NAMESERVERS];
  FAR const struct sockaddr *target_addr;
  int target_idx;
  int cur_idx;
  int count;
  bool found;
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static bool dns_addr_equal(FAR const struct sockaddr *a,
                           FAR const struct sockaddr *b)
{
  if (a->sa_family != b->sa_family)
    {
      return false;
    }

#ifdef CONFIG_NET_IPv4
  if (a->sa_family == AF_INET)
    {
      FAR const struct sockaddr_in *in1 = (FAR const struct sockaddr_in *)a;
      FAR const struct sockaddr_in *in2 = (FAR const struct sockaddr_in *)b;

      return net_ipv4addr_cmp(in1->sin_addr.s_addr, in2->sin_addr.s_addr) &&
             (in2->sin_port == 0 || in1->sin_port == in2->sin_port);
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (a->sa_family == AF_INET6)
    {
      FAR const struct sockaddr_in6 *in1 =
        (FAR const struct sockaddr_in6 *)a;
      FAR const struct sockaddr_in6 *in2 =
        (FAR const struct sockaddr_in6 *)b;

      return net_ipv6addr_cmp(in1->sin6_addr.s6_addr,
                              in2->sin6_addr.s6_addr) &&
             (in2->sin6_port == 0 || in1->sin6_port == in2->sin6_port);
    }
#endif

  return false;
}

#ifndef CONFIG_NETDB_RESOLVCONF

static int dns_find_nameserver_index(FAR const struct sockaddr *addr,
                                     socklen_t addrlen)
{
  size_t cmplen = 0;
  int i;

#ifdef CONFIG_NET_IPv4
  if (addr->sa_family == AF_INET)
    {
      cmplen = sizeof(struct sockaddr_in);
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (addr->sa_family == AF_INET6)
    {
      cmplen = sizeof(struct sockaddr_in6);
    }
#endif

  if (cmplen == 0)
    {
      /* Unsupported address family */

      return -ENOSYS;
    }

  if (addrlen < cmplen)
    {
      return -EINVAL;
    }

  dns_lock();

  /* Search for the matching nameserver in the array */

  for (i = 0; i < g_dns_nservers; i++)
    {
      if (dns_addr_equal(&g_dns_servers[i].addr, addr))
        {
          dns_unlock();
          return i;
        }
    }

  dns_unlock();
  return -ENOENT;
}

#endif /* !CONFIG_NETDB_RESOLVCONF */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dns_del_nameserver
 *
 * Description:
 *   Remove a DNS server from the list by matching the address
 *
 ****************************************************************************/

#ifdef CONFIG_NETDB_RESOLVCONF

static int dns_del_collect(FAR void *arg, FAR struct sockaddr *addr,
                           socklen_t addrlen)
{
  FAR struct dns_del_ctx_s *ctx = (FAR struct dns_del_ctx_s *)arg;
  int idx = ctx->cur_idx++;

  if (!ctx->found)
    {
      if ((ctx->target_idx >= 0 && idx == ctx->target_idx) ||
          (ctx->target_addr != NULL &&
           dns_addr_equal(addr, ctx->target_addr)))
        {
          ctx->found = true;
          return OK;
        }
    }

  if (ctx->count < CONFIG_NETDB_DNSSERVER_NAMESERVERS &&
      addrlen <= sizeof(union dns_addr_u))
    {
      memcpy(&ctx->servers[ctx->count].addr, addr, addrlen);
      ctx->count++;
    }

  return OK;
}

static int dns_del_rewrite(FAR struct dns_del_ctx_s *ctx)
{
  char addrstr[DNS_MAX_ADDRSTR];
  FAR FILE *stream;
  int ret;
  int i;

  dns_lock();
  ret = dns_foreach_nameserver(dns_del_collect, ctx);
  if (ret < 0)
    {
      dns_unlock();
      return ret;
    }

  if (!ctx->found)
    {
      dns_unlock();
      return -ENOENT;
    }

  stream = fopen(CONFIG_NETDB_RESOLVCONF_PATH, "w");
  if (stream == NULL)
    {
      ret = -get_errno();
      nerr("ERROR: Failed to open %s: %d\n",
           CONFIG_NETDB_RESOLVCONF_PATH, ret);
      dns_unlock();
      return ret;
    }

  for (i = 0; i < ctx->count; i++)
    {
      FAR const union dns_addr_u *srv = &ctx->servers[i];
      uint16_t port = 0;

#ifdef CONFIG_NET_IPv4
      if (srv->addr.sa_family == AF_INET)
        {
          if (inet_ntop(AF_INET, &srv->ipv4.sin_addr, addrstr,
                        sizeof(addrstr)) == NULL)
            {
              continue;
            }

          port = srv->ipv4.sin_port;
        }
      else
#endif
#ifdef CONFIG_NET_IPv6
      if (srv->addr.sa_family == AF_INET6)
        {
          if (inet_ntop(AF_INET6, &srv->ipv6.sin6_addr, addrstr,
                        sizeof(addrstr)) == NULL)
            {
              continue;
            }

          port = srv->ipv6.sin6_port;
        }
      else
#endif
        {
          continue;
        }

#ifdef CONFIG_NETDB_RESOLVCONF_NONSTDPORT
      ret = fprintf(stream, "%s [%s]:%u\n",
                    NETDB_DNS_KEYWORD, addrstr, NTOHS(port));
#else
      UNUSED(port);
      ret = fprintf(stream, "%s %s\n", NETDB_DNS_KEYWORD, addrstr);
#endif
      if (ret < 0)
        {
          ret = -get_errno();
          fclose(stream);
          dns_unlock();
          return ret;
        }
    }

  fclose(stream);
  dns_unlock();

#if CONFIG_NETDB_DNSCLIENT_ENTRIES > 0
  dns_clear_answer();
#endif

  return OK;
}

int dns_del_nameserver(FAR const struct sockaddr *addr, socklen_t addrlen)
{
  struct dns_del_ctx_s ctx;
  size_t minlen = 0;

  if (addr == NULL)
    {
      return -EINVAL;
    }

#ifdef CONFIG_NET_IPv4
  if (addr->sa_family == AF_INET)
    {
      minlen = sizeof(struct sockaddr_in);
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (addr->sa_family == AF_INET6)
    {
      minlen = sizeof(struct sockaddr_in6);
    }
#endif

  if (minlen == 0)
    {
      return -ENOSYS;
    }

  if (addrlen < minlen)
    {
      return -EINVAL;
    }

  memset(&ctx, 0, sizeof(ctx));
  ctx.target_addr = addr;
  ctx.target_idx  = -1;

  return dns_del_rewrite(&ctx);
}

int dns_del_nameserver_by_index(int index)
{
  struct dns_del_ctx_s ctx;

  if (index < 0 || index >= CONFIG_NETDB_DNSSERVER_NAMESERVERS)
    {
      return -EINVAL;
    }

  memset(&ctx, 0, sizeof(ctx));
  ctx.target_idx = index;

  return dns_del_rewrite(&ctx);
}

#else /* !CONFIG_NETDB_RESOLVCONF */

int dns_del_nameserver(FAR const struct sockaddr *addr, socklen_t addrlen)
{
  int index;

  if (addr == NULL)
    {
      return -EINVAL;
    }

  /* Find the nameserver in the array */

  index = dns_find_nameserver_index(addr, addrlen);
  if (index < 0)
    {
      return index;  /* Return the error code */
    }

  /* Remove the server by index */

  return dns_del_nameserver_by_index(index);
}

int dns_del_nameserver_by_index(int index)
{
  int i;

  if (index < 0 || index >= CONFIG_NETDB_DNSSERVER_NAMESERVERS)
    {
      return -EINVAL;
    }

  dns_lock();

  if (index >= g_dns_nservers)
    {
      dns_unlock();
      return -ENOENT;
    }

  /* Shift all subsequent entries down by one position */

  for (i = index; i < g_dns_nservers - 1; i++)
    {
      memcpy(&g_dns_servers[i], &g_dns_servers[i + 1],
             sizeof(union dns_addr_u));
    }

  memset(&g_dns_servers[g_dns_nservers - 1], 0, sizeof(union dns_addr_u));

  /* Decrement the server count */

  g_dns_nservers--;

  dns_unlock();

#if CONFIG_NETDB_DNSCLIENT_ENTRIES > 0
  /* Clear the DNS cache after removing a server */

  dns_clear_answer();
#endif

  return OK;
}

#endif /* CONFIG_NETDB_RESOLVCONF */
#endif /* CONFIG_NETDB_DNSCLIENT */
