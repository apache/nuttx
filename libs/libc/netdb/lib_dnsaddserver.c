/****************************************************************************
 * libs/libc/netdb/lib_dnsaddserver.c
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

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/net/ip.h>
#include <nuttx/net/dns.h>

#include "netdb/lib_dns.h"

#ifdef CONFIG_NETDB_DNSCLIENT

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef CONFIG_NETDB_RESOLVCONF
/* The DNS server addresses */

union dns_addr_u g_dns_servers[CONFIG_NETDB_DNSSERVER_NAMESERVERS] =
  {
#if defined(CONFIG_NETDB_DNSSERVER_IPv4)
    {
      .ipv4.sin_family      = AF_INET,
      .ipv4.sin_port        = HTONS(DNS_DEFAULT_PORT),
      .ipv4.sin_addr.s_addr = HTONL(CONFIG_NETDB_DNSSERVER_IPv4ADDR),
    }
#elif defined(CONFIG_NETDB_DNSSERVER_IPv6)
    {
      .ipv6.sin6_family               = AF_INET6,
      .ipv6.sin6_port                 = HTONS(DNS_DEFAULT_PORT),
      .ipv6.sin6_addr.in6_u.u6_addr16 =
        {
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_1),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_2),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_3),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_4),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_5),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_6),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_7),
          HTONS(CONFIG_NETDB_DNSSERVER_IPv6ADDR_8)
        }
    }
#endif
  };

/* Number of currently configured nameservers */

#if defined(CONFIG_NETDB_DNSSERVER_IPv4) || defined(CONFIG_NETDB_DNSSERVER_IPv6)
uint8_t g_dns_nservers = 1;
#else
uint8_t g_dns_nservers;
#endif

#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int dns_check_nameserver(FAR void *arg, FAR struct sockaddr *addr,
                                socklen_t addrlen)
{
  FAR const struct sockaddr *newaddr = (FAR const struct sockaddr *)arg;

  UNUSED(addrlen);
  if (addr->sa_family != newaddr->sa_family)
    {
      return OK;
    }

#ifdef CONFIG_NET_IPv4
  if (addr->sa_family == AF_INET)
    {
      FAR const struct sockaddr_in *in4 =
        (FAR const struct sockaddr_in *)addr;
      FAR const struct sockaddr_in *new4 =
        (FAR const struct sockaddr_in *)newaddr;

      if (in4->sin_port == new4->sin_port &&
          net_ipv4addr_cmp(in4->sin_addr.s_addr, new4->sin_addr.s_addr))
        {
          return -EEXIST;
        }
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (addr->sa_family == AF_INET6)
    {
      FAR const struct sockaddr_in6 *in6 =
        (FAR const struct sockaddr_in6 *)addr;
      FAR const struct sockaddr_in6 *new6 =
        (FAR const struct sockaddr_in6 *)newaddr;

      if (in6->sin6_port == new6->sin6_port &&
          net_ipv6addr_cmp(&in6->sin6_addr, &new6->sin6_addr))
        {
          return -EEXIST;
        }
    }
#endif

  return OK;
}

static int dns_is_valid_nameserver(FAR const struct sockaddr *addr)
{
#ifdef CONFIG_NET_IPv4
  if (addr->sa_family == AF_INET)
    {
      FAR const struct sockaddr_in *in4 =
        (FAR const struct sockaddr_in *)addr;

      if (net_ipv4addr_cmp(in4->sin_addr.s_addr, INADDR_ANY) ||
          net_ipv4addr_cmp(in4->sin_addr.s_addr, INADDR_BROADCAST) ||
          IN_MULTICAST(NTOHL(in4->sin_addr.s_addr)))
        {
          return -EINVAL;
        }

      return OK;
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (addr->sa_family == AF_INET6)
    {
      FAR const struct sockaddr_in6 *in6 =
        (FAR const struct sockaddr_in6 *)addr;

      if (IN6_IS_ADDR_UNSPECIFIED(&in6->sin6_addr) ||
          IN6_IS_ADDR_MULTICAST(&in6->sin6_addr))
        {
          return -EINVAL;
        }

      return OK;
    }
#endif

  return -ENOSYS;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dns_add_nameserver
 *
 * Description:
 *   Configure which DNS server to use for queries
 *
 ****************************************************************************/

#ifdef CONFIG_NETDB_RESOLVCONF
int dns_add_nameserver(FAR const struct sockaddr *addr, socklen_t addrlen)
{
  FAR FILE *stream = NULL;
  char addrstr[DNS_MAX_ADDRSTR];
  union dns_addr_u dns_addr;
  FAR uint16_t *pport;
  size_t copylen;
#if CONFIG_NETDB_DNSSERVER_NAMESERVERS > 1
  char prev_addr[CONFIG_NETDB_DNSSERVER_NAMESERVERS - 1][DNS_MAX_LINE];
  int prev_cnt;
  int i;
#endif
  int ret;

  if (addr == NULL)
    {
      return -EINVAL;
    }

#ifdef CONFIG_NET_IPv4
  /* Check for an IPv4 address */

  if (addr->sa_family == AF_INET)
    {
      if (addrlen < sizeof(struct sockaddr_in))
        {
          return -EINVAL;
        }
      else
        {
          FAR struct sockaddr_in *in4 = (FAR struct sockaddr_in *)addr;

          ret = dns_is_valid_nameserver(addr);
          if (ret < 0)
            {
              return ret;
            }

          copylen = sizeof(struct sockaddr_in);
          pport   = &dns_addr.ipv4.sin_port;
          if (inet_ntop(AF_INET, &in4->sin_addr, addrstr,
                        DNS_MAX_ADDRSTR) == NULL)
            {
              ret = -get_errno();
              nerr("ERROR: inet_ntop failed: %d\n", ret);
              DEBUGASSERT(ret < 0);
              return ret;
            }
        }
    }
  else
#endif

#ifdef CONFIG_NET_IPv6
  /* Check for an IPv6 address */

  if (addr->sa_family == AF_INET6)
    {
      if (addrlen < sizeof(struct sockaddr_in6))
        {
          return -EINVAL;
        }
      else
        {
          FAR struct sockaddr_in6 *in6 = (FAR struct sockaddr_in6 *)addr;

          ret = dns_is_valid_nameserver(addr);
          if (ret < 0)
            {
              return ret;
            }

          copylen = sizeof(struct sockaddr_in6);
          pport   = &dns_addr.ipv6.sin6_port;
          if (inet_ntop(AF_INET6, &in6->sin6_addr, addrstr,
                        DNS_MAX_ADDRSTR) == NULL)
            {
              ret = -get_errno();
              nerr("ERROR: inet_ntop failed: %d\n", ret);
              DEBUGASSERT(ret < 0);
              return ret;
            }
        }
    }
  else
#endif
    {
      nerr("ERROR: Unsupported family: %d\n", addr->sa_family);
      return -ENOSYS;
    }

  stream = fopen(CONFIG_NETDB_RESOLVCONF_PATH, "a+");
  if (stream == NULL)
    {
      ret = -get_errno();
      nerr("ERROR: Failed to open %s: %d\n",
           CONFIG_NETDB_RESOLVCONF_PATH, ret);
      DEBUGASSERT(ret < 0);
      return ret;
    }

  dns_lock();

  memset(&dns_addr, 0, sizeof(dns_addr));
  memcpy(&dns_addr.addr, addr, copylen);

  /* A port number of zero means to use the default DNS server port number */

  if (*pport == 0)
    {
      *pport = HTONS(DNS_DEFAULT_PORT);
    }

  ret = dns_foreach_nameserver(dns_check_nameserver, &dns_addr.addr);
  if (ret < 0)
    {
      /* If the nameserver is existing, don't need to write it into the
       * resolv.conf file.
       */

      if (ret == -EEXIST)
        {
          ret = OK;
        }

      goto errout;
    }

#if CONFIG_NETDB_DNSSERVER_NAMESERVERS > 1
  fseek(stream, 0, SEEK_SET);
  prev_cnt = 0;
  while (prev_cnt < CONFIG_NETDB_DNSSERVER_NAMESERVERS - 1 &&
         fgets(prev_addr[prev_cnt], DNS_MAX_LINE, stream) != NULL)
    {
      FAR char *p = prev_addr[prev_cnt];
      size_t kwlen = strlen(NETDB_DNS_KEYWORD);
      size_t len = strlen(p);
      int ch;

      if (len > 0 && p[len - 1] != '\n' && !feof(stream))
        {
          while ((ch = fgetc(stream)) != '\n' && ch != EOF)
            {
            }

          continue;
        }

      while (*p != '\0' && isspace((unsigned char)*p))
        {
          p++;
        }

      if (strncmp(p, NETDB_DNS_KEYWORD, kwlen) == 0 &&
          isspace((unsigned char)p[kwlen]))
        {
          p += kwlen;
          while (*p != '\0' && isspace((unsigned char)*p))
            {
              p++;
            }

          if (*p != '\0' && *p != '#')
            {
              prev_cnt++;
            }
        }
    }
#endif

  fclose(stream);
  stream = fopen(CONFIG_NETDB_RESOLVCONF_PATH, "w");
  if (stream == NULL)
    {
      ret = -get_errno();
      nerr("ERROR: Failed to open %s: %d\n",
           CONFIG_NETDB_RESOLVCONF_PATH, ret);
      DEBUGASSERT(ret < 0);
      goto errout;
    }

  /* Write the new record to the head of the resolv.conf file. */

#ifdef CONFIG_NETDB_RESOLVCONF_NONSTDPORT
  /* The OpenBSD version supports a [host]:port syntax.  When a non-standard
   * port is specified the host address must be enclosed in square brackets.
   * For example:
   *
   *   nameserver [10.0.0.1]:5353
   *   nameserver [::1]:5353
   */

  ret = fprintf(stream, "%s [%s]:%u\n",
                NETDB_DNS_KEYWORD, addrstr, NTOHS(*pport));
#else
  ret = fprintf(stream, "%s %s\n", NETDB_DNS_KEYWORD, addrstr);
#endif

  if (ret < 0)
    {
      ret = -get_errno();
      nerr("ERROR: fprintf failed: %d\n", ret);
      DEBUGASSERT(ret < 0);
      goto errout;
    }

#if CONFIG_NETDB_DNSSERVER_NAMESERVERS > 1
  for (i = 0; i < prev_cnt; i++)
    {
      size_t len = strlen(prev_addr[i]);

      ret = fputs(prev_addr[i], stream);
      if (ret >= 0 && (len == 0 || prev_addr[i][len - 1] != '\n'))
        {
          ret = fputc('\n', stream);
        }

      if (ret < 0)
        {
          ret = -get_errno();
          nerr("ERROR: fprintf failed: %d\n", ret);
          DEBUGASSERT(ret < 0);
          goto errout;
        }
    }
#endif

  ret = OK;

errout:
  dns_unlock();
  if (stream != NULL)
    {
      fclose(stream);
    }

  if (ret == OK)
    {
#if CONFIG_NETDB_DNSCLIENT_ENTRIES > 0
      dns_clear_answer();
#endif
      dns_notify_nameserver(&dns_addr.addr, copylen);
    }

  return ret;
}

#else /* CONFIG_NETDB_RESOLVCONF */

int dns_add_nameserver(FAR const struct sockaddr *addr, socklen_t addrlen)
{
  union dns_addr_u dns_addr;
  FAR uint16_t *pport;
  size_t copylen;
  int nservers;
  int idx;
  int ret;

  if (addr == NULL)
    {
      return -EINVAL;
    }

  ret = dns_is_valid_nameserver(addr);
  if (ret < 0)
    {
      return ret;
    }

  /* Get the index of the next free nameserver slot. */

  dns_lock();
  if (g_dns_nservers == CONFIG_NETDB_DNSSERVER_NAMESERVERS)
    {
      idx = 0;
      nservers = g_dns_nservers;
    }
  else
    {
      idx = g_dns_nservers;
      nservers = idx + 1;
    }

#ifdef CONFIG_NET_IPv4
  /* Check for an IPv4 address */

  if (addr->sa_family == AF_INET)
    {
      /* Set up for the IPv4 address copy */

      copylen = sizeof(struct sockaddr_in);
      pport   = &dns_addr.ipv4.sin_port;
    }
  else
#endif

#ifdef CONFIG_NET_IPv6
  /* Check for an IPv6 address */

  if (addr->sa_family == AF_INET6)
    {
      /* Set up for the IPv6 address copy */

      copylen = sizeof(struct sockaddr_in6);
      pport   = &dns_addr.ipv6.sin6_port;
    }
  else
#endif
    {
      nerr("ERROR: Unsupported family: %d\n", addr->sa_family);
      dns_unlock();
      return -ENOSYS;
    }

  /* Copy the IP address */

  if (addrlen < copylen)
    {
      nerr("ERROR: Invalid addrlen %ld for family %d\n",
            (long)addrlen, addr->sa_family);
      dns_unlock();
      return -EINVAL;
    }

  memset(&dns_addr, 0, sizeof(dns_addr));
  memcpy(&dns_addr.addr, addr, copylen);

  /* A port number of zero means to use the default DNS server port number */

  if (*pport == 0)
    {
      *pport = HTONS(DNS_DEFAULT_PORT);
    }

  ret = dns_foreach_nameserver(dns_check_nameserver, &dns_addr.addr);
  if (ret < 0)
    {
      /* If the nameserver is existing, we simply return the Ok. */

      if (ret == -EEXIST)
        {
          ret = OK;
        }

      dns_unlock();
      return ret;
    }

  memcpy(&g_dns_servers[idx].addr, &dns_addr.addr, copylen);

  /* We now have a valid DNS address */

  g_dns_nservers = nservers;
  dns_unlock();
#if CONFIG_NETDB_DNSCLIENT_ENTRIES > 0
  dns_clear_answer();
#endif
  dns_notify_nameserver(&dns_addr.addr, copylen);
  return OK;
}

#endif /* CONFIG_NETDB_RESOLVCONF */
#endif /* CONFIG_NETDB_DNSCLIENT */
