/****************************************************************************
 * libs/libc/netdb/lib_getaddrinfo.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <nuttx/net/loopback.h>
#include <netpacket/rpmsg.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <sys/vm_sockets.h>
#include <sys/un.h>

#include <nuttx/tls.h>

#include "libc.h"
#include "lib_netdb.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define AI_VALID_FLAGS (AI_PASSIVE | AI_CANONNAME | AI_NUMERICHOST | \
                        AI_NUMERICSERV | AI_V4MAPPED | AI_ALL | \
                        AI_ADDRCONFIG)

/****************************************************************************
 * Private Data Types
 ****************************************************************************/

#ifdef CONFIG_NETDB_GETADDRINFO_SORT
/* The RFC 6724 attributes of one destination address and its source */

struct ai_sort_s
{
  uint8_t usable;          /* Rule 1: the network has a source address */
  uint8_t dscope;          /* Rules 2 and 8: the scope of the destination */
  uint8_t sscope;          /* Rule 2: the scope of the source */
  uint8_t dlabel;          /* Rule 5: the label of the destination */
  uint8_t slabel;          /* Rule 5: the label of the source */
  uint8_t dprec;           /* Rule 6: the precedence of the destination */
  uint8_t prefixlen;       /* Rule 9: the common prefix of the two (IPv6) */
};

/* One row of the policy table */

struct ai_policy_s
{
  uint8_t prefix[16];
  uint8_t prefixlen;
  uint8_t prec;
  uint8_t label;
};

/* The state of a sort that a cleanup handler frees */

struct ai_sortstate_s
{
  FAR struct addrinfo **res;
  int sd4;
  int sd6;
};
#endif

struct ai_s
{
  struct addrinfo ai;
  union
  {
    struct sockaddr_un sun;
    struct sockaddr_in sin;
    struct sockaddr_in6 sin6;
    struct sockaddr_rpmsg srp;
    struct sockaddr_vm svm;
  } sa;
#ifdef CONFIG_NETDB_GETADDRINFO_SORT
  struct ai_sort_s sort;
#endif
};

struct transport_s
{
  int socktype;
  int proto;
  int port;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_NETDB_GETADDRINFO_SORT
/* The default policy table of RFC 6724, section 2.1, the longest prefixes
 * first: ::1/128, ::ffff:0:0/96, ::/96, 2001::/32, 2002::/16, 3ffe::/16,
 * fec0::/10, fc00::/7 and ::/0.  IPv4 addresses are looked up as
 * ::ffff:a.b.c.d.
 */

static const struct ai_policy_s g_ai_policy[] =
{
  {
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 }, 128, 50, 0
  },
  {
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff }, 96, 35, 4
  },
  {
    { 0 }, 96, 1, 3
  },
  {
    { 0x20, 0x01, 0, 0 }, 32, 5, 5
  },
  {
    { 0x20, 0x02 }, 16, 30, 2
  },
  {
    { 0x3f, 0xfe }, 16, 1, 12
  },
  {
    { 0xfe, 0xc0 }, 10, 1, 11
  },
  {
    { 0xfc }, 7, 3, 13
  },
  {
    { 0 }, 0, 40, 1
  },
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getaddrinfo_free
 *
 * Description:
 *   Cleanup handler that frees the host buffer of a cancelled lookup.
 *   lib_free() may be a macro, so it cannot be registered directly.
 *
 ****************************************************************************/

#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
static void getaddrinfo_free(FAR void *arg)
{
  lib_free(arg);
}
#endif

/****************************************************************************
 * Name: add_transports
 ****************************************************************************/

static FAR struct addrinfo **
add_transports(FAR struct addrinfo **prev_ai, int family,
               FAR const struct transport_s *transports,
               int ntransports, FAR const void *addr,
               FAR const char *canonname)
{
  FAR struct ai_s *ai;
  int t;

  for (t = 0; t < ntransports; t++)
    {
      ai = lib_zalloc(sizeof(struct ai_s));
      if (ai == NULL)
        {
          return NULL;
        }

      ai->ai.ai_addr      = (FAR struct sockaddr *)&ai->sa;
      ai->ai.ai_family    = family;
      ai->ai.ai_socktype  = transports[t].socktype;
      ai->ai.ai_protocol  = transports[t].proto;
      ai->ai.ai_canonname = (FAR char *)canonname;

      switch (family)
        {
#ifdef CONFIG_NET_LOCAL
          case AF_LOCAL:
            ai->ai.ai_addrlen     = sizeof(struct sockaddr_un);
            ai->sa.sun.sun_family = AF_LOCAL;
            strlcpy(ai->sa.sun.sun_path, addr, sizeof(ai->sa.sun.sun_path));
            break;
#endif
#ifdef CONFIG_NET_IPv4
          case AF_INET:
            ai->ai.ai_addrlen     = sizeof(struct sockaddr_in);
            ai->sa.sin.sin_family = AF_INET;
            ai->sa.sin.sin_port   = transports[t].port;
            if (addr != NULL)
              {
                memcpy(&ai->sa.sin.sin_addr, addr, sizeof(struct in_addr));
              }
            break;
#endif
#ifdef CONFIG_NET_IPv6
          case AF_INET6:
            ai->ai.ai_addrlen       = sizeof(struct sockaddr_in6);
            ai->sa.sin6.sin6_family = AF_INET6;
            ai->sa.sin6.sin6_port   = transports[t].port;
            if (addr != NULL)
              {
                memcpy(&ai->sa.sin6.sin6_addr, addr,
                       sizeof(struct in6_addr));
              }
            break;
#endif
#ifdef CONFIG_NET_RPMSG
          case AF_RPMSG:
            ai->ai.ai_addrlen     = sizeof(struct sockaddr_rpmsg);
            ai->sa.srp.rp_family  = AF_RPMSG;
            strlcpy(ai->sa.srp.rp_cpu, addr, sizeof(ai->sa.srp.rp_cpu));
            snprintf(ai->sa.srp.rp_name, sizeof(ai->sa.srp.rp_name), "%d",
                    NTOHS(transports[t].port));
            break;
#endif
#ifdef CONFIG_NET_VSOCK
          case AF_VSOCK:
            ai->ai.ai_addrlen     = sizeof(struct sockaddr_vm);
            ai->sa.svm.svm_family = AF_VSOCK;
            ai->sa.svm.svm_cid    = strtoul(addr, NULL, 0);
            ai->sa.svm.svm_port   = NTOHS(transports[t].port);
            break;
#endif
        }

      *prev_ai = (FAR struct addrinfo *)ai;
      prev_ai  = &ai->ai.ai_next;
    }

  return prev_ai;
}

#ifdef CONFIG_NETDB_GETADDRINFO_SORT

/****************************************************************************
 * Name: ai_prefixlen
 *
 * Description:
 *   Return the number of leading bits that two IPv6 addresses share.
 *
 ****************************************************************************/

static int ai_prefixlen(FAR const uint8_t *a, FAR const uint8_t *b)
{
  uint8_t diff;
  int len = 0;
  int i;

  for (i = 0; i < 16; i++)
    {
      diff = a[i] ^ b[i];
      if (diff != 0)
        {
          while ((diff & 0x80) == 0)
            {
              diff <<= 1;
              len++;
            }

          break;
        }

      len += 8;
    }

  return len;
}

/****************************************************************************
 * Name: ai_toin6
 *
 * Description:
 *   Copy the address of an AF_INET or AF_INET6 socket address.  An IPv4
 *   address becomes ::ffff:a.b.c.d (RFC 6724, section 2.1).
 *
 ****************************************************************************/

static void ai_toin6(FAR const struct sockaddr *sa,
                     FAR struct in6_addr *addr)
{
  if (sa->sa_family == AF_INET)
    {
      memset(addr, 0, sizeof(*addr));
      addr->s6_addr[10] = 0xff;
      addr->s6_addr[11] = 0xff;
      memcpy(&addr->s6_addr[12],
             &((FAR const struct sockaddr_in *)sa)->sin_addr, 4);
    }
  else
    {
      memcpy(addr, &((FAR const struct sockaddr_in6 *)sa)->sin6_addr,
             sizeof(*addr));
    }
}

/****************************************************************************
 * Name: ai_scope
 *
 * Description:
 *   Return the scope of an address (RFC 6724, section 3.1): 2 for
 *   link-local and loopback addresses, 5 for site-local addresses and 14
 *   for global addresses.  A multicast address gives its own scope.  The
 *   IPv4 loopback and auto-configuration addresses are link-local, and
 *   the other IPv4 addresses are global (section 3.2).
 *
 ****************************************************************************/

static uint8_t ai_scope(FAR const struct in6_addr *addr)
{
  FAR const uint8_t *a = addr->s6_addr;

  if (IN6_IS_ADDR_MULTICAST(addr))
    {
      return a[1] & 0x0f;
    }

  if (IN6_IS_ADDR_LINKLOCAL(addr) || IN6_IS_ADDR_LOOPBACK(addr))
    {
      return 2;
    }

  if (IN6_IS_ADDR_V4MAPPED(addr))
    {
      return (a[12] == 127 || (a[12] == 169 && a[13] == 254)) ? 2 : 14;
    }

  if (IN6_IS_ADDR_SITELOCAL(addr))
    {
      return 5;
    }

  return 14;
}

/****************************************************************************
 * Name: ai_policy
 *
 * Description:
 *   Return the row of the policy table that matches an address.
 *
 ****************************************************************************/

static FAR const struct ai_policy_s *
ai_policy(FAR const struct in6_addr *addr)
{
  size_t i;

  /* The last row (::/0) matches every address */

  for (i = 0; i < nitems(g_ai_policy) - 1; i++)
    {
      if (ai_prefixlen(addr->s6_addr, g_ai_policy[i].prefix) >=
          g_ai_policy[i].prefixlen)
        {
          break;
        }
    }

  return &g_ai_policy[i];
}

/****************************************************************************
 * Name: ai_getattr
 *
 * Description:
 *   Find the RFC 6724 attributes of a destination address.  The source
 *   address is the local address of a UDP socket connected to the
 *   destination: connect() sends no packet.  If connect() or getsockname()
 *   fails, or the source is the unspecified address, the network cannot
 *   reach the destination.
 *
 * Input Parameters:
 *   ai - The result entry.  Its attributes are zero on entry.
 *   sd - The UDP socket of the family of the entry, or -1 to open it.
 *
 ****************************************************************************/

static void ai_getattr(FAR struct ai_s *ai, FAR int *sd)
{
  FAR struct ai_sort_s *sort = &ai->sort;
  FAR const struct ai_policy_s *policy;
  struct in6_addr daddr;
  struct in6_addr saddr;
  socklen_t srclen;
  union
  {
    struct sockaddr sa;
    struct sockaddr_in sin;
    struct sockaddr_in6 sin6;
  } src;

  ai_toin6(ai->ai.ai_addr, &daddr);
  policy       = ai_policy(&daddr);
  sort->dscope = ai_scope(&daddr);
  sort->dlabel = policy->label;
  sort->dprec  = policy->prec;

  if (*sd < 0)
    {
      *sd = socket(ai->ai.ai_family, SOCK_DGRAM | SOCK_CLOEXEC,
                   IPPROTO_UDP);
      if (*sd < 0)
        {
          return;
        }
    }

  srclen = sizeof(src);
  if (connect(*sd, ai->ai.ai_addr, ai->ai.ai_addrlen) < 0 ||
      getsockname(*sd, &src.sa, &srclen) < 0 ||
      src.sa.sa_family != ai->ai.ai_family)
    {
      return;
    }

  if (ai->ai.ai_family == AF_INET ?
      src.sin.sin_addr.s_addr == INADDR_ANY :
      IN6_IS_ADDR_UNSPECIFIED(&src.sin6.sin6_addr))
    {
      return;
    }

  ai_toin6(&src.sa, &saddr);
  sort->usable = 1;
  sort->sscope = ai_scope(&saddr);
  sort->slabel = ai_policy(&saddr)->label;
  if (ai->ai.ai_family == AF_INET6)
    {
      sort->prefixlen = ai_prefixlen(daddr.s6_addr, saddr.s6_addr);
    }
}

/****************************************************************************
 * Name: ai_compare
 *
 * Description:
 *   Compare two destination addresses by the rules of RFC 6724, section 6.
 *   Return a negative value if a comes first, a positive value if b comes
 *   first, and zero if the rules give no order (rule 10: the stable sort
 *   keeps the order of the lookup).
 *
 *   Rules 3 (avoid deprecated addresses), 4 (prefer home addresses) and 7
 *   (prefer native transport) are not used: the network does not give
 *   this information.  As in other C libraries, rule 9 (longest matching
 *   prefix) compares only IPv6 addresses, and it uses the whole address
 *   because the prefix length of the source is not known here.
 *
 ****************************************************************************/

static int ai_compare(FAR const struct ai_s *a, FAR const struct ai_s *b)
{
  FAR const struct ai_sort_s *sa = &a->sort;
  FAR const struct ai_sort_s *sb = &b->sort;

  /* Rule 1: Avoid unusable destinations */

  if (sa->usable != sb->usable)
    {
      return sa->usable ? -1 : 1;
    }

  if (sa->usable)
    {
      /* Rule 2: Prefer matching scope */

      if ((sa->dscope == sa->sscope) != (sb->dscope == sb->sscope))
        {
          return sa->dscope == sa->sscope ? -1 : 1;
        }

      /* Rule 5: Prefer matching label */

      if ((sa->dlabel == sa->slabel) != (sb->dlabel == sb->slabel))
        {
          return sa->dlabel == sa->slabel ? -1 : 1;
        }
    }

  /* Rule 6: Prefer higher precedence */

  if (sa->dprec != sb->dprec)
    {
      return sa->dprec > sb->dprec ? -1 : 1;
    }

  /* Rule 8: Prefer smaller scope */

  if (sa->dscope != sb->dscope)
    {
      return sa->dscope < sb->dscope ? -1 : 1;
    }

  /* Rule 9: Use longest matching prefix */

  if (sa->usable && a->ai.ai_family == AF_INET6 &&
      b->ai.ai_family == AF_INET6 && sa->prefixlen != sb->prefixlen)
    {
      return sa->prefixlen > sb->prefixlen ? -1 : 1;
    }

  return 0;
}

/****************************************************************************
 * Name: ai_sort_cleanup
 *
 * Description:
 *   Cleanup handler that closes the sockets and frees the result list of a
 *   cancelled sort.
 *
 ****************************************************************************/

#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
static void ai_sort_cleanup(FAR void *arg)
{
  FAR struct ai_sortstate_s *state = arg;

  if (state->sd4 >= 0)
    {
      close(state->sd4);
    }

  if (state->sd6 >= 0)
    {
      close(state->sd6);
    }

  freeaddrinfo(*state->res);
  *state->res = NULL;
}
#endif

/****************************************************************************
 * Name: ai_sort
 *
 * Description:
 *   Sort the result list by the destination address selection rules of
 *   RFC 6724.  The sort runs only if the list has IPv4 and IPv6 addresses.
 *   It is stable and needs no memory other than the list.  Consecutive
 *   entries with the same address (one per transport) share one lookup of
 *   the source address.
 *
 ****************************************************************************/

static void ai_sort(FAR struct addrinfo **res)
{
  struct ai_sortstate_s state;
  FAR struct addrinfo *prev = NULL;
  FAR struct addrinfo *list;
  FAR struct addrinfo *ai;
  FAR struct addrinfo **pos;
  bool has4 = false;
  bool has6 = false;

  for (ai = *res; ai != NULL; ai = ai->ai_next)
    {
      has4 |= ai->ai_family == AF_INET;
      has6 |= ai->ai_family == AF_INET6;
    }

  if (!has4 || !has6)
    {
      return;
    }

  state.res = res;
  state.sd4 = -1;
  state.sd6 = -1;

  /* connect() and close() are cancellation points */

#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
  tls_cleanup_push(tls_get_info(), ai_sort_cleanup, &state);
#endif

  for (ai = *res; ai != NULL; prev = ai, ai = ai->ai_next)
    {
      FAR struct ai_s *cur = (FAR struct ai_s *)ai;

      if (prev != NULL && prev->ai_family == ai->ai_family &&
          (ai->ai_family == AF_INET ?
           memcmp(&cur->sa.sin.sin_addr,
                  &((FAR struct ai_s *)prev)->sa.sin.sin_addr,
                  sizeof(struct in_addr)) == 0 :
           memcmp(&cur->sa.sin6.sin6_addr,
                  &((FAR struct ai_s *)prev)->sa.sin6.sin6_addr,
                  sizeof(struct in6_addr)) == 0))
        {
          cur->sort = ((FAR struct ai_s *)prev)->sort;
        }
      else if (ai->ai_family == AF_INET || ai->ai_family == AF_INET6)
        {
          ai_getattr(cur, ai->ai_family == AF_INET ?
                          &state.sd4 : &state.sd6);
        }
    }

  if (state.sd4 >= 0)
    {
      close(state.sd4);
      state.sd4 = -1;
    }

  if (state.sd6 >= 0)
    {
      close(state.sd6);
      state.sd6 = -1;
    }

#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
  tls_cleanup_pop(tls_get_info(), 0);
#endif

  /* A stable insertion sort: each entry goes after the entries that do not
   * come after it.
   */

  list = *res;
  *res = NULL;
  while (list != NULL)
    {
      ai   = list;
      list = list->ai_next;
      pos  = res;
      while (*pos != NULL &&
             ai_compare((FAR struct ai_s *)*pos, (FAR struct ai_s *)ai) <= 0)
        {
          pos = &(*pos)->ai_next;
        }

      ai->ai_next = *pos;
      *pos        = ai;
    }
}
#endif /* CONFIG_NETDB_GETADDRINFO_SORT */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getaddrinfo
 ****************************************************************************/

int getaddrinfo(FAR const char *hostname, FAR const char *servname,
                FAR const struct addrinfo *hint, FAR struct addrinfo **res)
{
  FAR const char *canon = NULL;
  FAR char *hostbuffer = NULL;
  FAR struct addrinfo **prev_ai = res;
  struct hostent_s host;
  struct transport_s transports[2];
  int ntransports = 0;
  int family = AF_UNSPEC;
  int flags = 0;
  int proto = 0;
  int socktype = 0;
  int port = 0;
  int ret = OK;
  int herrno = 0;
  int i;

  if (hostname == NULL && servname == NULL)
    {
      return EAI_NONAME;
    }

  if (hint != NULL)
    {
      family   = hint->ai_family;
      flags    = hint->ai_flags;
      proto    = hint->ai_protocol;
      socktype = hint->ai_socktype;

      if ((flags & AI_VALID_FLAGS) != flags)
        {
          return EAI_BADFLAGS;
        }

      switch (family)
        {
#ifdef CONFIG_NET_IPv4
          case AF_INET:
#endif
#ifdef CONFIG_NET_IPv6
          case AF_INET6:
#endif
#ifdef CONFIG_NET_LOCAL
          case AF_LOCAL:
#endif
#ifdef CONFIG_NET_RPMSG
          case AF_RPMSG:
#endif
#ifdef CONFIG_NET_VSOCK
          case AF_VSOCK:
#endif
          case AF_UNSPEC:
            break;
          default:
            return EAI_FAMILY;
        }

      if (family == AF_INET || family == AF_INET6 || family == AF_UNSPEC)
        {
          if (socktype == SOCK_STREAM)
            {
              if (proto == 0)
                {
                  proto = IPPROTO_TCP;
                }
              else if (proto != IPPROTO_TCP)
                {
                  return EAI_SOCKTYPE;
                }
            }
          else if (socktype == SOCK_DGRAM)
            {
              if (proto == 0)
                {
                  proto = IPPROTO_UDP;
                }
              else if (proto != IPPROTO_UDP)
                {
                  return EAI_SOCKTYPE;
                }
            }
          else if (socktype == 0)
            {
              if (proto == IPPROTO_TCP)
                {
                  socktype = SOCK_STREAM;
                }
              else if (proto == IPPROTO_UDP)
                {
                  socktype = SOCK_DGRAM;
                }
            }
          else if (socktype != SOCK_RAW)
            {
              return EAI_SOCKTYPE;
            }
        }
    }

  if (servname != NULL)
    {
      FAR char *endp;
      long parsed = -1;

      if (servname[0] >= '0' && servname[0] <= '9')
        {
          int saved_errno = get_errno();

          set_errno(0);
          parsed = strtol(servname, &endp, 10);
          if (get_errno() != 0 || *endp != '\0')
            {
              parsed = -1;
            }

          set_errno(saved_errno);
        }

      if (parsed >= 0 && parsed <= 65535)
        {
          /* Force network byte order */

          port = HTONS((uint16_t)parsed);
        }
      else if ((flags & AI_NUMERICSERV) != 0)
        {
          return EAI_NONAME;
        }
      else
        {
          struct servent ent;
          FAR struct servent *sp;

          if (socktype == SOCK_RAW ||
              (proto != 0 && proto != IPPROTO_TCP && proto != IPPROTO_UDP))
            {
              return EAI_SERVICE;
            }

          if (socktype != SOCK_DGRAM && proto != IPPROTO_UDP &&
              getservbyname_r(servname, "tcp", &ent, NULL, 0, &sp) == OK)
            {
              transports[ntransports].socktype = SOCK_STREAM;
              transports[ntransports].proto    = IPPROTO_TCP;
              transports[ntransports++].port   = sp->s_port;
            }

          if (socktype != SOCK_STREAM && proto != IPPROTO_TCP &&
              getservbyname_r(servname, "udp", &ent, NULL, 0, &sp) == OK)
            {
              transports[ntransports].socktype = SOCK_DGRAM;
              transports[ntransports].proto    = IPPROTO_UDP;
              transports[ntransports++].port   = sp->s_port;
            }

          if (ntransports == 0)
            {
              return EAI_SERVICE;
            }

          port = transports[0].port;
          if (ntransports == 1)
            {
              socktype = transports[0].socktype;
              proto    = transports[0].proto;
            }
        }
    }

  if (ntransports == 0)
    {
      if (socktype == 0 && proto == 0)
        {
          transports[0].socktype = SOCK_STREAM;
          transports[0].proto    = IPPROTO_TCP;
          transports[0].port     = port;
          transports[1].socktype = SOCK_DGRAM;
          transports[1].proto    = IPPROTO_UDP;
          transports[1].port     = port;
          ntransports            = 2;
        }
      else
        {
          transports[0].socktype = (socktype != 0) ? socktype : SOCK_RAW;
          transports[0].proto    = (proto != 0) ? proto :
                                   (transports[0].socktype == SOCK_STREAM ?
                                    IPPROTO_TCP : 0);
          transports[0].port     = port;
          ntransports            = 1;
        }
    }

  /* Override transports for local socket families */

#if defined(CONFIG_NET_LOCAL) || defined(CONFIG_NET_RPMSG) || \
    defined(CONFIG_NET_VSOCK)
  if (family == AF_LOCAL || family == AF_RPMSG || family == AF_VSOCK)
    {
      transports[0].socktype = socktype;
      transports[0].proto    = proto;
      transports[0].port     = port;
      ntransports            = 1;
    }
#endif

  *res = NULL;

  if (hostname == NULL)
    {
#if !defined(CONFIG_NET_LOOPBACK) && !defined(CONFIG_NET_VSOCK)
      if ((flags & AI_PASSIVE) == 0)
        {
          return EAI_FAIL;
        }
#endif

#ifdef CONFIG_NET_IPv4
      if (family == AF_INET || family == AF_UNSPEC)
        {
          FAR const void *addr = NULL;

#ifdef CONFIG_NET_LOOPBACK
          if ((flags & AI_PASSIVE) == 0)
            {
              addr = &g_lo_ipv4addr;
            }
#endif

          if ((flags & AI_PASSIVE) != 0 || addr != NULL)
            {
              prev_ai = add_transports(prev_ai, AF_INET, transports,
                                       ntransports, addr, NULL);
              if (prev_ai == NULL)
                {
                  goto errout_nomem;
                }
            }
        }
#endif

#ifdef CONFIG_NET_IPv6
      if (family == AF_INET6 || family == AF_UNSPEC)
        {
          FAR const void *addr = NULL;

#ifdef CONFIG_NET_LOOPBACK
          if ((flags & AI_PASSIVE) == 0)
            {
              addr = &g_lo_ipv6addr;
            }
#endif

          if ((flags & AI_PASSIVE) != 0 || addr != NULL)
            {
              prev_ai = add_transports(prev_ai, AF_INET6, transports,
                                       ntransports, addr, NULL);
              if (prev_ai == NULL)
                {
                  goto errout_nomem;
                }
            }
        }
#endif

#if defined(CONFIG_NET_RPMSG)
      if (((flags & AI_PASSIVE) != 0) &&
          (family == AF_RPMSG || family == AF_UNSPEC))
        {
          /* AF_RPMSG has no TCP or UDP: one entry per address only */

          prev_ai = add_transports(prev_ai, AF_RPMSG, transports,
                                   1, "", NULL);
          if (prev_ai == NULL)
            {
              goto errout_nomem;
            }
        }
#endif

#if defined(CONFIG_NET_VSOCK)
      if (family == AF_VSOCK || family == AF_UNSPEC)
        {
          FAR const char *cid = ((flags & AI_PASSIVE) != 0) ? "-1" : "1";

          /* AF_VSOCK has no TCP or UDP: one entry per address only */

          prev_ai = add_transports(prev_ai, AF_VSOCK, transports,
                                   1, cid, NULL);
          if (prev_ai == NULL)
            {
              goto errout_nomem;
            }
        }
#endif

      return (*res != NULL) ? OK : EAI_NONAME;
    }

  if ((flags & AI_CANONNAME) != 0)
    {
      canon = hostname;
    }

#if defined(CONFIG_NET_LOCAL) || defined(CONFIG_NET_RPMSG) || \
    defined(CONFIG_NET_VSOCK)
  if (family == AF_LOCAL || family == AF_RPMSG || family == AF_VSOCK)
    {
      prev_ai = add_transports(prev_ai, family, transports,
                               ntransports, hostname, canon);
      if (prev_ai == NULL)
        {
          goto errout_nomem;
        }

      return OK;
    }
#endif

  hostbuffer = lib_malloc(CONFIG_NETDB_BUFSIZE);
  if (hostbuffer == NULL)
    {
      return EAI_MEMORY;
    }

  /* The DNS lookup is a cancellation point: free the buffer if the
   * thread is cancelled there.  Without cancellation points the cancel
   * is asynchronous, and the kernel needs the cleanup entries.
   */

#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
  tls_cleanup_push(tls_get_info(), getaddrinfo_free, hostbuffer);
#endif

  /* Ask the DNS client only for the addresses of the family of the hint */

  ret = gethostentbyname_r(hostname, family, &host,
                           hostbuffer, CONFIG_NETDB_BUFSIZE,
                           &herrno, flags);
#if defined(CONFIG_CANCELLATION_POINTS) && CONFIG_TLS_NCLEANUP > 0
  tls_cleanup_pop(tls_get_info(), 0);
#endif
  if (ret != OK)
    {
      lib_free(hostbuffer);
      switch (herrno)
        {
          case HOST_NOT_FOUND:
          case NO_DATA:
            return EAI_NONAME;

          case TRY_AGAIN:
            return EAI_AGAIN;

          case NO_RECOVERY:
            return EAI_FAIL;

          default:
            return EAI_NONAME;
        }
    }

  for (i = 0; host.h_addr_list[i]; i++)
    {
      if (family != AF_UNSPEC && host.h_addrtypes[i] != family)
        {
          /* Filter by protocol family. */

          continue;
        }

      prev_ai = add_transports(prev_ai, host.h_addrtypes[i],
                               transports, ntransports,
                               host.h_addr_list[i], canon);
      if (prev_ai == NULL)
        {
          goto errout_nomem;
        }
    }

  lib_free(hostbuffer);

#ifdef CONFIG_NETDB_GETADDRINFO_SORT
  if (family == AF_UNSPEC)
    {
      ai_sort(res);
    }
#endif

  return (*res != NULL) ? OK : EAI_FAMILY;

errout_nomem:
  if (*res != NULL)
    {
      freeaddrinfo(*res);
      *res = NULL;
    }

  lib_free(hostbuffer);

  return EAI_MEMORY;
}
