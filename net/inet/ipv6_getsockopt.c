/****************************************************************************
 * net/inet/ipv6_getsockopt.c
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
#include <errno.h>
#include <nuttx/debug.h>

#include <netinet/in.h>
#include <netinet6/ip6_mroute.h>

#include <nuttx/net/net.h>

#include "mld/mld.h"
#include "netfilter/iptables.h"
#include "netforward/netforward.h"
#include "inet/inet.h"
#include "socket/socket.h"
#include "udp/udp.h"
#include "utils/utils.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv6_getsockopt
 *
 * Description:
 *   ipv6_getsockopt() sets the IPv6-protocol socket option specified by the
 *   'option' argument to the value pointed to by the 'value' argument for
 *   the socket specified by the 'psock' argument.
 *
 *   See <netinet/in.h> for the a complete list of values of IPv6 protocol
 *   socket options.
 *
 * Input Parameters:
 *   psock     Socket structure of socket to operate on
 *   option    identifies the option to set
 *   value     Points to the argument value
 *   value_len The length of the argument value
 *
 * Returned Value:
 *   Returns zero (OK) on success.  On failure, it returns a negated errno
 *   value to indicate the nature of the error.
 *
 ****************************************************************************/

int ipv6_getsockopt(FAR struct socket *psock, int option,
                    FAR void *value, FAR socklen_t *value_len)
{
  int ret;

  ninfo("option: %d\n", option);

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
  /* The multicast routing options */

  if (option >= MRT6_BASE && option <= MRT6_MAX)
    {
      return netfwd_mroute6_getsockopt(psock, option, value, value_len);
    }
#endif

  conn_lock(psock->s_conn);
  switch (option)
    {
#ifdef CONFIG_NET_IPTABLES
      case IP6T_SO_GET_INFO:
      case IP6T_SO_GET_ENTRIES:
        ret = ip6t_getsockopt(psock, option, value, value_len);
        break;
#endif

      case IPV6_TCLASS:
        {
          FAR struct socket_conn_s *conn = psock->s_conn;

          *(FAR uint8_t *)value = conn->s_tclass;
          *value_len = 1;
          ret = OK;
        }
        break;

      case IPV6_V6ONLY:
        {
          FAR struct socket_conn_s *conn = psock->s_conn;
          FAR int *v6only = value;

          if (*value_len < sizeof(int))
            {
              ret = -EINVAL;
              break;
            }

          /* A TCP socket is always IPv6-only */

          *v6only = psock->s_type == SOCK_STREAM ||
                    _SO_GETOPT(conn->s_options, option);
          *value_len = sizeof(int);
          ret = OK;
        }
        break;

      default:
        nerr("ERROR: Unrecognized IPv6 option: %d\n", option);
        ret = -ENOPROTOOPT;
        break;
    }

  conn_unlock(psock->s_conn);
  return ret;
}
