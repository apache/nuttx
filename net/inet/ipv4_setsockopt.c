/****************************************************************************
 * net/inet/ipv4_setsockopt.c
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
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/net/net.h>

#include <netinet/in.h>
#include <netinet/ip_mroute.h>

#include "netdev/netdev.h"
#include "netfilter/iptables.h"
#include "netforward/netforward.h"
#include "igmp/igmp.h"
#include "inet/inet.h"
#include "socket/socket.h"
#include "udp/udp.h"
#include "utils/utils.h"

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_SOCKOPTS)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv4_setsockopt
 *
 * Description:
 *   ipv4_setsockopt() sets the IPv4-protocol socket option specified by the
 *   'option' argument to the value pointed to by the 'value' argument for
 *   the socket specified by the 'psock' argument.
 *
 *   See <netinet/in.h> for the a complete list of values of IPv4 protocol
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
 *   value to indicate the nature of the error.  See psock_setcockopt() for
 *   the list of possible error values.
 *
 ****************************************************************************/

int ipv4_setsockopt(FAR struct socket *psock, int option,
                    FAR const void *value, socklen_t value_len)
{
  int ret;

  ninfo("option: %d\n", option);

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
  /* The multicast routing options */

  if (option >= MRT_BASE && option <= MRT_MAX)
    {
      return netfwd_mroute_setsockopt(psock, option, value, value_len);
    }
#endif

  /* With IPv4, the multicast-related socket options are simply an
   * alternative way to access IGMP.  That IGMP functionality can also be
   * accessed via IOCTL commands (see netdev/netdev_ioctl.c)
   *
   * REVISIT:  Clone the logic from netdev_ioctl.c here.
   */

  switch (option)
    {
#ifdef CONFIG_NET_IGMP
      case IP_MSFILTER:    /* Access advanced, full-state filtering API */
        {
#if 0 /* REVISIT:  This is not a proper implementation of IP_MSGFILTER */
          FAR const struct ip_msfilter *imsf;
          FAR struct net_driver_s *dev;

          imsf = (FAR const struct ip_msfilter *)value;
          if (imsf == NULL || value_len < sizeof(struct ip_msfilter))
            {
              nerr("ERROR: Bad value or value_len\n");
              ret = -EINVAL;
            }
          else
            {
              /* Get the device associated with the local interface address */

              dev = netdev_findby_lipv4addr(imsf->imsf_interface.s_addr);
              if (dev == NULL)
                {
                  nwarn("WARNING: Could not find device\n");
                  ret = -ENODEV;
                }
              else if (imsf->imsf_fmode == MCAST_INCLUDE)
                {
                  ret = igmp_joingroup(dev, &imsf->imsf_multiaddr);
                }
              else
                {
                  DEBUGASSERT(imsf->imsf_fmode == MCAST_EXCLUDE);
                  ret = igmp_leavegroup(dev, &imsf->imsf_multiaddr);
                }
            }
#else
          ret = -ENOSYS;
#endif
        }
        break;

#ifdef NET_UDP_HAVE_STACK
      case IP_ADD_MEMBERSHIP:         /* Join a multicast group */
      case IP_DROP_MEMBERSHIP:        /* Leave a multicast group */
      case MCAST_JOIN_GROUP:          /* Join a multicast group (RFC 3678) */
      case MCAST_LEAVE_GROUP:         /* Leave a multicast group (RFC 3678) */
        {
          FAR struct udp_conn_s *conn;
          FAR struct net_driver_s *dev;
          struct in_addr grpaddr;

          if (psock->s_type != SOCK_DGRAM)
            {
              ret = -ENOPROTOOPT;
              break;
            }

          conn = psock->s_conn;

          /* REVISIT:  This is not a proper implementation of IP_MSGFILTER */

          if (option == MCAST_JOIN_GROUP || option == MCAST_LEAVE_GROUP)
            {
              FAR const struct group_req *greq =
                (FAR const struct group_req *)value;

              if (greq == NULL || value_len < sizeof(struct group_req) ||
                  greq->gr_group.ss_family != AF_INET)
                {
                  nerr("ERROR: Bad value or value_len\n");
                  ret = -EINVAL;
                  break;
                }

              grpaddr = ((FAR const struct sockaddr_in *)
                         &greq->gr_group)->sin_addr;

              /* Use the default network device if gr_interface is 0 */

              if (greq->gr_interface == 0)
                {
                  dev = netdev_default();
                }
              else
                {
                  dev = netdev_findbyindex(greq->gr_interface);
                }
            }
          else
            {
              FAR const struct ip_mreq *mrec =
                (FAR const struct ip_mreq *)value;

              if (mrec == NULL || value_len < sizeof(struct ip_mreq))
                {
                  nerr("ERROR: Bad value or value_len\n");
                  ret = -EINVAL;
                  break;
                }

              grpaddr = mrec->imr_multiaddr;

              /* Use the default network device is imr_interface is
               * INADDRY_ANY.
               */

              if (mrec->imr_interface.s_addr == INADDR_ANY)
                {
                  dev = netdev_default();
                }
              else
                {
                  /* Get the device associated with the local interface
                   * address
                   */

                  dev = netdev_findby_lipv4addr(mrec->imr_interface.s_addr);
                }
            }

          if (dev == NULL)
            {
              nwarn("WARNING: Could not find device\n");
              ret = -ENODEV;
            }
          else if (option == IP_ADD_MEMBERSHIP || option == MCAST_JOIN_GROUP)
            {
              int i;
              int slot = -ENOBUFS;

              conn_lock(&conn->sconn);

              /* Find a free slot in the mreq array */

              for (i = 0; i < CONFIG_NET_MCAST_MAX_GROUPS; i++)
                {
                  if (conn->mreq[i].imr_multiaddr.s_addr ==
                      grpaddr.s_addr)
                    {
                      /* Already a member of this group */

                      slot = -EADDRINUSE;
                      break;
                    }

                  if (slot < 0 &&
                      conn->mreq[i].imr_multiaddr.s_addr == 0)
                    {
                      slot = i;
                    }
                }

              if (slot >= 0)
                {
                  /* Reserve the slot before releasing conn_lock */

                  conn->mreq[slot].imr_multiaddr = grpaddr;
                  conn->mreq[slot].imr_ifindex   = dev->d_ifindex;
                }

              conn_unlock(&conn->sconn);
              if (slot < 0)
                {
                  ret = slot;
                }
              else
                {
                  ret = igmp_joingroup(dev, &grpaddr);
                  if (ret != OK)
                    {
                      conn_lock(&conn->sconn);
                      conn->mreq[slot].imr_multiaddr.s_addr = 0;
                      conn->mreq[slot].imr_ifindex          = 0;
                      conn_unlock(&conn->sconn);
                    }
                }
            }
          else
            {
              int i;

              ret = igmp_leavegroup(dev, &grpaddr);
              conn_lock(&conn->sconn);
              if (ret == OK)
                {
                  for (i = 0; i < CONFIG_NET_MCAST_MAX_GROUPS; i++)
                    {
                      if (conn->mreq[i].imr_multiaddr.s_addr ==
                          grpaddr.s_addr)
                        {
                          conn->mreq[i].imr_multiaddr.s_addr = 0;
                          conn->mreq[i].imr_ifindex          = 0;
                          break;
                        }
                    }
                }

              conn_unlock(&conn->sconn);
            }
        }
        break;

      case IP_MULTICAST_TTL:          /* Set/read the time-to-live value of
                                       * outgoing multicast packets */
#endif
      case IP_TTL:                    /* The IP TTL (time to live) of IP
                                       * packets sent by the network stack */
        {
          FAR struct socket_conn_s *conn;
          int ttl;

          if (value == NULL || value_len == 0)
            {
              ret = -EINVAL;
              break;
            }

          ttl = (value_len >= sizeof(int)) ?
            *(FAR int *)value : (int)*(FAR unsigned char *)value;

          if (ttl < 0 || ttl > 255)
            {
              ret = -EINVAL;
            }
          else
            {
              conn = psock->s_conn;
              conn_lock(conn);
              conn->s_ttl = ttl;
              conn_unlock(conn);
              ret = OK;
            }
        }
        break;

      case IP_MULTICAST_IF:           /* Set local device for a multicast
                                       * socket */
#ifdef NET_UDP_HAVE_STACK
        {
          FAR struct udp_conn_s *conn;
          FAR struct net_driver_s *dev;
          struct ip_mreqn mreq;

          if (psock->s_type != SOCK_DGRAM)
            {
              ret = -ENOPROTOOPT;
              break;
            }

          conn = psock->s_conn;
          if (value == NULL || value_len == 0)
            {
              ret = -EINVAL;
              break;
            }

          if (value_len >= sizeof(struct ip_mreqn))
            {
              memcpy(&mreq, value, sizeof(mreq));
            }
          else
            {
              memset(&mreq, 0, sizeof(mreq));
              if (value_len >= sizeof(struct ip_mreq))
                {
                  memcpy(&mreq, value, sizeof(struct ip_mreq));
                }
              else if (value_len >= sizeof(struct in_addr))
                {
                  memcpy(&mreq.imr_multiaddr,
                         value, sizeof(struct in_addr));
                }
            }

          if (!mreq.imr_ifindex)
            {
              if (net_ipv4addr_cmp(mreq.imr_multiaddr.s_addr, INADDR_ANY))
                {
                  conn_lock(&conn->sconn);
                  conn->mcast_ifindex = 0;
                  conn_unlock(&conn->sconn);
                  ret = OK;
                  break;
                }

              dev = netdev_findby_lipv4addr(mreq.imr_multiaddr.s_addr);
              if (dev)
                {
                  mreq.imr_ifindex = dev->d_ifindex;
                }
            }
          else
            {
              dev = netdev_findbyindex(mreq.imr_ifindex);
            }

          if (!dev)
            {
              ret = -EADDRNOTAVAIL;
              break;
            }

          conn_lock(&conn->sconn);
#ifdef CONFIG_NET_BINDTODEVICE
          if (conn->sconn.s_boundto &&
              mreq.imr_ifindex != conn->sconn.s_boundto)
            {
              conn_unlock(&conn->sconn);
              ret = -EINVAL;
              break;
            }
#endif

          conn->mcast_ifindex = mreq.imr_ifindex;
          conn_unlock(&conn->sconn);
          ret = OK;
          break;
        }
#endif

      /* The following IPv4 socket options are defined, but not implemented */

      case IP_UNBLOCK_SOURCE:         /* Unblock previously blocked multicast
                                       * source */
      case IP_BLOCK_SOURCE:           /* Stop receiving multicast data from
                                       * source */
      case IP_ADD_SOURCE_MEMBERSHIP:  /* Join a multicast group; allow receive
                                       * only from source */
      case IP_DROP_SOURCE_MEMBERSHIP: /* Leave a source-specific group.  Stop
                                       * receiving data from a given multicast
                                       * group that come from a given source */
      case IP_MULTICAST_ALL:          /* Modify the delivery policy of
                                       * multicast messages bound to
                                       * INADDR_ANY */
      case MCAST_BLOCK_SOURCE:        /* Same as IP_BLOCK_SOURCE */
      case MCAST_UNBLOCK_SOURCE:      /* Same as IP_UNBLOCK_SOURCE */
      case MCAST_JOIN_SOURCE_GROUP:   /* Same as IP_ADD_SOURCE_MEMBERSHIP */
      case MCAST_LEAVE_SOURCE_GROUP:  /* Same as IP_DROP_SOURCE_MEMBERSHIP */

        /* #warning Missing logic */

        nwarn("WARNING: Unimplemented IPv4 option: %d\n", option);
        ret = -ENOSYS;
        break;

      case IP_MULTICAST_LOOP:         /* Set/read boolean that determines
                                       * whether sent multicast packets
                                       * should be looped back to local
                                       * sockets. */
#endif /* CONFIG_NET_IGMP */
      case IP_PKTINFO:
        {
          FAR struct socket_conn_s *conn;
          int enable;

          if (value == NULL || value_len == 0)
            {
              ret = -EINVAL;
              break;
            }

          enable = (value_len >= sizeof(int)) ?
            *(FAR int *)value : (int)*(FAR unsigned char *)value;

          conn = psock->s_conn;
          conn_lock(conn);
          if (enable)
            {
              _SO_SETOPT(conn->s_options, option);
            }
          else
            {
              _SO_CLROPT(conn->s_options, option);
            }

          conn_unlock(conn);
          ret = OK;
        }
        break;

      case IP_TOS:
        {
          FAR struct socket_conn_s *conn = psock->s_conn;
          int tos;

          tos = (value_len >= sizeof(int)) ?
                *(FAR int *)value : (int)*(FAR unsigned char *)value;
          if (tos < 0 || tos > 0xff)
            {
              nerr("ERROR: invalid tos:%d\n", tos);
              ret = -EINVAL;
            }
          else
            {
              conn_lock(conn);
              conn->s_tos = tos;
              conn_unlock(conn);
              ret = OK;
            }
        }
        break;

#ifdef CONFIG_NET_IPTABLES
      case IPT_SO_SET_REPLACE:
        ret = ipt_setsockopt(psock, option, value, value_len);
        break;
#endif

      default:
        nerr("ERROR: Unrecognized IPv4 option: %d\n", option);
        ret = -ENOPROTOOPT;
        break;
    }

  return ret;
}

#endif /* CONFIG_NET_IPv4 */
