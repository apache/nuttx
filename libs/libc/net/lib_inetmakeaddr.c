/****************************************************************************
 * libs/libc/net/lib_inetmakeaddr.c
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

#include <arpa/inet.h>
#include <netinet/in.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inet_makeaddr
 *
 * Description:
 *   Make an Internet address from the network number net and the local
 *   address host, both in host byte order.  This is the reverse of
 *   inet_netof() and inet_lnaof().
 *
 * Returned Value:
 *   The Internet address, in network byte order.
 *
 ****************************************************************************/

struct in_addr inet_makeaddr(in_addr_t net, in_addr_t host)
{
  struct in_addr in;
  in_addr_t addr;

  if (net < IN_CLASSA_MAX)
    {
      addr = (net << IN_CLASSA_NSHIFT) | (host & IN_CLASSA_HOST);
    }
  else if (net < IN_CLASSB_MAX)
    {
      addr = (net << IN_CLASSB_NSHIFT) | (host & IN_CLASSB_HOST);
    }
  else if (net < 0x1000000)
    {
      addr = (net << IN_CLASSC_NSHIFT) | (host & IN_CLASSC_HOST);
    }
  else
    {
      addr = net | host;
    }

  in.s_addr = HTONL(addr);
  return in;
}
