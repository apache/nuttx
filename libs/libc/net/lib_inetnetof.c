/****************************************************************************
 * libs/libc/net/lib_inetnetof.c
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
 * Name: inet_netof
 *
 * Description:
 *   Return the network number part of the Internet address in.  The
 *   address is split by its class (A, B or C).
 *
 * Returned Value:
 *   The network number, in host byte order.
 *
 ****************************************************************************/

in_addr_t inet_netof(struct in_addr in)
{
  in_addr_t addr = NTOHL(in.s_addr);

  if (IN_CLASSA(addr))
    {
      return (addr & IN_CLASSA_NET) >> IN_CLASSA_NSHIFT;
    }
  else if (IN_CLASSB(addr))
    {
      return (addr & IN_CLASSB_NET) >> IN_CLASSB_NSHIFT;
    }

  return (addr & IN_CLASSC_NET) >> IN_CLASSC_NSHIFT;
}
