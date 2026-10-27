/****************************************************************************
 * libs/libc/netdb/lib_netent.c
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

#include <netdb.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: setnetent
 *
 * Description:
 *   Go back to the first entry of the networks database.  NuttX has no
 *   networks database (/etc/networks), so there are no entries.
 *
 * Input Parameters:
 *   stayopen - Not used.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void setnetent(int stayopen)
{
  UNUSED(stayopen);
}

/****************************************************************************
 * Name: getnetent
 *
 * Description:
 *   Return the next entry of the networks database.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   NULL: there are no entries.
 *
 ****************************************************************************/

FAR struct netent *getnetent(void)
{
  return NULL;
}

/****************************************************************************
 * Name: getnetbyname
 *
 * Description:
 *   Find a network by its name in the networks database.
 *
 * Input Parameters:
 *   name - The name of the network.
 *
 * Returned Value:
 *   NULL: there are no entries.
 *
 ****************************************************************************/

FAR struct netent *getnetbyname(FAR const char *name)
{
  UNUSED(name);
  return NULL;
}

/****************************************************************************
 * Name: getnetbyaddr
 *
 * Description:
 *   Find a network by its number in the networks database.
 *
 * Input Parameters:
 *   net  - The network number, in host byte order.
 *   type - The address family of the network.
 *
 * Returned Value:
 *   NULL: there are no entries.
 *
 ****************************************************************************/

FAR struct netent *getnetbyaddr(uint32_t net, int type)
{
  UNUSED(net);
  UNUSED(type);
  return NULL;
}

/****************************************************************************
 * Name: endnetent
 *
 * Description:
 *   End the use of the networks database.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void endnetent(void)
{
}
