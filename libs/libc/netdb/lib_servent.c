/****************************************************************************
 * libs/libc/netdb/lib_servent.c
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
#include <netinet/in.h>

#include <nuttx/tls.h>
#include <nuttx/tls_task.h>

#include "netdb/lib_netdb.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The services table has no aliases */

static FAR char *g_servent_aliases[1];

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: setservent
 *
 * Description:
 *   Go back to the first entry of the services table, the table that
 *   getservbyname() and getservbyport() use.
 *
 * Input Parameters:
 *   stayopen - Not used.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void setservent(int stayopen)
{
  FAR struct task_info_s *info = task_get_info();

  UNUSED(stayopen);
  info->ta_servindex = 0;
}

/****************************************************************************
 * Name: getservent
 *
 * Description:
 *   Return the next entry of the services table.  The next call of
 *   getservent(), getservbyname() or getservbyport() can overwrite the
 *   entry.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   The entry, or NULL after the last one.
 *
 ****************************************************************************/

FAR struct servent *getservent(void)
{
  FAR struct task_info_s *info = task_get_info();
  FAR struct servent *serv = &info->ta_servent;
  FAR const struct services_db_s *db;

  db = &g_services_db[info->ta_servindex];
  if (db->s_name == NULL)
    {
      return NULL;
    }

  info->ta_servindex++;

  serv->s_name    = (FAR char *)db->s_name;
  serv->s_aliases = g_servent_aliases;
  serv->s_port    = HTONS(db->s_port);
  serv->s_proto   = db->s_protocol == IPPROTO_TCP ? "tcp" : "udp";
  return serv;
}

/****************************************************************************
 * Name: endservent
 *
 * Description:
 *   End the use of the services table.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void endservent(void)
{
  FAR struct task_info_s *info = task_get_info();

  info->ta_servindex = 0;
}
