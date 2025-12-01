/****************************************************************************
 * libs/libc/netdb/lib_hostent.c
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
#include <netdb.h>
#include <stdio.h>

#include <nuttx/tls.h>
#include <nuttx/tls_task.h>

#include "netdb/lib_netdb.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sethostent
 *
 * Description:
 *   Open the hosts file, or go back to its first entry if it is open.
 *
 * Input Parameters:
 *   stayopen - Not used: the file stays open until endhostent().
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void sethostent(int stayopen)
{
#ifdef CONFIG_NETDB_HOSTFILE
  FAR struct task_info_s *info = task_get_info();

  if (info->ta_hoststream != NULL)
    {
      rewind(info->ta_hoststream);
    }
  else
    {
      info->ta_hoststream = fopen(CONFIG_NETDB_HOSTCONF_PATH, "re");
    }
#endif

  UNUSED(stayopen);
}

/****************************************************************************
 * Name: gethostent
 *
 * Description:
 *   Return the next entry of the hosts file (CONFIG_NETDB_HOSTCONF_PATH).
 *   Open the file first if it is not open.  The next call of gethostent(),
 *   gethostbyname() or gethostbyaddr() can overwrite the entry.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   The entry, or NULL at the end of the file, on an error, or without
 *   CONFIG_NETDB_HOSTFILE (no hosts file).
 *
 ****************************************************************************/

FAR struct hostent *gethostent(void)
{
#ifdef CONFIG_NETDB_HOSTFILE
  FAR struct task_info_s *info = task_get_info();
  struct hostent_s host;
  ssize_t nread;

  task_info_init_buffer(info->ta_hostbuffer, CONFIG_NETDB_BUFSIZE);
  if (info->ta_hostbuffer == NULL)
    {
      return NULL;
    }

  if (info->ta_hoststream == NULL)
    {
      info->ta_hoststream = fopen(CONFIG_NETDB_HOSTCONF_PATH, "re");
      if (info->ta_hoststream == NULL)
        {
          return NULL;
        }
    }

  /* Skip the lines that do not parse (-EAGAIN) */

  do
    {
      nread = parse_hostfile(info->ta_hoststream, &host,
                             info->ta_hostbuffer, CONFIG_NETDB_BUFSIZE);
    }
  while (nread == -EAGAIN);

  if (nread <= 0)
    {
      return NULL;
    }

  convert_hostent(&host, AF_UNSPEC, &info->ta_hostent);
  return &info->ta_hostent;
#else
  return NULL;
#endif
}

/****************************************************************************
 * Name: endhostent
 *
 * Description:
 *   Close the hosts file.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void endhostent(void)
{
#ifdef CONFIG_NETDB_HOSTFILE
  FAR struct task_info_s *info = task_get_info();

  if (info->ta_hoststream != NULL)
    {
      fclose(info->ta_hoststream);
      info->ta_hoststream = NULL;
    }
#endif
}
