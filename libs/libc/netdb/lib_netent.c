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

#include <nuttx/config.h>

#include <netdb.h>

#ifdef CONFIG_NETDB_NETWORKFILE
#  include <ctype.h>
#  include <stdio.h>
#  include <string.h>
#  include <strings.h>
#  include <nuttx/tls_task.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct netdb_network_s
{
  FAR FILE *stream;
  bool stayopen;
  struct netent entry;
  FAR char *aliases[CONFIG_NETDB_MAX_ALTNAMES + 1];
  char line[CONFIG_NETDB_BUFSIZE];
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdb_network
 ****************************************************************************/

static FAR struct netdb_network_s *netdb_network(void)
{
  FAR struct task_info_s *info = task_get_info();

  task_info_init_buffer(info->ta_network, sizeof(*info->ta_network));
  return info->ta_network;
}

/****************************************************************************
 * Name: netdb_number
 *
 * Description:
 *   Each part of a network number contributes one byte, even when
 *   trailing components are omitted (e.g. 172.16 denotes 0xac10).
 *
 ****************************************************************************/

static bool netdb_number(FAR const char *str, FAR uint32_t *net)
{
  uint32_t result = 0;
  unsigned int value;
  int i;

  for (i = 0; i < 4; i++)
    {
      if (!isdigit((unsigned char)*str))
        {
          return false;
        }

      value = 0;
      do
        {
          value = value * 10 + (*str++ - '0');
          if (value > 255)
            {
              return false;
            }
        }
      while (isdigit((unsigned char)*str));

      result = (result << 8) | value;
      if (*str == '\0')
        {
          *net = result;
          return true;
        }

      if (*str++ != '.')
        {
          return false;
        }
    }

  return false;
}

/****************************************************************************
 * Name: netdb_nextnet
 ****************************************************************************/

static FAR struct netent *netdb_nextnet(FAR struct netdb_network_s *db)
{
  FAR struct netent *entry = &db->entry;
  FAR const char *delim = " \t\r\n";
  FAR char *saveptr;
  FAR char *number;
  FAR char *alias;
  int ch;
  int i;

  while (fgets(db->line, sizeof(db->line), db->stream) != NULL)
    {
      /* Discard an overlong record as a unit.  Its tail could look like
       * another network.
       */

      if (strchr(db->line, '\n') == NULL)
        {
          ch = fgetc(db->stream);
          if (ch != EOF && ch != '\n')
            {
              do
                {
                  ch = fgetc(db->stream);
                }
              while (ch != EOF && ch != '\n');

              continue;
            }
        }

      db->line[strcspn(db->line, "#")] = '\0';
      entry->n_name = strtok_r(db->line, delim, &saveptr);
      if (entry->n_name == NULL)
        {
          continue;
        }

      number = strtok_r(NULL, delim, &saveptr);
      if (number == NULL || !netdb_number(number, &entry->n_net))
        {
          continue;
        }

      for (i = 0; i < CONFIG_NETDB_MAX_ALTNAMES; i++)
        {
          alias = strtok_r(NULL, delim, &saveptr);
          if (alias == NULL)
            {
              break;
            }

          db->aliases[i] = alias;
        }

      db->aliases[i] = NULL;
      entry->n_aliases = db->aliases;
      entry->n_addrtype = AF_INET;
      return entry;
    }

  return NULL;
}

/****************************************************************************
 * Name: netdb_findnet
 ****************************************************************************/

static FAR struct netent *netdb_findnet(FAR const char *name, uint32_t net)
{
  FAR struct netdb_network_s *db = netdb_network();
  FAR struct netent *entry;
  FAR char **alias;

  if (db == NULL)
    {
      return NULL;
    }

  setnetent(db->stayopen);
  if (db->stream == NULL)
    {
      h_errno = NO_RECOVERY;
      return NULL;
    }

  while ((entry = netdb_nextnet(db)) != NULL)
    {
      if (name == NULL)
        {
          if (net == entry->n_net)
            {
              break;
            }

          continue;
        }

      if (strcasecmp(name, entry->n_name) == 0)
        {
          break;
        }

      for (alias = entry->n_aliases; *alias != NULL; alias++)
        {
          if (strcasecmp(name, *alias) == 0)
            {
              break;
            }
        }

      if (*alias != NULL)
        {
          break;
        }
    }

  if (entry == NULL)
    {
      h_errno = ferror(db->stream) ? NO_RECOVERY : HOST_NOT_FOUND;
    }

  if (!db->stayopen)
    {
      endnetent();
    }

  return entry;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: setnetent
 *
 * Description:
 *   Go back to the first entry of the networks database.
 *
 * Input Parameters:
 *   stayopen - Keep the file open after a lookup.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void setnetent(int stayopen)
{
#ifdef CONFIG_NETDB_NETWORKFILE
  FAR struct netdb_network_s *db = netdb_network();

  if (db != NULL)
    {
      db->stayopen = stayopen != 0;
      if (db->stream != NULL)
        {
          rewind(db->stream);
        }
      else
        {
          db->stream = fopen(CONFIG_NETDB_NETWORKCONF_PATH, "re");
        }
    }
#else
  UNUSED(stayopen);
#endif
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
 *   The next entry or NULL at EOF or on error.
 *
 ****************************************************************************/

FAR struct netent *getnetent(void)
{
#ifdef CONFIG_NETDB_NETWORKFILE
  FAR struct netdb_network_s *db = netdb_network();

  if (db != NULL)
    {
      if (db->stream == NULL)
        {
          setnetent(0);
        }

      if (db->stream != NULL)
        {
          return netdb_nextnet(db);
        }
    }
#endif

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
 *   The matching entry or NULL if unavailable.
 *
 ****************************************************************************/

FAR struct netent *getnetbyname(FAR const char *name)
{
#ifdef CONFIG_NETDB_NETWORKFILE
  if (name != NULL)
    {
      return netdb_findnet(name, 0);
    }
#else
  UNUSED(name);
#endif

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
 *   The matching entry or NULL if unavailable.
 *
 ****************************************************************************/

FAR struct netent *getnetbyaddr(uint32_t net, int type)
{
#ifdef CONFIG_NETDB_NETWORKFILE
  if (type == AF_INET)
    {
      return netdb_findnet(NULL, net);
    }
#else
  UNUSED(net);
  UNUSED(type);
#endif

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
#ifdef CONFIG_NETDB_NETWORKFILE
  FAR struct netdb_network_s *db = task_get_info()->ta_network;

  if (db != NULL)
    {
      if (db->stream != NULL)
        {
          fclose(db->stream);
          db->stream = NULL;
        }

      db->stayopen = false;
    }
#endif
}
