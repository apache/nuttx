/****************************************************************************
 * net/netfilter/ip6t_sockopt.c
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

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <sys/param.h>

#include <nuttx/debug.h>
#include <nuttx/mutex.h>

#include "netfilter/iptables.h"
#include "xt_repl_pool.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Structure to store all info we need, including table data and
 * init/apply functions.
 */

struct ip6t_table_s
{
  FAR struct ip6t_replace *repl;
  FAR struct ip6t_replace *(*init_func)(void);
  FAR int (*apply_func)(FAR const struct ip6t_replace *);
};

/* Following structs represent the layout of an entry with standard/error
 * target (without matches). Mainly used to simplify initialization (entry
 * creation), not suggested to use under other situations, because there
 * might be matches between entry and target in data from user space.
 */

struct ip6t_standard_entry_s
{
  struct ip6t_entry entry;
  struct xt_standard_target target;
};

struct ip6t_error_entry_s
{
  struct ip6t_entry entry;
  struct xt_error_target target;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The socket options run under the lock of their own socket only.  This
 * lock keeps a replace from freeing the table while another socket reads
 * or replaces it.
 */

static mutex_t g_ip6t_lock = NXMUTEX_INITIALIZER;

static struct ip6t_table_s g_tables[] =
{
#ifdef CONFIG_NET_IPFILTER
  {NULL, ip6t_filter_init, ip6t_filter_apply},
#else
  {NULL, NULL, NULL}
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ip6t_table_init
 *
 * Description:
 *   Try initialize the table data if not initialized.
 *
 ****************************************************************************/

static void ip6t_table_init(FAR struct ip6t_table_s *table)
{
  if (table->repl == NULL && table->init_func != NULL)
    {
      table->repl = table->init_func();
    }
}

/****************************************************************************
 * Name: ip6t_table
 *
 * Description:
 *   Find table data by table name.
 *
 ****************************************************************************/

static FAR struct ip6t_table_s *ip6t_table(FAR const char *name)
{
  int i;

  for (i = 0; i < nitems(g_tables); i++)
    {
      ip6t_table_init(&g_tables[i]);
      if (g_tables[i].repl != NULL &&
          strcmp(g_tables[i].repl->name, name) == 0)
        {
          return &g_tables[i];
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: ip6t_table_repl
 *
 * Description:
 *   Find table data by table name.
 *
 ****************************************************************************/

static FAR struct ip6t_replace *ip6t_table_repl(FAR const char *name)
{
  FAR struct ip6t_table_s *table = ip6t_table(name);

  if (table)
    {
      return table->repl;
    }

  return NULL;
}

/****************************************************************************
 * Name: get_info
 *
 * Description:
 *   Fill table info into ip6t_getinfo structure.
 *
 * Input Parameters:
 *   get, len - The parameters from getsockopt.
 *
 ****************************************************************************/

static int get_info(FAR struct ip6t_getinfo *get, FAR socklen_t *len)
{
  FAR struct ip6t_replace *repl;

  if (*len != sizeof(*get))
    {
      nwarn("WARNING: ip6t get_info invalid length: %u (expected %zu)\n",
            *len, sizeof(*get));
      return -EINVAL;
    }

  repl = ip6t_table_repl(get->name);
  if (repl == NULL)
    {
      nwarn("WARNING: ip6t table '%s' not found\n", get->name);
      return -ENOENT;
    }

  get->valid_hooks = repl->valid_hooks;
  memcpy(get->hook_entry, repl->hook_entry, sizeof(get->hook_entry));
  memcpy(get->underflow, repl->underflow, sizeof(get->underflow));
  get->num_entries = repl->num_entries;
  get->size = repl->size;

  return OK;
}

/****************************************************************************
 * Name: get_entries
 *
 * Description:
 *   Fill entry info into ip6t_get_entries structure.
 *
 * Input Parameters:
 *   get, len - The parameters from getsockopt.
 *
 ****************************************************************************/

static int get_entries(FAR struct ip6t_get_entries *get, FAR socklen_t *len)
{
  FAR struct ip6t_replace *repl;

  if (*len < sizeof(*get) || *len != sizeof(*get) + get->size)
    {
      nwarn("WARNING: ip6t get_entries invalid length: %u\n", *len);
      return -EINVAL;
    }

  repl = ip6t_table_repl(get->name);
  if (repl == NULL)
    {
      nwarn("WARNING: ip6t table '%s' not found for get_entries\n",
            get->name);
      return -ENOENT;
    }

  if (get->size != repl->size)
    {
      nwarn("WARNING: ip6t get_entries size mismatch: "
            "requested %u, actual %u\n", get->size, repl->size);
      return -EAGAIN;
    }

  memcpy(get->entrytable, repl->entries, get->size);

  return OK;
}

/****************************************************************************
 * Name: check_replace
 *
 * Description:
 *   Check whether an ip6t_replace structure from user space is valid.
 *
 * Input Parameters:
 *   repl - The ip6t_replace structure to check.
 *
 * Returned Value:
 *   OK if repl is valid, otherwise -EINVAL.
 *
 ****************************************************************************/

static int check_replace(FAR const struct ip6t_replace *repl)
{
  FAR struct ip6t_entry *entry;
  unsigned int entry_count = 0;

  ip6t_entry_for_every(entry, repl->entries, repl->size)
    {
      entry_count++;
      if (entry->next_offset == 0)
        {
          nwarn("WARNING: ip6t entry %u has zero next_offset\n",
                entry_count);
          return -EINVAL;
        }
    }

  if (entry_count != repl->num_entries)
    {
      nwarn("WARNING: ip6t entry count mismatch: "
            "found %u, expected %u\n", entry_count, repl->num_entries);
      return -EINVAL;
    }

  /* May add more checks later. */

  return OK;
}

/****************************************************************************
 * Name: replace_entries
 *
 * Description:
 *   Apply replace data to kernel tables.
 *
 * Input Parameters:
 *   repl, len - The parameters from setsockopt.
 *
 ****************************************************************************/

static int replace_entries(FAR const struct ip6t_replace *repl,
                           socklen_t len)
{
  FAR struct ip6t_table_s *table = ip6t_table(repl->name);
  FAR struct ip6t_replace *new_repl = NULL;
  FAR struct ip6t_replace *old_repl;
  size_t capacity;
  int ret;

  if (table == NULL || table->repl == NULL)
    {
      nwarn("WARNING: ip6t replace_entries table '%s' not found\n",
            repl->name);
      return -ENOENT;
    }

  if (len < sizeof(*repl) || len != sizeof(*repl) + repl->size ||
      repl->valid_hooks != table->repl->valid_hooks)
    {
      nwarn("WARNING: ip6t replace_entries invalid params for table '%s'\n",
            repl->name);
      return -EINVAL;
    }

  /* Check replace struct before applying it. */

  ret = check_replace(repl);
  if (ret != OK)
    {
      return ret;
    }

  capacity = xt_repl_pool_capacity(table->repl);
  if (len > capacity)
    {
      new_repl = xt_repl_pool_alloc(len);
      if (new_repl == NULL)
        {
          nerr("ERROR: Failed to expand ip6t table '%s' to %u bytes\n",
               repl->name, len);
          return -ENOMEM;
        }

      memcpy(new_repl, repl, len);
    }

  /* Try to apply the config in replace data. */

  ret = table->apply_func(repl);
  if (ret != OK)
    {
      xt_repl_pool_free(new_repl);
      return ret;
    }

  ninfo("ip6t table '%s' replaced successfully\n", repl->name);
  if (new_repl != NULL)
    {
      old_repl = table->repl;
      table->repl = new_repl;
      xt_repl_pool_free(old_repl);
    }
  else
    {
      memcpy(table->repl, repl, len);

      if (len < capacity)
        {
          memset((FAR uint8_t *)table->repl + len, 0, capacity - len);
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ip6t_alloc_table
 *
 * Description:
 *   Allocate an initial table info with valid_hooks specified.
 *   Will generate a default entry with standard target for each valid hook,
 *   and an entry with error target at the end of entry table.
 *
 * Input Parameters:
 *   table       - The name of the table.
 *   valid_hooks - The valid_hooks of the table, it's a bitmask.
 *
 * Returned Value:
 *   Newly generated ip6t_replace structure.
 *
 ****************************************************************************/

FAR struct ip6t_replace *ip6t_alloc_table(FAR const char *table,
                                          unsigned int valid_hooks)
{
  FAR struct ip6t_replace *repl;
  FAR struct ip6t_standard_entry_s *entry;
  FAR struct ip6t_error_entry_s *error_entry;
  size_t entry_size;
  unsigned int hook;
  unsigned int num_hooks;

  if (table == NULL || valid_hooks == 0 ||
      valid_hooks > (1 << NF_INET_NUMHOOKS))
    {
      return NULL;
    }

  num_hooks = popcount(valid_hooks);

  /* There will be num_hooks entries with standard target (ACCEPT). */

  entry_size = num_hooks * sizeof(struct ip6t_standard_entry_s);

  /* An error target as final entry. */

  entry_size += sizeof(struct ip6t_error_entry_s);

  repl = xt_repl_pool_alloc(sizeof(*repl) + entry_size);
  if (repl == NULL)
    {
      nerr("ERROR: Failed to allocate ip6t table '%s' from repl pool\n",
           table);
      return NULL;
    }

  strlcpy(repl->name, table, sizeof(repl->name));
  repl->valid_hooks = valid_hooks;
  repl->num_entries = num_hooks + 1;
  repl->size = entry_size;

  entry = (FAR struct ip6t_standard_entry_s *)(repl->entries);

  for (hook = 0; hook < NF_INET_NUMHOOKS; hook++)
    {
      if ((valid_hooks >> hook & 0x01) == 0)
        {
          continue;
        }

      repl->hook_entry[hook] = (uintptr_t)entry - (uintptr_t)(repl->entries);
      repl->underflow[hook] = repl->hook_entry[hook];

      entry->target.verdict = -NF_ACCEPT - 1;
      IP6T_FILL_ENTRY(entry, XT_STANDARD_TARGET);

      entry++;
    }

  error_entry = (FAR struct ip6t_error_entry_s *)entry;
  strlcpy(error_entry->target.errorname, XT_ERROR_TARGET,
          sizeof(error_entry->target.errorname));
  IP6T_FILL_ENTRY(error_entry, XT_ERROR_TARGET);

  return repl;
}

/****************************************************************************
 * Name: ip6t_setsockopt
 *
 * Description:
 *   setsockopt function of iptables.
 *
 ****************************************************************************/

int ip6t_setsockopt(FAR struct socket *psock, int option,
                    FAR const void *value, socklen_t value_len)
{
  int ret;

  nxmutex_lock(&g_ip6t_lock);

  switch (option)
    {
      case IP6T_SO_SET_REPLACE:
        ret = replace_entries(value, value_len);
        break;

      default:
        ret = -ENOPROTOOPT;
        break;
    }

  nxmutex_unlock(&g_ip6t_lock);
  return ret;
}

/****************************************************************************
 * Name: ip6t_getsockopt
 *
 * Description:
 *   getsockopt function of iptables.
 *
 ****************************************************************************/

int ip6t_getsockopt(FAR struct socket *psock, int option,
                    FAR void *value, FAR socklen_t *value_len)
{
  int ret;

  nxmutex_lock(&g_ip6t_lock);

  switch (option)
    {
      case IP6T_SO_GET_INFO:
        ret = get_info(value, value_len);
        break;

      case IP6T_SO_GET_ENTRIES:
        ret = get_entries(value, value_len);
        break;

      default:
        ret = -ENOPROTOOPT;
        break;
    }

  nxmutex_unlock(&g_ip6t_lock);
  return ret;
}
