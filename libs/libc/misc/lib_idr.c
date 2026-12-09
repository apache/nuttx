/****************************************************************************
 * libs/libc/misc/lib_idr.c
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

#include <nuttx/lib/lib.h>
#include <nuttx/idr.h>
#include <nuttx/mutex.h>
#include <stdbool.h>
#include <sys/tree.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

RB_HEAD(idr_tree_s, idr_node_s);

struct idr_node_s
{
  RB_ENTRY(idr_node_s) link;
  unsigned long id;
  FAR void *data;
};

struct idr_s
{
  mutex_t lock;
  unsigned long lastid;
  unsigned long base;
  bool has_last;
  struct idr_tree_s alloced;
  struct idr_tree_s removed;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: idr_compare
 ****************************************************************************/

static int idr_compare(FAR struct idr_node_s *node,
                       FAR struct idr_node_s *root)
{
  /* When node < root, it should be placed on the left side of the tree */

  if (node->id == root->id)
    {
      return 0;
    }
  else if (node->id < root->id)
    {
      return -1;
    }

  return 1;
}

/****************************************************************************
 * Name: idr_create_node
 ****************************************************************************/

FAR static
struct idr_node_s *idr_create_node(FAR void *ptr, unsigned long id)
{
  FAR struct idr_node_s *node;

  node = lib_malloc(sizeof(struct idr_node_s));
  if (node == NULL)
    {
      return NULL;
    }

  node->id = id;
  node->data = ptr;
  return node;
}

/****************************************************************************
 * Name: RB_GENERATE_STATIC
 ****************************************************************************/

RB_GENERATE_STATIC(idr_tree_s, idr_node_s, link, idr_compare)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: idr_find
 ****************************************************************************/

FAR void *idr_find(FAR struct idr_s *idr, unsigned long id)
{
  FAR struct idr_node_s *node;
  struct idr_node_s search;

  if (idr == NULL)
    {
      return NULL;
    }

  search.id = id;
  nxmutex_lock(&idr->lock);
  node = RB_FIND(idr_tree_s, &idr->alloced, &search);
  if (node == NULL)
    {
      nxmutex_unlock(&idr->lock);
      return NULL;
    }

  nxmutex_unlock(&idr->lock);
  return node->data;
}

/****************************************************************************
 * Name: idr_get_next
 ****************************************************************************/

FAR void *idr_get_next(FAR struct idr_s *idr, FAR unsigned long *id)
{
  FAR struct idr_node_s *node;
  struct idr_node_s search;

  if (idr == NULL || id == NULL)
    {
      return NULL;
    }

  search.id = *id;
  nxmutex_lock(&idr->lock);
  node = RB_NFIND(idr_tree_s, &idr->alloced, &search);
  if (node == NULL)
    {
      nxmutex_unlock(&idr->lock);
      return NULL;
    }

  /* Update id */

  *id = node->id;
  nxmutex_unlock(&idr->lock);
  return node->data;
}

/****************************************************************************
 * Name: idr_remove
 ****************************************************************************/

FAR void *idr_remove(FAR struct idr_s *idr, unsigned long id)
{
  FAR struct idr_node_s *node;
  struct idr_node_s search;
  FAR void *ptr;

  if (idr == NULL)
    {
      return NULL;
    }

  search.id = id;
  nxmutex_lock(&idr->lock);
  node = RB_FIND(idr_tree_s, &idr->alloced, &search);
  if (node == NULL)
    {
      /* We did not find the corresponding node from the allocated tree */

      nxmutex_unlock(&idr->lock);
      return NULL;
    }

  ptr = node->data;
  node->data = NULL;

  /* We move the node from the allocated tree to the removed tree so that
   * it can be used the next time it is allocated to avoid multiple
   * allocations and reduce efficiency.
   */

  RB_REMOVE(idr_tree_s, &idr->alloced, node);
  RB_INSERT(idr_tree_s, &idr->removed, node);
  nxmutex_unlock(&idr->lock);
  return ptr;
}

/****************************************************************************
 * Name: idr_alloc
 ****************************************************************************/

int idr_alloc(FAR struct idr_s *idr, FAR void *ptr,
              unsigned long start,
              unsigned long end, unsigned long *result)
{
  FAR struct idr_node_s *node;
  FAR struct idr_node_s *temp;
  struct idr_node_s search;
  unsigned long max;

  if (idr == NULL || result == NULL)
    {
      return -EINVAL;
    }

  if (end > 0 && end <= start)
    {
      return -EINVAL;
    }

  *result = start;
  max = end > 0 ? end - 1 : ULONG_MAX;
  nxmutex_lock(&idr->lock);

  /* Check ID Value */

  if (*result < idr->base)
    {
      /* If it is less than the set base, then the search starts from
       * the base.
       */

      *result = idr->base;
    }

  if (*result > max)
    {
      nxmutex_unlock(&idr->lock);
      return -ENOSPC;
    }

  /* If the starting ID is already unallocated, use it immediately (reusing
   * a matching node from the removed tree if one exists).
   */

  search.id = *result;
  node = RB_FIND(idr_tree_s, &idr->removed, &search);
  if (node != NULL)
    {
      RB_REMOVE(idr_tree_s, &idr->removed, node);
      node->data = ptr;
      RB_INSERT(idr_tree_s, &idr->alloced, node);
      goto out;
    }

  temp = RB_FIND(idr_tree_s, &idr->alloced, &search);
  if (temp == NULL)
    {
      goto create;
    }

  /* Check if there is a removed hole inside the contiguous prefix
   * [*result, idr->lastid].
   */

  node = RB_NFIND(idr_tree_s, &idr->removed, &search);
  if (node != NULL && node->id <= max &&
      idr->has_last && node->id <= idr->lastid)
    {
      RB_REMOVE(idr_tree_s, &idr->removed, node);
      node->data = ptr;
      *result = node->id;
      RB_INSERT(idr_tree_s, &idr->alloced, node);
      goto out;
    }

  /* Branch prediction: if sequential allocations up to lastid are still in
   * range and no removed hole exists below lastid, try lastid + 1.
   */

  if (idr->has_last && idr->lastid >= *result && idr->lastid < max)
    {
      search.id = idr->lastid + 1;
      temp = RB_FIND(idr_tree_s, &idr->alloced, &search);
      if (temp == NULL)
        {
          *result = search.id;
          node = RB_FIND(idr_tree_s, &idr->removed, &search);
          if (node != NULL)
            {
              RB_REMOVE(idr_tree_s, &idr->removed, node);
              node->data = ptr;
              RB_INSERT(idr_tree_s, &idr->alloced, node);
              idr->lastid = *result;
              goto out;
            }

          goto create;
        }
    }

  /* Cache miss, then we need to traverse the tree without overflowing max */

  for (; ; )
    {
      search.id = *result;
      temp = RB_FIND(idr_tree_s, &idr->alloced, &search);
      if (temp == NULL)
        {
          node = RB_FIND(idr_tree_s, &idr->removed, &search);
          if (node != NULL)
            {
              RB_REMOVE(idr_tree_s, &idr->removed, node);
              node->data = ptr;
              RB_INSERT(idr_tree_s, &idr->alloced, node);
              if ((!idr->has_last && *result == idr->base) ||
                  (idr->has_last && *result == idr->lastid + 1))
                {
                  idr->lastid   = *result;
                  idr->has_last = true;
                }

              goto out;
            }

          goto create;
        }

      if (*result == max)
        {
          break;
        }

      (*result)++;
    }

  /* There are no available IDs in this range. */

  nxmutex_unlock(&idr->lock);
  return -ENOSPC;

create:
  node = RB_MIN(idr_tree_s, &idr->removed);
  if (node != NULL)
    {
      RB_REMOVE(idr_tree_s, &idr->removed, node);
      node->id   = *result;
      node->data = ptr;
    }
  else
    {
      node = idr_create_node(ptr, *result);
      if (node == NULL)
        {
          nxmutex_unlock(&idr->lock);
          return -ENOMEM;
        }
    }

  RB_INSERT(idr_tree_s, &idr->alloced, node);

  /* Advance lastid only when *result extends the contiguous prefix from
   * idr->base.
   */

  if ((!idr->has_last && *result == idr->base) ||
      (idr->has_last && *result == idr->lastid + 1))
    {
      idr->lastid   = *result;
      idr->has_last = true;
    }

out:
  nxmutex_unlock(&idr->lock);
  return OK;
}

/****************************************************************************
 * Name: idr_init_base
 ****************************************************************************/

FAR struct idr_s *idr_init_base(unsigned long base)
{
  FAR struct idr_s *idr;

  idr = lib_zalloc(sizeof(struct idr_s));
  if (idr == NULL)
    {
      return NULL;
    }

  idr->base = base;
  RB_INIT(&idr->alloced);
  RB_INIT(&idr->removed);
  nxmutex_init(&idr->lock);
  return idr;
}

/****************************************************************************
 * Name: idr_destroy
 ****************************************************************************/

void idr_destroy(FAR struct idr_s *idr)
{
  FAR struct idr_node_s *node;
  FAR struct idr_node_s *temp;

  if (idr == NULL)
    {
      return;
    }

  /* Release the space occupied by each node in the RB tree */

  nxmutex_lock(&idr->lock);
  RB_FOREACH_SAFE(node, idr_tree_s, &idr->removed, temp)
    {
      RB_REMOVE(idr_tree_s, &idr->removed, node);
      lib_free(node);
    }

  RB_FOREACH_SAFE(node, idr_tree_s, &idr->alloced, temp)
    {
      RB_REMOVE(idr_tree_s, &idr->alloced, node);
      lib_free(node);
    }

  nxmutex_unlock(&idr->lock);
  nxmutex_destroy(&idr->lock);
  lib_free(idr);
}
