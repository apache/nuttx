/****************************************************************************
 * mm/mm_heap/mm_memdump.c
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

#include <stdio.h>
#include <assert.h>
#include <execinfo.h>

#include <nuttx/debug.h>
#include <nuttx/mm/mm.h>
#include <nuttx/sched.h>
#include <nuttx/mm/kasan.h>

#include "mm_heap/mm.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_MM_RECORD_PID
#  define MEMDUMP_PID_FORMAT      "%6d"
#  define MEMDUMP_PID_HEADER      "%6s"
#  define MEMDUMP_PID_ARG(n)      (n),
#else
#  define MEMDUMP_PID_FORMAT      ""
#  define MEMDUMP_PID_HEADER      ""
#  define MEMDUMP_PID_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD_SEQNO
#  define MEMDUMP_SEQNO_FORMAT    "%12lu"
#  define MEMDUMP_SEQNO_HEADER    "%12s"
#  define MEMDUMP_SEQNO_ARG(n)    (n),
#else
#  define MEMDUMP_SEQNO_FORMAT    ""
#  define MEMDUMP_SEQNO_HEADER    ""
#  define MEMDUMP_SEQNO_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD_STACK
#  define MEMDUMP_STACK_HEADER    "%s"
#  define MEMDUMP_STACK_ARG(s)    , (s)
#else
#  define MEMDUMP_STACK_HEADER    ""
#  define MEMDUMP_STACK_ARG(s)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mm_memdump_priv_s
{
  struct mm_memdump_s dump;
  struct mallinfo_task info;
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
  FAR struct mm_allocnode_s *node[CONFIG_MM_HEAP_BIGGEST_COUNT];
  size_t filled;
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void memdump_allocnode(FAR struct mm_allocnode_s *node)
{
  size_t nodesize = MM_SIZEOF_NODE(node);
  size_t overhead = MM_SIZEOF_ALLOCNODE;

#ifdef CONFIG_MM_RECORD_STACK
  char buf[BACKTRACE_BUFFER_SIZE(CONFIG_LIBC_BACKTRACE_DEPTH)] = "";
  FAR void **stack;
  int stacksize;

  stack = backtrace_get(node->stack, &stacksize);
  if (stack && stacksize)
    {
      backtrace_format(buf, sizeof(buf), stack, stacksize);
    }
#else
  const char *buf = "";
#endif

  syslog(LOG_INFO, MEMDUMP_PID_FORMAT "%12zu%9zu"
         MEMDUMP_SEQNO_FORMAT
         "%*p %s\n",
         MEMDUMP_PID_ARG(node->pid)
         nodesize, overhead,
         MEMDUMP_SEQNO_ARG(node->seqno)
         BACKTRACE_PTR_FMT_WIDTH,
         (FAR const char *)node + MM_SIZEOF_ALLOCNODE, buf);
}

#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
static int memdump_record_comare(FAR const void *a, FAR const void *b)
{
  FAR struct mm_allocnode_s *node_a = *(FAR struct mm_allocnode_s **)a;
  FAR struct mm_allocnode_s *node_b = *(FAR struct mm_allocnode_s **)b;
  size_t size_a = MM_SIZEOF_NODE(node_a);
  size_t size_b = MM_SIZEOF_NODE(node_b);

  return size_a > size_b ? 1 : -1;
}

static void memdump_record_biggest(FAR struct mm_memdump_priv_s *priv,
                                   FAR struct mm_allocnode_s *node)
{
  if (priv->filled < CONFIG_MM_HEAP_BIGGEST_COUNT)
    {
      priv->node[priv->filled] = node;
      priv->filled++;
    }
  else
    {
      if (MM_SIZEOF_NODE(node) <= MM_SIZEOF_NODE(priv->node[0]))
        {
          return;
        }

      priv->node[0] = node;
    }

  if (priv->filled > 1)
    {
      qsort(priv->node, priv->filled, sizeof(struct mm_allocnode_s *),
            memdump_record_comare);
    }
}

static void memdump_dump_biggestnodes(FAR struct mm_memdump_priv_s *priv)
{
  size_t i;

  for (i = 0; i < priv->filled; i++)
    {
      priv->info.uordblks += MM_SIZEOF_NODE(priv->node[i]);
      memdump_allocnode(priv->node[i]);
    }

  priv->info.aordblks = priv->filled;
}

#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
static inline_function
void memdump_info_pool(FAR struct mm_memdump_priv_s *priv,
                       FAR struct mm_heap_s *heap)
{
  priv->info = mempool_multiple_info_task(heap->mm_mpool, &priv->dump);
}

static inline_function
void memdump_dump_pool(FAR struct mm_memdump_priv_s *priv,
                       FAR struct mm_heap_s *heap)
{
  if (priv->info.aordblks > 0)
    {
      mempool_multiple_memdump(heap->mm_mpool, &priv->dump);
    }
}
#else
#  define memdump_info_pool(priv,heap)
#  define memdump_dump_pool(priv,heap)
#endif

static void memdump_handler(FAR struct mm_allocnode_s *node, FAR void *arg)
{
  FAR struct mm_memdump_priv_s *priv = arg;
  FAR const struct mm_memdump_s *dump = &priv->dump;
  size_t nodesize = MM_SIZEOF_NODE(node);

  if (MM_NODE_IS_ALLOC(node))
    {
      DEBUGASSERT(nodesize >= MM_SIZEOF_ALLOCNODE);
      if (dump->pid == PID_MM_ORPHAN && MM_DUMP_SEQNO(dump, node))
        {
          FAR struct mm_allocnode_s *next = (FAR struct mm_allocnode_s *)
                                            ((FAR char *)node + nodesize);

          if (MM_PREVNODE_IS_FREE(node) || MM_NODE_IS_FREE(next))
            {
              priv->info.aordblks++;
              priv->info.uordblks += nodesize;
              memdump_allocnode(node);
            }
        }
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
      else if (dump->pid == PID_MM_BIGGEST && MM_DUMP_SEQNO(dump, node))
        {
          memdump_record_biggest(priv, node);
        }
#endif
      else if ((MM_DUMP_ASSIGN(dump, node) || MM_DUMP_ALLOC(dump, node) ||
                MM_DUMP_LEAK(dump, node)) && MM_DUMP_SEQNO(dump, node))
        {
          priv->info.aordblks++;
          priv->info.uordblks += nodesize;
          memdump_allocnode(node);
        }
    }
  else if (dump->pid == PID_MM_FREE)
    {
      FAR struct mm_freenode_s *fnode = (FAR void *)node;

      DEBUGASSERT(nodesize >= MM_MIN_CHUNK);
      DEBUGASSERT(kasan_clear_tag(fnode->blink->flink) ==
                  kasan_clear_tag(fnode));
      DEBUGASSERT(MM_SIZEOF_NODE(fnode->blink) <= nodesize);
      DEBUGASSERT(fnode->flink == NULL ||
                  kasan_clear_tag(fnode->flink->blink) ==
                  kasan_clear_tag(fnode));
      DEBUGASSERT(fnode->flink == NULL ||
                  MM_SIZEOF_NODE(fnode->flink) == 0 ||
                  MM_SIZEOF_NODE(fnode->flink) >= nodesize);

      priv->info.aordblks++;
      priv->info.uordblks += nodesize;
      syslog(LOG_INFO, "%12zu%9zu%*p\n",
             nodesize, MM_ALLOCNODE_OVERHEAD, BACKTRACE_PTR_FMT_WIDTH,
             ((FAR char *)node + MM_SIZEOF_ALLOCNODE));
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_memdump
 *
 * Description:
 *   mm_memdump returns a memory info about specified pid of task/thread.
 *   if pid equals -1, this function will dump all allocated node and output
 *   backtrace for every allocated node for this heap, if pid equals -2, this
 *   function will dump all free node for this heap, and if pid is greater
 *   than or equal to 0, will dump pid allocated node and output backtrace.
 ****************************************************************************/

void mm_memdump(FAR struct mm_heap_s *heap,
                FAR const struct mm_memdump_s *dump)
{
  struct mm_memdump_priv_s priv;
  pid_t pid = dump->pid;

  memset(&priv, 0, sizeof(struct mm_memdump_priv_s));
  priv.dump.pid = pid;

#ifdef CONFIG_MM_RECORD_SEQNO
  if (dump->seqmin == 0 && dump->seqmax == 0)
    {
      priv.dump.seqmax = ULONG_MAX;
    }
  else
    {
      priv.dump.seqmin = dump->seqmin;
      priv.dump.seqmax = dump->seqmax;
    }
#endif

  switch (pid)
    {
      case PID_MM_MEMPOOL:
        syslog(LOG_INFO, "Memdump mempool\n");
        break;
      case PID_MM_LEAK:
        syslog(LOG_INFO, "Memdump leak\n");
        memdump_info_pool(&priv, heap);
        break;
      case PID_MM_ALLOC:
        syslog(LOG_INFO, "Dump all used memory node info\n");
        memdump_info_pool(&priv, heap);
        break;
      case PID_MM_FREE:
        syslog(LOG_INFO, "Dump all free memory node info\n");
        break;
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
      case PID_MM_BIGGEST:
        syslog(LOG_INFO, "Memdump biggest allocated top %d\n",
                        CONFIG_MM_HEAP_BIGGEST_COUNT);
        break;
#endif
      case PID_MM_ORPHAN:
        syslog(LOG_INFO, "Dump allocated orphan nodes\n");
        break;

      default:
        if (pid >= 0)
          {
            FAR struct tcb_s *tcb = NULL;

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
            tcb = nxsched_get_tcb(pid);
#endif

            if (tcb == NULL)
              {
                syslog(LOG_INFO, "Memdump task Unknown\n");
              }
            else
              {
                syslog(LOG_INFO, "Memdump task stack_alloc_ptr: %p,"
                                " adj_stack_size: %zu, name: %s\n",
                                tcb->stack_alloc_ptr, tcb->adj_stack_size,
                                get_task_name(tcb));
              }

            /* mm/ is compiled for user space too, but only the kernel has
             * nxsched_put_tcb().  nxsched_get_tcb() above has the same
             * condition.
             */

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
            nxsched_put_tcb(tcb);
#endif
            memdump_info_pool(&priv, heap);
          }
        else
          {
            syslog(LOG_INFO, "Memdump no support %d\n", pid);
          }

        break;
    }

  if (pid != PID_MM_FREE)
    {
      syslog(LOG_INFO, MEMDUMP_PID_HEADER "%12s%9s"
                       MEMDUMP_SEQNO_HEADER
                       "%*s " MEMDUMP_STACK_HEADER "\n",
                       MEMDUMP_PID_ARG("PID")
                       "Size", "Overhead",
                       MEMDUMP_SEQNO_ARG("Sequence")
                       BACKTRACE_PTR_FMT_WIDTH,
                       "Address" MEMDUMP_STACK_ARG(" Backtrace"));
    }
  else
    {
      syslog(LOG_INFO, "%12s%9s%*s\n",
             "Size", "Overhead", BACKTRACE_PTR_FMT_WIDTH, "Address");
    }

  memdump_dump_pool(&priv, heap);

  mm_free_delaylist(heap);
  mm_foreach(heap, memdump_handler, &priv);

#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
  if (pid == PID_MM_BIGGEST)
    {
      memdump_dump_biggestnodes(&priv);
    }
#endif

  syslog(LOG_INFO, "%12s%12s\n", "Total Blks", "Total Size");
  syslog(LOG_INFO, "%12zu%12zu\n", priv.info.aordblks, priv.info.uordblks);
}
