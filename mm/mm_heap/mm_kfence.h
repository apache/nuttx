/****************************************************************************
 * mm/mm_heap/mm_kfence.h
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

#ifndef __MM_MM_HEAP_MM_KFENCE_H
#define __MM_MM_HEAP_MM_KFENCE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_MM_KFENCE_LEAK
#  define MM_KFENCE_CALLER() ((FAR void *)return_address(0))
#else
#  define MM_KFENCE_CALLER() NULL
#endif

#define MM_KFENCE_MAX_TRACK         CONFIG_MM_KFENCE_MAX_TRACK
#define MM_KFENCE_COMM_LEN          16
#define MM_KFENCE_BT_DEPTH          CONFIG_MM_KFENCE_BT_DEPTH
#define MM_KFENCE_QUARANTINE_MAXSIZE 16384

/* Limit the sum of requested sizes, excluding allocator overhead. */

#define MM_KFENCE_QUARANTINE_BUDGET_BYTES \
  CONFIG_MM_KFENCE_QUARANTINE_BUDGET_BYTES

#define MM_KFENCE_OOM_BATCH          8
#define MM_KFENCE_OOM_ROUNDS         8

#define MM_KFENCE_STATE_EMPTY       0
#define MM_KFENCE_STATE_USED        1
#define MM_KFENCE_STATE_QUARANTINED 2
#define MM_KFENCE_STATE_FREED       3
#define MM_KFENCE_STATE_MOVING      4

#define MM_KFENCE_REALLOC_UNTRACKED 0
#define MM_KFENCE_REALLOC_TRACKED   1
#define MM_KFENCE_REALLOC_MEMPOOL   2
#define MM_KFENCE_REALLOC_ZERO      3
#define MM_KFENCE_REALLOC_INVALID   4

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Links store the slot index plus one.  Zero ends a chain. */

struct mm_kfence_entry_s
{
  FAR void   *mem;
  int32_t     hash_next;
  int32_t     list_next;
  int32_t     list_prev;
  uint8_t     state;
#ifdef CONFIG_MM_KFENCE_LEAK
  uint8_t     leak_frame; /* Stack slot returning into the allocator API */
#endif
  pid_t       pid;
  FAR void   *heap;
  size_t      reqsize;
  uint32_t    age;
  uint32_t    fp_slot;    /* Fingerprint index plus one, zero if none */
  char        comm[MM_KFENCE_COMM_LEN];
  FAR void   *alloc_bt[MM_KFENCE_BT_DEPTH];
  pid_t       free_pid;   /* First release, retained until address reuse */
  char        free_comm[MM_KFENCE_COMM_LEN];
#ifdef CONFIG_MM_KFENCE_LEAK
  uint32_t    leak_epoch;   /* Epoch active at track time, 0=none */
  uint32_t    leak_gen;     /* Allocation generation of this slot */
  uint32_t    leak_task_id; /* Task token or zero when unknown */
  uint32_t    leak_time_ms; /* Monotonic allocation time, ms */
#endif
};

/* Hold a slot in MOVING while the allocator may release its old address.
 * Commit or roll back by slot, never by old address.
 */

struct mm_kfence_realloc_ctx_s
{
  FAR void *heap;
  FAR void *oldmem;
  size_t    old_reqsize;
  size_t    new_reqsize;
  int       slot;
  int       kind;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

bool mm_kfence_sample_decide(void);
size_t mm_kfence_tracked_extra(void);
void mm_kfence_untracked(FAR void *mem);
void mm_kfence_track(FAR void *heap, FAR void *mem, size_t reqsize,
                     FAR void *caller);
void mm_kfence_defer(FAR void *heap, FAR void *mem);
bool mm_kfence_free_hook(FAR void *heap, FAR void **pmem);
bool mm_kfence_oom_drain(FAR void *heap, size_t need);
bool mm_kfence_malloc_size(FAR void *heap, FAR void *mem, FAR size_t *out);

/* Internal chunks bypass sampling, registration and the mempool. */

FAR void *mm_kfence_raw_malloc(FAR void *heap, size_t size);
void mm_kfence_raw_free(FAR void *heap, FAR void *mem);
bool mm_kfence_realloc_begin(FAR void *heap, FAR void *oldmem, size_t size,
                             FAR struct mm_kfence_realloc_ctx_s *ctx,
                             FAR size_t *effsize);
void mm_kfence_realloc_end(FAR struct mm_kfence_realloc_ctx_s *ctx,
                           FAR void *newmem);
int mm_kfence_format_bt(FAR char *buf, size_t bufsize,
                        FAR void * const *bt);

#ifdef CONFIG_MM_KFENCE_LEAK
/* Access only while holding the heap detector critical section. */

void mm_kfence_loss_counters(FAR uint32_t *dropped, FAR uint32_t *sampled);
FAR const struct mm_kfence_entry_s *mm_kfence_entries(void);
FAR const struct mm_kfence_entry_s *mm_kfence_entry(FAR void *mem);
void mm_kfence_leak_record(FAR struct mm_kfence_entry_s *entry,
                            FAR void *caller);
#endif

#endif /* __MM_MM_HEAP_MM_KFENCE_H */
