/****************************************************************************
 * include/nuttx/mm/kfence.h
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

#ifndef __INCLUDE_NUTTX_MM_KFENCE_H
#define __INCLUDE_NUTTX_MM_KFENCE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#ifdef CONFIG_MM_KFENCE

#include <stdbool.h>
#include <stddef.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MM_KFENCE_RPT_OVERFLOW   1
#define MM_KFENCE_RPT_UAF        2
#define MM_KFENCE_RPT_DOUBLEFREE 3

#define MM_KFENCE_OFFSET_EXACT   0
#define MM_KFENCE_OFFSET_REGION  1

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The address identifies a report. It may already have been released. */

struct mm_kfence_last_s
{
  unsigned int seq;
  int          type;
  FAR void    *mem;
  size_t       size;
  size_t       offset;
  int          offset_kind;
  int          alloc_pid;
  int          free_pid;
  int          detect_pid;
  int          bt_frames;
  int          bt_truncated;
  char         alloc_comm[16];
  char         free_comm[16];
  char         detect_comm[16];
};

#ifdef CONFIG_MM_KFENCE_LEAK

/* Both score views of one group in the last completed scan. */

struct mm_kfence_leak_observation_s
{
  unsigned int       epoch;
  unsigned int       scan_seq;
  int                pid;
  unsigned int       count;
  unsigned long long bytes;
  int                current_score;
  int                current_feats;
  int                retained_score;
  int                retained_feats;
  unsigned int       first_over_seq;
  FAR void           *site_pc;
  FAR void           *rep_mem;
  size_t             rep_size;
  bool               warned;
  bool               pending;
};

#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* Print a counter snapshot or a bounded list of tracked objects. */

void mm_kfence_stats(void);
void mm_kfence_objects(void);

/* Read the current report counts.  Output arguments may be NULL.
 * The return value is one when the detector is enabled.
 */

int mm_kfence_counters(FAR unsigned int *tracked_total,
                       FAR unsigned int *overflow, FAR unsigned int *uaf,
                       FAR unsigned int *doublefree);

/* Snapshot the report sequence before a batch with distinct addresses.
 * Count matching reports since that snapshot, or return a negative errno
 * if the requested window no longer fits in the 512-report history.
 */

unsigned int mm_kfence_report_seq(void);
int mm_kfence_report_match(FAR void *mem, int type, unsigned int since_seq);

/* Copy the latest report. Return one for a snapshot, zero if none has
 * been recorded, or -EINVAL if out is NULL. Use seq to check attribution.
 * Offset applies only to overflow and write-after-free reports.
 */

int mm_kfence_report_last(FAR struct mm_kfence_last_s *out);

/* Read counters together with the sampling interval and group capacity.
 * Any output may be NULL. The group capacity is zero without scans.
 */

int mm_kfence_perf_stats(FAR unsigned int *tracked_total,
                         FAR unsigned int *dropped,
                         FAR unsigned int *sampled_out,
                         FAR int *sample_n, FAR int *groups_max);

/* Read the cumulative number of blocks drained on allocation failure
 * and the current quarantined payload in bytes. Either output may be NULL.
 */

int mm_kfence_oom_stats(FAR unsigned int *oom_drained, FAR size_t *qbytes);

/* Return the zero-based sample position for the given block. */

unsigned int mm_kfence_sample_offset(unsigned int block, unsigned int n);
#ifdef CONFIG_TESTING_KFENCE
/* Isolated test images only. A negative override bypasses selection.
 * Zero restores the configured interval. The probes share global state.
 */

unsigned int mm_kfence_sample_tick(void);
size_t mm_kfence_tracked_extra(void);
int mm_kfence_perf_set_sample_override(int n);
int mm_kfence_perf_decide_once(void);
int mm_kfence_perf_capture_bt_once(void);
int mm_kfence_perf_probe_absent_once(FAR void *mem);
int mm_kfence_perf_counter_once(void);
#endif

/* Snapshot tracking loss, fingerprint fallback and resize counters.
 * Outputs may be NULL.  The return value is one.
 */

int mm_kfence_table_stats(FAR unsigned int *dropped,
                          FAR unsigned int *fp_fallback,
                          FAR unsigned int *fp_canary_only);
int mm_kfence_realloc_stats(FAR unsigned int *inplace,
                            FAR unsigned int *move,
                            FAR unsigned int *fail,
                            FAR unsigned int *untracked);

/* Return one if the address currently names a live tracked object. */

int mm_kfence_is_tracked(FAR void *mem);

#ifdef CONFIG_MM_KFENCE_LEAK
/* Read the five effective weights. The test setter rejects changes
 * during an active session. Both return one on success.
 */

int mm_kfence_leak_get_weights(FAR int *weights);
#ifdef CONFIG_TESTING_KFENCE
int mm_kfence_leak_set_weights(int age, int count, int bytes, int exited,
                               int streak);
#endif

/* Task context only.  A negative PID includes all allocating tasks.
 * Start replaces the baseline.  Try-start refuses an active session.
 * Start and stop return zero on success.  Scan returns the number of
 * qualifying groups, including deferred and suppressed warnings.
 * The session query returns one while an epoch is active.  Errors
 * are reported as negative errno values.
 */

int mm_kfence_leak_start(int pid_filter);
int mm_kfence_leak_try_start(int pid_filter);
int mm_kfence_leak_scan(void);
int mm_kfence_leak_stop(void);
int mm_kfence_leak_is_active(void);

/* Read display counts and longest wait in scans from the last scan.
 * Return one on success.  Query a group by zero-based index before
 * stopping the epoch.  The group query returns the group count and
 * exposes the retained score with feature bits T=1 N=2 B=4 E=8 S=16.
 * Each call is serialized separately.  Output pointers may be NULL.
 */

int mm_kfence_leak_scan_stats(FAR int *shown_pending,
                              FAR int *shown_new,
                              FAR int *deferred,
                              FAR int *max_pending_wait);
int mm_kfence_leak_last_group(int index, FAR int *pid,
                              FAR unsigned int *count,
                              FAR unsigned long long *bytes,
                              FAR int *score, FAR int *feats,
                              FAR unsigned int *first_over_seq);

/* Copy current and retained score views of one zero-based group together.
 * Feature bits are T=1 N=2 B=4 E=8 S=16 in both views.  Return the group
 * count, or a negative errno for NULL output, invalid index or lock error.
 * The epoch and scan sequence identify this observation.  Calls for other
 * indices are serialized separately; this is not a whole-table snapshot.
 * Retained warning evidence must not be treated as the current scan score.
 *
 * Treat the two addresses as identifiers only.  Never dereference them.
 * The representative object may no longer be live after the scan.
 */

int mm_kfence_leak_observe_group(int index,
    FAR struct mm_kfence_leak_observation_s *out);

/* Read large objects excluded from scoring and repeat warnings withheld
 * during the latest scan. Both observations reset at the next start.
 * The first query returns one on success. The second returns the count.
 * A negative value reports a lock error.
 */

int mm_kfence_leak_last_big(FAR int *big_objects,
                            FAR unsigned long long *big_bytes);
int mm_kfence_leak_last_suppressed(void);

/* Set per-group logging.  Return the old setting or a negative errno. */

int mm_kfence_leak_set_verbose(int verbose);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_MM_KFENCE */
#endif /* __INCLUDE_NUTTX_MM_KFENCE_H */
