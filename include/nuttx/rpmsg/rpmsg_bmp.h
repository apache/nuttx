/****************************************************************************
 * include/nuttx/rpmsg/rpmsg_bmp.h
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

#ifndef __INCLUDE_NUTTX_RPMSG_RPMSG_BMP_H
#define __INCLUDE_NUTTX_RPMSG_RPMSG_BMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <sys/types.h>

#include <nuttx/rpmsg/rpmsg.h>

#ifdef CONFIG_RPMSG_BMP

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The driver mirrors the configuration table in three tiers:
 *
 *   rpmsg_bmp_s       <-> rpmsg_bmp_config_s        one per CPU
 *   rpmsg_bmp_dev_s   <-> rpmsg_bmp_dev_config_s    one per RX channel
 *   rpmsg_bmp_link_s  <-> (paired by name)          one per link
 */

struct rpmsg_bmp_s;

/* One RX channel on one CPU, owning one receive pool.  CPUs declaring the
 * same name form a full mesh.  A "base*" channel registers
 * /dev/rpmsg/<cpuname>, any other one /dev/rpmsg/<cpuname>_<name>.
 */

struct rpmsg_bmp_dev_config_s
{
  FAR const char *name;      /* Channel name, matched across CPUs */
  uint32_t        buf_size;  /* rpmsg_hdr + payload */
  uint32_t        buf_num;   /* Buffer count (power-of-2) */
  uint8_t         priority;  /* 0: CONFIG_RPMSG_WQUEUE_PRIORITY */
};

/* One CPU.  cpu is a logical topology id, not necessarily what
 * sched_getcpu() returns.  irqs[s] is the interrupt CPU s raises to notify
 * this CPU, indexed by logical id; the sender triggers it and this CPU
 * attaches it.  Entries of CPUs it never links with are not read.
 */

struct rpmsg_bmp_config_s
{
  FAR const int                            *irqs;       /* RX irq by sender */
  uint8_t                                   cpu;        /* Logical CPU id */
  FAR const char                           *cpuname;
  int                                       ndev;
  FAR const struct rpmsg_bmp_dev_config_s  *devs;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: rpmsg_bmp_initialize
 *
 * Description:
 *   Bring up the transport on the calling CPU: carve the shared memory,
 *   initialize this CPU's pools, create its links and attach its RX
 *   interrupt.  The handshake runs on the work queue, so this does not
 *   block on any peer.
 *
 *   Every CPU must use the same table, so all compute the same layout.
 *   cpu is passed in because only the platform knows its logical id.
 *   base MUST be uncached, 64-byte aligned and the same address on every
 *   CPU: the queues in shared memory carry pointers that peers dereference
 *   as they are, which the BMP single address space allows.
 *
 * Input Parameters:
 *   base - Shared memory start (Uncache, 64-byte aligned)
 *   len  - Shared memory size
 *   cfgs - Per-CPU configuration table, one entry per CPU
 *   ncfg - Entry count in cfgs[]
 *   cpu  - Calling CPU's logical id, matching one cfgs[i].cpu
 *   avail - Set on success to the bytes left after the transport's part,
 *           which starts at base; may be NULL
 *
 * Returned Value:
 *   An opaque handle on success; NULL on failure
 *
 ****************************************************************************/

FAR struct rpmsg_bmp_s *
rpmsg_bmp_initialize(FAR void *base, size_t len,
                     FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg,
                     uint8_t cpu, FAR size_t *avail);

/****************************************************************************
 * Name: rpmsg_bmp_uninitialize
 *
 * Description:
 *   Tear down the transport and release its resources.
 *
 * Input Parameters:
 *   bmp - Handle returned by rpmsg_bmp_initialize()
 *
 ****************************************************************************/

void rpmsg_bmp_uninitialize(FAR struct rpmsg_bmp_s *bmp);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_RPMSG_BMP */
#endif /* __INCLUDE_NUTTX_RPMSG_RPMSG_BMP_H */
