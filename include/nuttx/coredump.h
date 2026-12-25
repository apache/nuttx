/****************************************************************************
 * include/nuttx/coredump.h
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

#ifndef __INCLUDE_NUTTX_COREDUMP_H
#define __INCLUDE_NUTTX_COREDUMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <elf.h>
#include <unistd.h>
#include <sys/utsname.h>

#include <nuttx/nuttx.h>
#include <nuttx/streams.h>
#include <nuttx/memoryregion.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define COREDUMP_MAGIC          0x434f5245
#define COREDUMP_INFONAME_SIZE  ALIGN_UP(CONFIG_TASK_NAME_SIZE, 8)

/* Core dump levels, matching the PF_COREDUMP_* encoding so that a region
 * is emitted when its own level is at least the active one.
 */

#define COREDUMP_LEVEL_FULL     PF_COREDUMP_LEVEL(PF_COREDUMP_FULL)
#define COREDUMP_LEVEL_THREADS  PF_COREDUMP_LEVEL(PF_COREDUMP_THREADS)
#define COREDUMP_LEVEL_CURRENT  PF_COREDUMP_LEVEL(PF_COREDUMP_CURRENT)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Plaintext coredump head (8 bytes, host byte order).  It precedes every
 * core dump written to a device so a reader can rank and compare stored
 * dumps, also when the payload itself is compressed.
 */

struct coredump_head_s
{
  uint32_t magic;
  uint32_t seqno;
};

/* Coredump information for block header */

struct coredump_info_s
{
  struct utsname  name;
  struct timespec time;
  size_t          size;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: coredump_add_memory_region
 *
 * Description:
 *   Use coredump to dump the memory of the specified area.
 *
 ****************************************************************************/

int coredump_add_memory_region(FAR const void *ptr, size_t size,
                               uint32_t flags);

/****************************************************************************
 * Name: coredump_remove_memory_region
 *
 * Description:
 *   Remove a previously registered memory region from the coredump list.
 *
 ****************************************************************************/

int coredump_remove_memory_region(FAR const void *ptr, size_t size);

/****************************************************************************
 * Name: coredump
 *
 * Description:
 *   This function for generating core dump stream at a given level.
 *
 * Input Parameters:
 *   regions - The memory regions to dump, NULL for none.  The regions
 *             registered with coredump_add_memory_region() are dumped
 *             whatever this holds.
 *   stream  - The output stream.
 *   pid     - The task to dump, INVALID_PROCESS_ID for all of them.
 *   level   - The content level, one of COREDUMP_LEVEL_CURRENT,
 *             COREDUMP_LEVEL_THREADS or COREDUMP_LEVEL_FULL.
 *
 ****************************************************************************/

int coredump(FAR const struct memory_region_s *regions,
             FAR struct lib_outstream_s *stream,
             pid_t pid, uint32_t level);

/****************************************************************************
 * Name: coredump_get_info
 *
 * Description:
 *   Read a stored coredump's metadata (size/time/uname) from the info
 *   note.  base points at the payload, right after the plaintext head.
 *
 * Input Parameters:
 *   stream     - The stream to read from.
 *   base       - Offset of the payload inside the stream.
 *   info       - Location to return the metadata in.
 *   compressed - Location to report whether the payload is compressed.
 *
 * Returned Value:
 *   Zero on success, negative errno on failure.
 *
 ****************************************************************************/

int coredump_get_info(FAR struct lib_sistream_s *stream, off_t base,
                      FAR struct coredump_info_s *info,
                      FAR bool *compressed);

#endif /* __INCLUDE_NUTTX_COREDUMP_H */
