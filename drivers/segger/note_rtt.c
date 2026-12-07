/****************************************************************************
 * drivers/segger/note_rtt.c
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

#include <nuttx/note/note_driver.h>
#include <nuttx/rtt.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct notertt_s
{
  struct note_driver_s driver;
  struct lib_rttoutstream_s stream;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void notertt_add(FAR struct note_driver_s *drv,
                        FAR const void *note, size_t len,
                        bool noswitches);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct note_driver_ops_s g_notertt_ops =
{
  notertt_add,
};

struct notertt_s g_notertt =
{
  {
#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER
    "rtt",
    {
      {
        CONFIG_DRIVERS_NOTERTT_FILTER_DEFAULT_MODE,
#  ifdef CONFIG_SMP
        CONFIG_DRIVERS_NOTERTT_CPUSET
#  endif
      },

#  ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
      {
        CONFIG_DRIVERS_NOTE_DEFAULT_LEVEL,
      },
#  endif
    },
#endif
    &g_notertt_ops
  }
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: notertt_add
 *
 * Description:
 *   Put the variable length note to rttoutstream
 *
 * Input Parameters:
 *   buf    - The note buffer
 *   notelen - The buffer length
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void notertt_add(FAR struct note_driver_s *drv,
                        FAR const void *buf, size_t notelen,
                        bool noswitches)
{
  FAR struct notertt_s *note = (FAR struct notertt_s *)drv;

  lib_stream_puts(&note->stream, buf, notelen);
}

/****************************************************************************
 * Name: notertt_register
 *
 * Description:
 *   Register a serial driver using note_driver_register
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on succress. A negated errno value is returned on a failure.
 *
 ****************************************************************************/

int notertt_register(void)
{
  lib_rttoutstream_open(&g_notertt.stream,
                        CONFIG_DRIVERS_NOTERTT_CHANNEL,
                        CONFIG_DRIVERS_NOTERTT_BUFFER_SIZE_UP);
  return note_driver_register(&g_notertt.driver);
}
