/****************************************************************************
 * drivers/syslog/syslog_intbuffer.c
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

#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include <string.h>

#include <nuttx/syslog/syslog.h>
#include <nuttx/spinlock.h>

#include "syslog.h"

#ifdef CONFIG_SYSLOG_INTBUFFER

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if CONFIG_SYSLOG_INTBUFSIZE > 65535
#  undef  CONFIG_SYSLOG_INTBUFSIZE
#  define CONFIG_SYSLOG_INTBUFSIZE 65535
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure encapsulates the interrupt buffer state.  The buffer is
 * linear (not circular) so that its contents are always contiguous and can
 * be handed to the channels with a single write.
 */

struct syslog_intbuffer_s
{
  spinlock_t splock;
  bool       reading;  /* A flush is outputting buffer[0..used) */
  size_t     used;     /* Number of valid bytes in buffer */
  char       buffer[CONFIG_SYSLOG_INTBUFSIZE];
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static
DEFINE_PER_CPU_BMP(struct syslog_intbuffer_s, g_syslog_intbuffer) =
{
  .splock = SP_UNLOCKED,
};
#define g_syslog_intbuffer this_cpu_var_bmp(g_syslog_intbuffer)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_flush_internal
 *
 * Description:
 *   Output the data in the interrupt buffer to the SYSLOG channels.  The
 *   data of one call is written with a single write, so a message that was
 *   stored whole is not split by output from other tasks, provided that the
 *   channel supports sc_write() and CRLF conversion is not used.  Data that
 *   an interrupt appends while the call writes is written by the same call,
 *   before the message of the task that started the flush.
 *
 * Input Parameters:
 *   force   - Use the force() method of the channel vs. the putc() method.
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Interrupts may or may not be disabled.
 *
 ****************************************************************************/

static void syslog_flush_internal(bool force)
{
  FAR struct syslog_intbuffer_s *ibuf = &g_syslog_intbuffer;
  irqstate_t flags;
  size_t used;
  size_t total = 0;

  /* This logic is performed with the scheduler disabled to protect from
   * concurrent modification by other tasks.
   */

  flags = spin_lock_irqsave_notrace(&ibuf->splock);
  if (!ibuf->reading && ibuf->used)
    {
      ibuf->reading = true;

      /* Keep writing what arrived while the previous part was written, so
       * a message logged by an interrupt during the flush is not left
       * behind.  Stop after one buffer worth, as the old loop did, so an
       * interrupt that keeps logging cannot hold the flush here.
       */

      while (ibuf->used > 0 && total < CONFIG_SYSLOG_INTBUFSIZE)
        {
          used = ibuf->used;
          spin_unlock_irqrestore_notrace(&ibuf->splock, flags);

          syslog_write_foreach(SYSLOG_PRIORITY_NONE, ibuf->buffer,
                               used, force);

          flags = spin_lock_irqsave_notrace(&ibuf->splock);
          ibuf->used -= used;
          memmove(ibuf->buffer, ibuf->buffer + used, ibuf->used);
          total += used;
        }

      ibuf->reading = false;
    }

  spin_unlock_irqrestore_notrace(&ibuf->splock, flags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_add_intbuffer
 *
 * Description:
 *   Add a message to the interrupt buffer.  A message is always stored or
 *   output whole.  If it does not fit, the buffered data is output first
 *   and then the message is output directly with the force() method.
 *
 * Input Parameters:
 *   buffer - The message to add
 *   buflen - The length of the message
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   - Called either from (1) interrupt handling logic with interrupts
 *     disabled or from an IDLE thread with interrupts enabled.
 *   - Requires caution because there may be an interrupted execution of
 *     syslog_flush_intbuffer():  Only data after 'used' may be appended.
 *
 ****************************************************************************/

void syslog_add_intbuffer(FAR const char *buffer, size_t buflen)
{
  FAR struct syslog_intbuffer_s *ibuf = &g_syslog_intbuffer;
  irqstate_t flags;

  /* Disable concurrent modification from interrupt handling logic */

  flags = spin_lock_irqsave_notrace(&ibuf->splock);

  if (CONFIG_SYSLOG_INTBUFSIZE - ibuf->used >= buflen)
    {
      memcpy(ibuf->buffer + ibuf->used, buffer, buflen);
      ibuf->used += buflen;
      spin_unlock_irqrestore_notrace(&ibuf->splock, flags);
    }
  else
    {
      spin_unlock_irqrestore_notrace(&ibuf->splock, flags);
      syslog_flush_internal(true);
      syslog_write_foreach(SYSLOG_PRIORITY_NONE, buffer, buflen, true);
    }
}

/****************************************************************************
 * Name: syslog_flush_intbuffer
 *
 * Description:
 *   Flush any characters that may have been added to the interrupt buffer
 *   to the SYSLOG device.
 *
 * Input Parameters:
 *   force   - Use the force() method of the channel vs. the putc() method.
 *
 * Returned Value:
 *   On success, the character is echoed back to the caller.  A negated
 *   errno value is returned on any failure.
 *
 * Assumptions:
 *   Interrupts may or may not be disabled.
 *
 ****************************************************************************/

void syslog_flush_intbuffer(bool force)
{
  syslog_flush_internal(force);
}

#endif /* CONFIG_SYSLOG_INTBUFFER */
