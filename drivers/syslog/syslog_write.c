/****************************************************************************
 * drivers/syslog/syslog_write.c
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

#include <sys/types.h>
#include <assert.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/syslog/syslog.h>

#include "syslog.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_SYSLOG_STATS
#  define syslog_channel_account(channel, buflen, nwritten)
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_channel_account
 *
 * Description:
 *   Account one write to a channel on the current CPU, following the same
 *   return contract as the note drivers: nwritten <= 0 drops the whole
 *   buffer, a short write drops the remainder.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG_STATS
static void syslog_channel_account(FAR syslog_channel_t *channel,
                                   size_t buflen, ssize_t nwritten)
{
  int cpu = this_cpu();

  if (nwritten <= 0)
    {
      atomic_add_relaxed(&channel->sc_drop_bytes[cpu], buflen);
    }
  else
    {
      atomic_add_relaxed(&channel->sc_bytes[cpu], nwritten);
      if ((size_t)nwritten < buflen)
        {
          atomic_add_relaxed(&channel->sc_drop_bytes[cpu],
                             buflen - nwritten);
        }
    }
}
#endif

/****************************************************************************
 * Name: syslog_safe_to_block
 *
 * Description:
 *   Check if it is safe to block for write. If not, the write  defaults to a
 *   non-blocking method.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   true if it is safe to block; false otherwise.
 *
 ****************************************************************************/

static bool syslog_safe_to_block(void)
{
#ifdef CONFIG_ENABLE_ALL_SIGNALS
  FAR const struct tcb_s *rtcb;
#endif

  /* It's not safe to block in interrupts, when executing the idle loop, or
   * while a context switch is pending.  In the last case nxsched_self() (and
   * therefore gettid()) already reports the incoming task, so taking a
   * mutex would check its owner against the wrong task; the critical
   * section monitor logs from the scheduler switch hooks, which makes that
   * a reachable path.
   */

  if (up_interrupt_context() || sched_idletask() || sched_switch_pending())
    {
      return false;
    }

  /* It's not safe to block if a signal is being delivered */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  rtcb = nxsched_self();
  if (rtcb->sigdeliver != NULL)
    {
      return false;
    }
#endif

  return true;
}

/****************************************************************************
 * Name: syslog_write_internal
 ****************************************************************************/

static ssize_t syslog_write_internal(int priority, FAR const char *buffer,
                                     size_t buflen)
{
  bool force = !syslog_safe_to_block();

#ifdef CONFIG_SYSLOG_INTBUFFER
  if (force)
    {
      syslog_add_intbuffer(buffer, buflen);
      return buflen;
    }
  else
    {
      /* Flush any characters that may have been added to the interrupt
       * buffer.
       */

      syslog_flush_intbuffer(false);
    }
#endif

  return syslog_write_foreach(priority, buffer, buflen, force);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_write_foreach
 *
 * Description:
 *   This provides a default write method for syslog devices that do not
 *   support multiple byte writes  This functions simply loops, outputting
 *   one character at a time.
 *
 * Input Parameters:
 *   priority - The priority of the message, or SYSLOG_PRIORITY_NONE
 *   buffer   - The buffer containing the data to be output
 *   buflen   - The number of bytes in the buffer
 *   force    - Use the force() method of the channel vs. the putc() method
 *
 * Returned Value:
 *   On success, the number of characters written is returned.  A negated
 *   errno value is returned on any failure.
 *
 ****************************************************************************/

ssize_t syslog_write_foreach(int priority, FAR const char *buffer,
                             size_t buflen, bool force)
{
  syslog_write_t write;
  syslog_putc_t  putc;
  ssize_t nwritten = 0;
  ssize_t nwritten_max = -EIO;
  ssize_t ret;
  int i;

  for (i = 0; i < CONFIG_SYSLOG_MAX_CHANNELS; i++)
    {
      FAR syslog_channel_t *channel = g_syslog_channel[i];

      if (channel == NULL)
        {
          break;
        }

#ifdef CONFIG_SYSLOG_IOCTL
      if (channel->sc_state & SYSLOG_CHANNEL_DISABLE)
        {
          continue;
        }
#endif

#ifdef CONFIG_SYSLOG_DROPMASK
      /* A channel that drops this priority takes the whole message */

      if (priority != SYSLOG_PRIORITY_NONE &&
          (channel->sc_dropmask & LOG_MASK(LOG_PRI(priority))) != 0)
        {
          nwritten_max = buflen;
          continue;
        }
#endif

      write = !force ? channel->sc_ops->sc_write :
                       channel->sc_ops->sc_write_force;
      if (write != NULL)
        {
          nwritten = 0;

#ifdef CONFIG_SYSLOG_CRLF
          if (!(channel->sc_state & SYSLOG_CHANNEL_DISABLE_CRLF))
            {
              size_t head;

              for (head = 0; head < buflen; head++)
                {
                  if (buffer[head] != '\n')
                    {
                      continue;
                    }

                  if (head > nwritten)
                    {
                      ret = write(channel, buffer + nwritten,
                                  head - nwritten);
                      if (ret <= 0)
                        {
                          continue;
                        }
                    }

                  /* On failure leave the '\n' to the tail write: rewinding
                   * would duplicate the bytes already written.
                   */

                  ret = write(channel, "\r\n", 2);
                  nwritten = ret > 0 ? head + 1 : head;
                }
            }
#endif

          if (nwritten < buflen)
            {
              ret = write(channel, buffer + nwritten, buflen - nwritten);
              if (ret <= 0)
                {
                  syslog_channel_account(channel, buflen, nwritten);
                  continue;
                }

              nwritten += ret;
            }
        }
      else
        {
          putc = !force ? channel->sc_ops->sc_putc :
                          channel->sc_ops->sc_force;
          if (putc == NULL)
            {
              continue;
            }

#ifdef CONFIG_SYSLOG_CRLF
          if (channel->sc_state & SYSLOG_CHANNEL_DISABLE_CRLF)
#endif
            {
              for (nwritten = 0; nwritten < buflen; nwritten++)
                {
                  putc(channel, buffer[nwritten]);
                }
            }
#ifdef CONFIG_SYSLOG_CRLF
          else
            {
              for (nwritten = 0; nwritten < buflen; nwritten++)
                {
                  if (buffer[nwritten] == '\n')
                    {
                      /* Add CR */

                      putc(channel, '\r');
                    }

                  putc(channel, buffer[nwritten]);
                }
            }
#endif
        }

      syslog_channel_account(channel, buflen, nwritten);

      /* Instead of returning the number of bytes
       * written to the last channel, returns the maximum
       * number of bytes written to any existing channel.
       */

      if (nwritten > nwritten_max)
        {
          nwritten_max = nwritten;
        }
    }

  return nwritten_max;
}

/****************************************************************************
 * Name: syslog_write
 *
 * Description:
 *   This is the low-level, multiple character, system logging interface.
 *
 * Input Parameters:
 *   buffer - The buffer containing the data to be output
 *   buflen - The number of bytes in the buffer
 *
 * Returned Value:
 *   On success, the number of characters written is returned.  A negated
 *   errno value is returned on any failure.
 *
 ****************************************************************************/

ssize_t syslog_write(FAR const char *buffer, size_t buflen)
{
  return syslog_write_internal(SYSLOG_PRIORITY_NONE, buffer, buflen);
}

#ifdef CONFIG_SYSLOG_DROPMASK
/****************************************************************************
 * Name: syslog_write_priority
 *
 * Description:
 *   This is syslog_write() for the text of a message with a priority.  A
 *   channel does not write the text if its sc_dropmask has the bit of the
 *   priority.
 *
 * Input Parameters:
 *   priority - The priority of the message, or SYSLOG_PRIORITY_NONE
 *   buffer   - The buffer containing the data to be output
 *   buflen   - The number of bytes in the buffer
 *
 * Returned Value:
 *   On success, the number of characters written is returned.  A negated
 *   errno value is returned on any failure.
 *
 ****************************************************************************/

ssize_t syslog_write_priority(int priority, FAR const char *buffer,
                              size_t buflen)
{
  return syslog_write_internal(priority, buffer, buflen);
}
#endif
