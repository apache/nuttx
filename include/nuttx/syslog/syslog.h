/****************************************************************************
 * include/nuttx/syslog/syslog.h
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

#ifndef __INCLUDE_NUTTX_SYSLOG_SYSLOG_H
#define __INCLUDE_NUTTX_SYSLOG_SYSLOG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/atomic.h>
#include <nuttx/compiler.h>
#include <nuttx/streams.h>
#include <nuttx/tag.h>

#include <stdint.h>
#include <stdbool.h>
#include <sys/types.h>
#include <stdbool.h>
#include <stdarg.h>
#include <syslog.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* CONFIG_SYSLOG_INTBUFFER - Enables an interrupt buffer that will be used
 *   to serialize debug output from interrupt handlers.
 * CONFIG_SYSLOG_INTBUFSIZE - The size of the interrupt buffer in bytes.
 * CONFIG_SYSLOG_CHAR_DEVPATH - The full path to the character SYSLOG device
 *
 * In addition, some SYSLOG device must also be enabled that will provide
 * the syslog output channel.  As of this writing, there are two SYSLOG
 * devices available:
 *
 *   1. A RAM SYSLOGing device that will log data into a circular buffer
 *      that can be dumped using the NSH dmesg command.  This device is
 *      described in the include/nuttx/syslog/ramlog.h header file.
 *
 *   2. And a generic character device that may be used as the SYSLOG.  The
 *      generic device interfaces are described in this file.  A disadvantage
 *      of using the generic character device for the SYSLOG is that it
 *      cannot handle debug output generated from interrupt level handlers.
 *
 * CONFIG_SYSLOG_CHAR - Enable the generic character device for the SYSLOG.
 *   The full path to the SYSLOG device is provided by
 *   A valid character device must exist at this path.  It will by opened
 *   by logic in syslog_initialize() based on the current configuration.
 *
 *   NOTE:  No more than one SYSLOG device should be configured.
 */

#if defined(CONFIG_SYSLOG_CHAR) && !defined(CONFIG_SYSLOG_CHAR_DEVPATH)
#  define CONFIG_SYSLOG_CHAR_DEVPATH "/dev/ttyS1"
#endif

#ifdef CONFIG_SYSLOG_INTBUFFER
#  ifndef CONFIG_SYSLOG_INTBUFSIZE
#    define CONFIG_SYSLOG_INTBUFSIZE 512
#  endif
#  if CONFIG_SYSLOG_INTBUFSIZE > 65535
#    undef  CONFIG_SYSLOG_INTBUFSIZE
#    define CONFIG_SYSLOG_INTBUFSIZE 65535
#  endif
#endif

/* Get a list of syslog channels */

#define SYSLOGIOC_GETCHANNELS _SYSLOGIOCR(0x0001, struct syslog_channel_info_s)

/* Set syslog channel filter */

#define SYSLOGIOC_SETFILTER _SYSLOGIOCW(0x0002, struct syslog_channel_info_s)

/* Set/Get syslog ratelimit */

#define SYSLOGIOC_SETRATELIMIT _SYSLOGIOCW(0x0003, struct syslog_ratelimit_s)
#define SYSLOGIOC_GETRATELIMIT _SYSLOGIOCR(0x0004, struct syslog_ratelimit_s)
#define SYSLOGIOC_CLEAR        _SYSLOGIOC(0x0005)
#define SYSLOGIOC_SETPRESERVE  _SYSLOGIOC(0x0006)

/* Persist read position across reboot (advances cons_tail) */

#define SYSLOGIOC_COMMIT       _SYSLOGIOC(0x0006)

/* Get per-CPU statistics of a syslog channel through the syslog character
 * device (/dev/log).  The caller fills in sc_name, the driver fills in the
 * counters, or returns -ENOENT if no registered channel has that name.
 * Requires CONFIG_SYSLOG_STATS.
 * Argument: FAR struct syslog_channel_stats_s *
 */

#ifdef CONFIG_SYSLOG_STATS
#  define SYSLOGIOC_GETSTATS \
     _SYSLOGIOCWR(0x0007, struct syslog_channel_stats_s)
#endif

#define SYSLOG_CHANNEL_NAME_LEN       32

#define SYSLOG_CHANNEL_DISABLE        0x01
#define SYSLOG_CHANNEL_DISABLE_CRLF   0x02

/* The priority of output that does not come from syslog() (a raw write):
 * every channel takes it.
 */

#define SYSLOG_PRIORITY_NONE          (-1)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Forward declaration */

#if defined(CONFIG_SYSLOG_IOCTL) || defined(CONFIG_SYSLOG_CONSOLE) || \
    defined(CONFIG_SYSLOG_CHAR) || defined(CONFIG_SYSLOG_FILE)
typedef struct syslog_channel_s syslog_channel_t;
#else
typedef const struct syslog_channel_s syslog_channel_t;
#endif

/* SYSLOG I/O redirection methods */

typedef CODE ssize_t (*syslog_write_t)(FAR syslog_channel_t *channel,
                                       FAR const char *buf, size_t buflen);
typedef CODE int (*syslog_putc_t)(FAR syslog_channel_t *channel,
                                  int ch);
typedef CODE int (*syslog_flush_t)(FAR syslog_channel_t *channel);
typedef CODE void (*syslog_close_t)(FAR syslog_channel_t *channel);

/* SYSLOG device operations */

struct syslog_channel_ops_s
{
  syslog_putc_t  sc_putc;         /* Normal buffered output */
  syslog_putc_t  sc_force;        /* Low-level output for interrupt handlers */
  syslog_flush_t sc_flush;        /* Flush buffered output (on crash) */
  syslog_write_t sc_write;        /* Write multiple bytes */
  syslog_write_t sc_write_force;  /* Write multiple bytes for interrupt handlers */
  syslog_close_t sc_close;        /* Channel close callback */
};

struct syslog_ratelimit_s
{
  unsigned int interval; /* The interval in seconds */
  unsigned int burst;    /* The max allowed note number during interval */
};

struct syslog_channel_info_s
{
  char sc_name[SYSLOG_CHANNEL_NAME_LEN];
  bool sc_disable;
};

/* Used by SYSLOGIOC_GETSTATS.  Plain uint32_t so that _Atomic never
 * crosses the kernel/user boundary.  Counters wrap at 2^32; use unsigned
 * subtraction for deltas.  bytes[i]/drop_bytes[i] are the bytes the
 * channel accepted/rejected on CPU i, judged by its write return value.
 * Data the channel discards while reporting success (e.g. RAMLOG rate
 * limiting) counts as accepted.
 */

#ifdef CONFIG_SYSLOG_STATS
struct syslog_channel_stats_s
{
  char     sc_name[SYSLOG_CHANNEL_NAME_LEN]; /* In: channel name */
  uint32_t bytes[CONFIG_NCPUS];              /* Out: bytes accepted */
  uint32_t drop_bytes[CONFIG_NCPUS];         /* Out: bytes dropped */
};
#endif

/* This structure provides the interface to a SYSLOG channel */

struct syslog_channel_s
{
  /* Channel operations */

  FAR const struct syslog_channel_ops_s *sc_ops;

  /* Implementation specific logic may follow */

#ifdef CONFIG_SYSLOG_IOCTL
  /* Syslog channel name */

  char sc_name[SYSLOG_CHANNEL_NAME_LEN];
#endif
  /* Syslog channel state:
   * bit0: the channel is disabled
   * bit1: the channel disable CRLF conversion
   */

#if defined(CONFIG_SYSLOG_IOCTL) || defined(CONFIG_SYSLOG_CRLF)
  uint8_t sc_state;
#endif

#ifdef CONFIG_SYSLOG_DROPMASK
  /* The message priorities that the channel does not write: an OR of
   * LOG_MASK() values.  Zero (the value of a channel that does not set it)
   * means that the channel writes the messages of all priorities.
   */

  uint8_t sc_dropmask;
#endif
#ifdef CONFIG_SYSLOG_STATS
  /* Per-CPU bytes accepted/dropped by the channel, indexed by this_cpu(),
   * see struct syslog_channel_stats_s.  Kept last so that existing
   * positional initializers of this structure are not affected.
   */

  atomic_t sc_bytes[CONFIG_NCPUS];
  atomic_t sc_drop_bytes[CONFIG_NCPUS];
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef CONFIG_SYSLOG_PER_TAG_MASK
extern uint8_t g_syslog_mask[NXTAG_KERNEL_MAX];
#else
extern uint8_t g_syslog_mask;
#endif

/****************************************************************************
 * Name: syslog_is_enabled
 *
 * Description:
 *   Check if a syslog message at given priority should be printed.
 *
 ****************************************************************************/

static inline_function bool syslog_is_enabled(int priority)
{
#ifdef CONFIG_SYSLOG_PER_TAG_MASK
  uint8_t tag = LOG_GETTAG(priority);
  uint8_t level = LOG_GETPRI(priority);

  if (tag >= NXTAG_KERNEL_MAX)
    {
      tag = NXTAG_GLOBAL;
    }

  return (g_syslog_mask[NXTAG_GLOBAL] & LOG_MASK(level)) != 0 &&
         (g_syslog_mask[tag] & LOG_MASK(level)) != 0;
#else
  return (g_syslog_mask & LOG_MASK(priority)) != 0;
#endif
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_channel_register
 *
 * Description:
 *   Configure the SYSLOGging function to use the provided channel to
 *   generate SYSLOG output.
 *
 * Input Parameters:
 *   channel - Provides the interface to the channel to be used.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned
 *   on any failure.
 *
 ****************************************************************************/

int syslog_channel_register(FAR syslog_channel_t *channel);

/****************************************************************************
 * Name: syslog_channel_unregister
 *
 * Description:
 *   Removes an already configured SYSLOG channel from the list of used
 *   channels.
 *
 * Input Parameters:
 *   channel - Provides the interface to the channel to be removed.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned
 *   on any failure.
 *
 ****************************************************************************/

int syslog_channel_unregister(FAR syslog_channel_t *channel);

/****************************************************************************
 * Name: syslog_initialize
 *
 * Description:
 *   One power up, the SYSLOG facility is non-existent or limited to very
 *   low-level output.  This function is called later in the initialization
 *   sequence after full driver support has been initialized.  It installs
 *   the configured SYSLOG drivers and enables full SYSLOGing capability.
 *
 *   This function performs these basic operations:
 *
 *   - Initialize the SYSLOG device
 *   - Call syslog_channel_register() to begin using that device.
 *
 *   If CONFIG_ARCH_SYSLOG is selected, then the architecture-specifica
 *   logic will provide its own SYSLOG device initialize which must include
 *   as a minimum a call to syslog_channel_register() to use the device.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   any failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG
int syslog_initialize(void);
#else
#  define syslog_initialize()
#endif

/****************************************************************************
 * Name: syslog_file_channel
 *
 * Description:
 *   Configure to use a file in a mounted file system at 'devpath' as the
 *   SYSLOG channel.
 *
 *   This tiny function is simply a wrapper around syslog_dev_initialize()
 *   and syslog_channel_register().  It calls syslog_dev_initialize() to
 *   configure the character file at 'devpath then calls
 *   syslog_channel_register() to use that device as the SYSLOG output
 *   channel.
 *
 *   File SYSLOG channels differ from other SYSLOG channels in that they
 *   cannot be established until after fully booting and mounting the target
 *   file system.  This function would need to be called from board-specific
 *   bring-up logic AFTER mounting the file system containing 'devpath'.
 *
 *   SYSLOG data generated prior to calling syslog_file_channel will, of
 *   course, not be included in the file.
 *
 *   NOTE interrupt level SYSLOG output will be lost in this case unless
 *   the interrupt buffer is used.
 *
 * Input Parameters:
 *   devpath - The full path to the file to be used for SYSLOG output.
 *     This may be an existing file or not.  If the file exists,
 *     syslog_file_channel() will append new SYSLOG data to the end of the
 *     file.  If it does not, then syslog_file_channel() will create the
 *     file.
 *
 * Returned Value:
 *   A pointer to the new SYSLOG channel; NULL is returned on any failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG_FILE
FAR syslog_channel_t *syslog_file_channel(FAR const char *devpath);
#endif

/****************************************************************************
 * Name: syslog_stream_channel
 *
 * Description:
 *   Initialize to use the device stream as the SYSLOG sink.
 *
 *   On power up, the SYSLOG facility is non-existent or limited to very
 *   low-level output.  This function may be called later in the
 *   initialization sequence after full driver support has been initialized.
 *   (via syslog_initialize())  It installs the configured SYSLOG drivers
 *   and enables full SYSLOGing capability.
 *
 * Input Parameters:
 *   stream - The stream device to be used.
 *
 * Returned Value:
 *   Returns a newly created SYSLOG channel, or NULL in case of any failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG_STREAM
FAR syslog_channel_t *
syslog_stream_channel(FAR struct lib_outstream_s *stream);
#endif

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

ssize_t syslog_write(FAR const char *buffer, size_t buflen);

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
 *   priority - The priority of the message (LOG_EMERG to LOG_DEBUG), or
 *              SYSLOG_PRIORITY_NONE: all channels write the text.
 *   buffer   - The buffer containing the data to be output
 *   buflen   - The number of bytes in the buffer
 *
 * Returned Value:
 *   On success, the number of characters written is returned.  A negated
 *   errno value is returned on any failure.
 *
 ****************************************************************************/

ssize_t syslog_write_priority(int priority, FAR const char *buffer,
                              size_t buflen);
#endif

/****************************************************************************
 * Name: syslog_flush
 *
 * Description:
 *   This is called by system crash-handling logic.  It must flush any
 *   buffered data to the SYSLOG device.
 *
 *   Interrupts are disabled at the time of the crash and this logic must
 *   perform the flush using low-level, non-interrupt driven logic.
 *
 *   REVISIT:  There is an implementation problem in that if a character
 *   driver is the underlying device, then there is no mechanism to flush
 *   the data buffered in the driver with interrupts disabled.
 *
 *   Currently, this function on (a) dumps the interrupt buffer (if the
 *   SYSLOG interrupt buffer is enabled), and (b) only the SYSLOG interface
 *   supports supports the 'sc_force()' method.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK)is returned on  success.  A negated errno value is returned
 *   on any failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG
int syslog_flush(void);
#else
#  define syslog_flush()
#endif

/****************************************************************************
 * Name: syslog_flush_intbuffer
 *
 * Description:
 *   Output the data in the interrupt buffer to the SYSLOG channels.
 *
 *   If another flush is already in progress, the call returns without
 *   doing anything and the data is left to that flush.
 *
 * Input Parameters:
 *   force - false: output with the write() method of the channels, which
 *           takes the channel lock.  The caller must be in a context that
 *           may block (not in an interrupt handler or the IDLE task).
 *           true: output with the force() method of the channels, which
 *           does not block and does not take the channel lock.  Use it
 *           from interrupt handlers and crash handling logic.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG_INTBUFFER
void syslog_flush_intbuffer(bool force);
#else
#  define syslog_flush_intbuffer(force)
#endif

/****************************************************************************
 * Name: nx_vsyslog
 *
 * Description:
 *   nx_vsyslog() handles the system logging system calls. It is functionally
 *   equivalent to vsyslog() except that (1) the per-process priority
 *   filtering has already been performed and the va_list parameter is
 *   passed by reference.  That is because the va_list is a structure in
 *   some compilers and passing of structures in the NuttX sycalls does
 *   not work.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG
int nx_vsyslog(int priority, FAR const IPTR char *fmt, FAR va_list *ap);

int early_vsyslog(FAR const IPTR char *fmt, FAR va_list *ap);

/****************************************************************************
 * Name: early_syslog
 *
 * Description:
 *   Provides a minimal SYSLOG output facility that can be used during the
 *   very early boot phase or when the system is in a down state, before the
 *   full SYSLOG subsystem or scheduler becomes available.
 *
 *   This function supports basic formatted output similar to printf(), and
 *   sends the resulting characters directly to the low-level output device
 *   using up_putc().  It is primarily intended for debugging or diagnostic
 *   messages in contexts where interrupts may be disabled and locking is
 *   not yet functional.
 *
 *   The function automatically appends a newline character ('\n') if the
 *   formatted message does not already end with one, to keep log output
 *   properly aligned in serial consoles or early boot traces.
 *
 * Input Parameters:
 *   fmt - A printf-style format string.
 *   ... - Variable arguments corresponding to the format specifiers.
 *
 * Returned Value:
 *   Returns the total number of characters output, including any newline
 *   character appended automatically.
 *
 * Notes:
 *   - This function performs no buffering or synchronization.
 *     It directly outputs each character through up_putc(), which should
 *     be safe for use before full system initialization or during panic.
 *   - The internal output stream (early_syslograwstream_s) is simplified
 *     and only supports character and string operations.
 *   - Once the SYSLOG subsystem is initialized, standard syslog_xxx()
 *     interfaces should be used instead.
 *
 ****************************************************************************/

void early_syslog(FAR const char *fmt, ...);

#endif

/****************************************************************************
 * Name: nx_setlogmask
 *
 * Description:
 *   Set the system wide syslog mask, which new task groups start with, and
 *   the setlogmask() mask of every existing task group.  Unlike
 *   setlogmask(), a mask of zero is applied: LOG_NONE disables all output.
 *
 * Input Parameters:
 *   mask - The new mask
 *
 * Returned Value:
 *   The previous system wide mask.
 *
 ****************************************************************************/

int nx_setlogmask(int mask);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __INCLUDE_NUTTX_SYSLOG_SYSLOG_H */
