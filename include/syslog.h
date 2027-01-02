/****************************************************************************
 * include/syslog.h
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

#ifndef __INCLUDE_SYSLOG_H
#define __INCLUDE_SYSLOG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <nuttx/tag.h>

#ifdef CONFIG_SYSLOG_TO_SCHED_NOTE
#include <nuttx/sched_note.h>
#endif

#include <stdint.h>
#include <stdarg.h>

#include <nuttx/ratelimit.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The option argument to openlog() is an OR of any of these:
 *
 *   LOG_CONS     - Write directly to system console if there is an error
 *                  while sending to system logger.
 *   LOG_NDELAY   - Open the connection immediately (normally, the connection
 *                  is opened when the first message is logged).
 *   LOG_NOWAIT   - Don't wait for child processes that may have been created
 *                  while logging the message.
 *   LOG_ODELAY   - The converse of LOG_NDELAY; opening of the connection is
 *                  delayed until syslog() is called. (This is the default,
 *                  and need not be specified.)
 *   LOG_PERROR   - (Not in POSIX.1-2001 or POSIX.1-2008.) Print to stderr
 *                  as well (Linux).
 *   LOG_PID      - Include PID with each message.
 */

#define LOG_PID         0x01    /* log the pid with each message */
#define LOG_CONS        0x02    /* log on the console if errors in sending */
#define LOG_ODELAY      0x04    /* delay open until first syslog() (default) */
#define LOG_NDELAY      0x08    /* don't delay open */
#define LOG_NOWAIT      0x10    /* don't wait for console forks: DEPRECATED */
#define LOG_PERROR      0x20    /* log to stderr as well */

/* The facility argument is used to specify what type of program is logging
 * the message. This lets the configuration file specify that messages from
 * different facilities will be handled differently.
 *
 *   LOG_AUTH     - Security/authorization messages
 *   LOG_AUTHPRIV - Security/authorization messages (private)
 *   LOG_CRON     - Clock daemon (cron and at)
 *   LOG_DAEMON   - System daemons without separate facility value
 *   LOG_FTP      - FTP daemon
 *   LOG_KERN     - Kernel messages (these can't be generated from user
 *                  processes)
 *   LOG_LOCAL0 through LOG_LOCAL7 - Reserved for local use
 *   LOG_LPR      - Line printer subsystem
 *   LOG_MAIL     - Mail subsystem
 *   LOG_NEWS     - USENET news subsystem
 *   LOG_SYSLOG   - Messages generated internally by syslogd(8)
 *   LOG_USER     - Generic user-level messages (default)
 *   LOG_UUCP     - UUCP subsystem
 */

#define LOG_KERN      (0 << 3)
#define LOG_USER      (1 << 3)
#define LOG_MAIL      (2 << 3)
#define LOG_DAEMON    (3 << 3)
#define LOG_AUTH      (4 << 3)
#define LOG_SYSLOG    (5 << 3)
#define LOG_LPR       (6 << 3)
#define LOG_NEWS      (7 << 3)
#define LOG_UUCP      (8 << 3)
#define LOG_CRON      (9 << 3)
#define LOG_AUTHPRIV  (10 << 3)
#define LOG_FTP       (11 << 3)
#define LOG_LOCAL0    (16 << 3)
#define LOG_LOCAL1    (17 << 3)
#define LOG_LOCAL2    (18 << 3)
#define LOG_LOCAL3    (19 << 3)
#define LOG_LOCAL4    (20 << 3)
#define LOG_LOCAL5    (21 << 3)
#define LOG_LOCAL6    (22 << 3)
#define LOG_LOCAL7    (23 << 3)

/* This determines the importance of the message. The levels are, in order
 * of decreasing importance:
 */

#define LOG_EMERG     0  /* System is unusable */
#define LOG_ALERT     1  /* Action must be taken immediately */
#define LOG_CRIT      2  /* Critical conditions */
#define LOG_ERR       3  /* Error conditions */
#define LOG_WARNING   4  /* Warning conditions */
#define LOG_NOTICE    5  /* Normal, but significant, condition */
#define LOG_INFO      6  /* Informational message */
#define LOG_DEBUG     7  /* Debug-level message */

/* Tag encoding in priority.
 * The tag is packed into the upper bits of the priority argument
 * so that existing syslog()/vsyslog() signatures can carry tag info
 * without adding new API functions.
 *
 *   bits [7:0]  - standard syslog priority (LOG_ERR, LOG_INFO, ...)
 *   bits [15:8] - tag (NXTAG_* from <nuttx/tag.h>)
 */

#define LOG_TAG_SHIFT 8
#define LOG_PRI_MASK  0x00ff
#define LOG_TAGPRI(t, p) (((int)(t) << LOG_TAG_SHIFT) | (p))
#define LOG_GETTAG(p)    (((p) >> LOG_TAG_SHIFT) & 0xff)
#define LOG_GETPRI(p)    ((p) & LOG_PRI_MASK)

/* Used with setlogmask() */

#define LOG_MASK(p)   (1 << (LOG_GETPRI(p)))
#define LOG_UPTO(p)   ((1 << ((LOG_GETPRI(p))+1)) - 1)
#define LOG_ALL       0xff
#define LOG_NONE      0

#define LOG_PRIMASK            0x07               /* mask to extract priority part (internal) */
#define LOG_PRI(p)            ((p) & LOG_PRIMASK) /* extract priority */
#define LOG_MAKEPRI(fac, pri) ((fac) | (pri))

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: openlog
 *
 * Description:
 *   The openlog() function sets process attributes that affect subsequent
 *   calls to syslog(). The ident argument is a string that is prepended to
 *   every message. The logopt argument indicates logging options. Values
 *   for logopt are constructed by a bitwise-inclusive OR of zero or more of
 *   the following:
 *
 *     LOG_PID - Log the process ID with each message. This is useful for
 *       identifying specific processes.
 *
 *     LOG_CONS - Write messages to the system console if they cannot be
 *       sent to the logging facility. The syslog() function ensures that
 *       the process does not acquire the console as a controlling terminal
 *       in the process of writing the message.
 *
 *     LOG_NDELAY - Open the connection to the logging facility immediately.
 *       Normally the open is delayed until the first message is logged.
 *       This is useful for programs that need to manage the order in which
 *       file descriptors are allocated.
 *
 *     LOG_ODELAY - Delay open until syslog() is called.
 *
 *     LOG_NOWAIT - Do not wait for child processes that may have been
 *       created during the course of logging the message. This option
 *       should be used by processes that enable notification of child
 *       termination using SIGCHLD, since syslog() may otherwise block
 *       waiting for a child whose exit status has already been collected.
 *
 *   The facility argument encodes a default facility to be assigned to all
 *   messages that do not have an explicit facility already encoded. The
 *   initial default facility is LOG_USER.
 *
 *   It is not necessary to call openlog() prior to calling syslog().
 *
 *   With CONFIG_SYSLOG_OPENLOG, NuttX puts the ident (up to 31
 *   characters) and, with LOG_PID, the process ID before each message, and
 *   writes the messages to stderr too with LOG_PERROR.  It does not use
 *   the other options or the facility.  Without it, openlog() does nothing.
 *
 ****************************************************************************/

void openlog(FAR const char *ident, int option, int facility);

/****************************************************************************
 * Name: closelog
 *
 * Description:
 *   The openlog() and syslog() functions may allocate a file descriptor.
 *   The closelog() function will close any open file descriptors allocated
 *   by previous calls to openlog() or syslog().
 *
 *   NuttX has no such descriptor.  The settings of openlog() stay.
 *
 ****************************************************************************/

void closelog(void);

/****************************************************************************
 * Name: syslog and vsyslog
 *
 * Description:
 *   syslog() generates a log message. The priority argument is formed by
 *   ORing the facility and the level values (see include/syslog.h). The
 *   remaining arguments are a format, as in printf and any arguments to the
 *   format.
 *
 *   The NuttX implementation does not support any special formatting
 *   characters beyond those supported by printf.
 *
 *   The function vsyslog() performs the same task as syslog() with the
 *   difference that it takes a set of arguments which have been obtained
 *   using the stdarg variable argument list macros.
 *
 ****************************************************************************/

void syslog(int priority, FAR const IPTR char *fmt, ...) syslog_like(2, 3);
void vsyslog(int priority, FAR const IPTR char *fmt, va_list ap)
     syslog_like(2, 0);

/****************************************************************************
 * Name: syslog_ratelimit
 *
 * Description:
 *   The rate-limiting version of syslog. Rate limiting will
 *   be performed using the global rate limiting state.
 *
 ****************************************************************************/

void syslog_ratelimit(int priority,
                      FAR const IPTR char *fmt, ...) syslog_like(2, 3);

/****************************************************************************
 * Name: syslog_ratelimited
 *
 * Description:
 *   The rate-limiting version of syslog. Rate limiting will
 *   be performed using the private rate limiting state.
 *
 ****************************************************************************/

#define syslog_ratelimited(priority, fmt, ...)                          \
  ({                                                                    \
    static DEFINE_RATELIMIT_STATE(_rs,                                  \
      CONFIG_SYSLOG_RATELIMIT_INTERVAL, CONFIG_SYSLOG_RATELIMIT_BURST); \
    if (!ratelimit_islimited(&_rs))                                     \
      {                                                                 \
        syslog(priority, fmt, ##__VA_ARGS__);                           \
      }                                                                 \
  })

/****************************************************************************
 * Name: nx_syslog
 *
 * Description:
 *   nx_syslog() is the syslog() of the kernel.  The kernel logs on behalf
 *   of the whole system, not of the task it happens to run in, so it is
 *   filtered by the system wide mask that nx_setlogmask() sets, not by the
 *   setlogmask() mask of the current task.
 *
 ****************************************************************************/

#ifdef CONFIG_SYSLOG
void nx_syslog(int priority, FAR const IPTR char *fmt, ...)
     syslog_like(2, 3);
#  ifdef __KERNEL__
#    define syslog(priority, fmt, ...) \
            nx_syslog(priority, fmt, ##__VA_ARGS__)
#  endif
#endif

/* With CONFIG_SYSLOG_TO_SCHED_NOTE, these macros replace the calls.  The
 * functions remain for code that takes their address.
 */

#ifdef CONFIG_SYSLOG_TO_SCHED_NOTE
#  define syslog(priority, fmt, ...) \
          sched_note_printf(LOG_GETTAG(priority), \
                            LOG_GETPRI(priority), fmt, ##__VA_ARGS__)
#  define vsyslog(priority, fmt, ap) \
          sched_note_vprintf(LOG_GETTAG(priority), \
                             LOG_GETPRI(priority), fmt, ap)
#endif

/****************************************************************************
 * Name: setlogmask
 *
 * Description:
 *   The setlogmask() function sets the logmask and returns the previous
 *   mask. If the mask argument is 0, the current logmask is not modified.
 *
 *   The SYSLOG priorities are: LOG_EMERG, LOG_ALERT, LOG_CRIT, LOG_ERR,
 *   LOG_WARNING, LOG_NOTICE, LOG_INFO, and LOG_DEBUG.  The bit corresponding
 *   to a priority p is LOG_MASK(p); LOG_UPTO(p) provides the mask of all
 *   priorities in the above list up to and including p.
 *
 *   NOTE:  setlogmask is not a thread-safe, re-entrant function.  Concurrent
 *   use of setlogmask() will have undefined behavior.
 *
 *   As POSIX requires, the mask is a per-process value: it controls the
 *   SYSLOG output of the calling task group only.  A new task group starts
 *   with the system wide mask, which nx_setlogmask() sets.
 *
 ****************************************************************************/

int setlogmask(int mask);

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_SYSLOG_H */
