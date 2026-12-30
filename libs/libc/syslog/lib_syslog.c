/****************************************************************************
 * libs/libc/syslog/lib_syslog.c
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
#include <nuttx/compiler.h>

#include <stdarg.h>
#ifdef CONFIG_SYSLOG
#include <stdio.h>
#include <syslog.h>
#include <unistd.h>

#include <nuttx/syslog/syslog.h>
#include <nuttx/tls.h>
#include <nuttx/tls_task.h>
#include <nuttx/ratelimit.h>

/* Define the function, not the kernel macro of <syslog.h> */

#undef syslog

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#if defined(CONFIG_SYSLOG_OPENLOG) && !defined(__KERNEL__)
/****************************************************************************
 * Name: vsyslog_perror
 *
 * Description:
 *   With LOG_PERROR of openlog(), write the message to stderr too, with the
 *   ident and the process ID before it and a newline after it.
 *
 ****************************************************************************/

static void vsyslog_perror(FAR const IPTR char *fmt, va_list ap)
{
  FAR struct task_info_s *info = task_get_info();
  FAR const IPTR char *end;
  int option;

  if (info == NULL
#ifdef CONFIG_BUILD_FLAT
      || up_interrupt_context()
#endif
     )
    {
      return;
    }

  option = info->ta_openlog.ol_option;
  if ((option & LOG_PERROR) == 0)
    {
      return;
    }

  if ((option & LOG_PID) != 0)
    {
      dprintf(STDERR_FILENO, "%.*s[%d]: ", OPENLOG_IDENT_SIZE - 1,
              info->ta_openlog.ol_ident, getpid());
    }
  else if (info->ta_openlog.ol_ident[0] != '\0')
    {
      dprintf(STDERR_FILENO, "%.*s: ", OPENLOG_IDENT_SIZE - 1,
              info->ta_openlog.ol_ident);
    }

  vdprintf(STDERR_FILENO, fmt, ap);

  for (end = fmt; *end != '\0'; end++)
    {
    }

  if (end == fmt || *(end - 1) != '\n')
    {
      write(STDERR_FILENO, "\n", 1);
    }
}
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_RATELIMIT_STATE(g_ratelimit,
  CONFIG_SYSLOG_RATELIMIT_INTERVAL,
  CONFIG_SYSLOG_RATELIMIT_BURST);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vsyslog
 *
 * Description:
 *   The function vsyslog() performs the same task as syslog() with the
 *   difference that it takes a set of arguments which have been obtained
 *   using the stdarg variable argument list macros.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void vsyslog(int priority, FAR const IPTR char *fmt, va_list ap)
{
  FAR struct task_info_s *info = task_get_info();

  /* Check if this priority is enabled.  info is NULL in the early boot,
   * before the TLS of the idle task is set up; let everything pass then.
   */

  if (info == NULL ||
      (info->ta_syslog_mask & LOG_MASK(LOG_PRI(priority))) != 0)
    {
      va_list copy;

      va_copy(copy, ap);
      nx_vsyslog(priority, fmt, &copy);
      va_end(copy);

#if defined(CONFIG_SYSLOG_OPENLOG) && !defined(__KERNEL__)
      vsyslog_perror(fmt, ap);
#endif
    }
}

/****************************************************************************
 * Name: syslog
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
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void syslog(int priority, FAR const IPTR char *fmt, ...)
{
  va_list ap;

  /* Let vsyslog do the work */

  va_start(ap, fmt);
  vsyslog(priority, fmt, ap);
  va_end(ap);
}

/****************************************************************************
 * Name: syslog_ratelimit
 *
 * Description:
 *   The rate-limiting version of syslog. Rate limiting will
 *   be performed using the global rate limiting state.
 *
 ****************************************************************************/

void syslog_ratelimit(int priority,
                      FAR const IPTR char *fmt, ...)
{
  if (!ratelimit_islimited(&g_ratelimit))
    {
      va_list ap;

      va_start(ap, fmt);
      vsyslog(priority, fmt, ap);
      va_end(ap);
    }
}

#else

#if !defined(CONFIG_SYSLOG_NONE) && !defined(CONFIG_SYSLOG_TO_SCHED_NOTE)
/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vsyslog / syslog
 *
 * Description:
 *   When CONFIG_SYSLOG is not enabled, syslog/vsyslog may be defined as
 *   macros or static inline in the header. These functions provide real
 *   symbols for pre-built libraries that reference syslog() directly.
 *
 *   lib_syslog_none.c and lib_syslog_note.c define the same symbols when
 *   SYSLOG_NONE or SYSLOG_TO_SCHED_NOTE is set; the empty stubs must not
 *   be built in that case, because the archive member that comes first
 *   in libc.a would win over the real routing.
 *
 ****************************************************************************/

#undef vsyslog
void vsyslog(int priority, FAR const IPTR char *fmt, va_list ap)
{
  (void)priority;
  (void)fmt;
  (void)ap;
}

#undef syslog
void syslog(int priority, FAR const IPTR char *fmt, ...)
{
  (void)priority;
  (void)fmt;
}

#endif /* !CONFIG_SYSLOG_NONE && !CONFIG_SYSLOG_TO_SCHED_NOTE */

#endif
