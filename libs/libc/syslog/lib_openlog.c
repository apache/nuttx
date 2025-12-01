/****************************************************************************
 * libs/libc/syslog/lib_openlog.c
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

#include <string.h>
#include <syslog.h>

#include <nuttx/mutex.h>
#include <nuttx/tls.h>
#include <nuttx/tls_task.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: openlog
 *
 * Description:
 *   Set the ident, the options and the default facility of the syslog()
 *   messages of the process (the task group), as in musl: the OS puts
 *   "ident: " before each message of the process, "ident[pid]: " with
 *   LOG_PID, and syslog() writes the message to stderr too with
 *   LOG_PERROR.  The ident is copied (up to 31 characters).  NuttX does
 *   not use the other options or the facility.
 *
 ****************************************************************************/

void openlog(FAR const char *ident, int option, int facility)
{
#ifdef CONFIG_SYSLOG_OPENLOG
  FAR struct task_info_s *info = task_get_info();
  FAR struct openlog_s *state;
  size_t n = 0;

  if (info == NULL)
    {
      return;
    }

  if (nxrmutex_lock(&info->ta_lock) < 0)
    {
      return;
    }

  state = &info->ta_openlog;
  if (ident != NULL)
    {
      n = strnlen(ident, sizeof(state->ol_ident) - 1);
      memcpy(state->ol_ident, ident, n);
    }

  state->ol_ident[n] = '\0';
  state->ol_option   = option;
  state->ol_facility = facility;
  nxrmutex_unlock(&info->ta_lock);
#else
  UNUSED(ident);
  UNUSED(option);
  UNUSED(facility);
#endif
}

/****************************************************************************
 * Name: closelog
 *
 * Description:
 *   Close the descriptors that openlog() or syslog() opened.  NuttX opens
 *   none.  As in musl, the settings of openlog() stay.
 *
 ****************************************************************************/

void closelog(void)
{
}
