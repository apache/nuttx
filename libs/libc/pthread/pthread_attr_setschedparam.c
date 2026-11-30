/****************************************************************************
 * libs/libc/pthread/pthread_attr_setschedparam.c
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

#include <pthread.h>
#include <string.h>
#include <sched.h>
#include <nuttx/debug.h>
#include <errno.h>

#include "pthread.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  pthread_attr_setschedparam
 *
 * Description:
 *
 * Input Parameters:
 *   attr
 *   param
 *
 * Returned Value:
 *   0 if successful.  Otherwise, an error code.
 *
 * Assumptions:
 *
 ****************************************************************************/

int pthread_attr_setschedparam(FAR pthread_attr_t *attr,
                               FAR const struct sched_param *param)
{
  int ret;

  linfo("attr=%p param=%p\n", attr, param);

  /* When the attribute object specified by attr is invalid, or the
   * priority in param is not supported by the scheduler, then a call
   * to pthread_attr_setschedparam(attr, param) returns EINVAL.
   */

  if (!PTHREAD_ATTR_IS_VALID(attr) || !SCHED_PARAM_IS_VALID(param))
    {
      ret = EINVAL;
    }

  /* A priority that does not fit in the 8-bit priority of the attributes
   * would change into another one.  pthread_create() checks the priority
   * for the policy.
   */

  else if (param->sched_priority < 0 ||
           param->sched_priority > SCHED_PRIORITY_MAX)
    {
      ret = EINVAL;
    }

#ifdef CONFIG_SCHED_SPORADIC
  /* The other members are only for SCHED_SPORADIC: a caller with another
   * policy can leave them unset.
   */

  else if (attr->policy == SCHED_SPORADIC &&
           (param->sched_ss_low_priority < 0 ||
            param->sched_ss_low_priority > SCHED_PRIORITY_MAX))
    {
      ret = EINVAL;
    }
#endif
  else
    {
      attr->priority            = (short)param->sched_priority;
#ifdef CONFIG_SCHED_SPORADIC
      attr->low_priority        = (uint8_t)param->sched_ss_low_priority;
      attr->max_repl            = (uint8_t)param->sched_ss_max_repl;
      attr->repl_period.tv_sec  = param->sched_ss_repl_period.tv_sec;
      attr->repl_period.tv_nsec = param->sched_ss_repl_period.tv_nsec;
      attr->budget.tv_sec       = param->sched_ss_init_budget.tv_sec;
      attr->budget.tv_nsec      = param->sched_ss_init_budget.tv_nsec;
#endif
      ret = OK;
    }

  linfo("Returning %d\n", ret);
  return ret;
}
