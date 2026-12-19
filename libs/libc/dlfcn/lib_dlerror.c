/****************************************************************************
 * libs/libc/dlfcn/lib_dlerror.c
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

#include <errno.h>
#include <dlfcn.h>
#include <string.h>

#include <nuttx/tls.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_dlseterror
 *
 * Description:
 *   Set errno and record the most recent dynamic linking error code in
 *   thread-local storage for dlerror().
 *
 ****************************************************************************/

int lib_dlseterror(int errcode)
{
  FAR struct tls_info_s *tls = tls_get_info();

  errcode = errcode > 0 ? errcode : EINVAL;
  set_errno(errcode);
  if (tls != NULL)
    {
      tls->tl_dlerror = errcode;
    }

  return errcode;
}

/****************************************************************************
 * Name: dlerror
 *
 * Description:
 *   dlerror() returns a null-terminated character string (with no trailing
 *   newline) that describes the last error that occurred during dynamic
 *   linking processing. If no dynamic linking errors have occurred since
 *   the last invocation of dlerror(), dlerror() returns NULL. Thus,
 *   invoking dlerror() a second time, immediately following a prior
 *   invocation, will result in NULL being returned.
 *
 * Input Parameters:
 *   If successful, dlerror() returns a null-terminated character string.
 *   Otherwise, NULL is returned.
 *
 * Returned Value:
 *
 * Reference: OpenGroup.org
 *
 ****************************************************************************/

FAR char *dlerror(void)
{
  FAR struct tls_info_s *tls = tls_get_info();
  int errcode;

  if (tls == NULL || tls->tl_dlerror == 0)
    {
      return NULL;
    }

  errcode = tls->tl_dlerror;
  tls->tl_dlerror = 0;
  return strerror(errcode);
}
