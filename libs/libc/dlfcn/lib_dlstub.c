/****************************************************************************
 * libs/libc/dlfcn/lib_dlstub.c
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

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dlopen
 *
 * Description:
 *   Stub used when CONFIG_LIBC_DLFCN is disabled: no object can be loaded.
 *
 ****************************************************************************/

FAR void *dlopen(FAR const char *file, int mode)
{
  set_errno(ENOTSUP);
  return NULL;
}

/****************************************************************************
 * Name: dlsym
 *
 * Description:
 *   Stub used when CONFIG_LIBC_DLFCN is disabled: no symbol can be found.
 *
 ****************************************************************************/

FAR void *dlsym(FAR void *handle, FAR const char *name)
{
  set_errno(ENOTSUP);
  return NULL;
}

/****************************************************************************
 * Name: dlclose
 *
 * Description:
 *   Stub used when CONFIG_LIBC_DLFCN is disabled.
 *
 ****************************************************************************/

int dlclose(FAR void *handle)
{
  set_errno(ENOTSUP);
  return -1;
}

/****************************************************************************
 * Name: dlerror
 *
 * Description:
 *   Stub used when CONFIG_LIBC_DLFCN is disabled.
 *
 ****************************************************************************/

FAR char *dlerror(void)
{
  return strerror(get_errno());
}
