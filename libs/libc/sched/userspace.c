/****************************************************************************
 * libs/libc/sched/userspace.c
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

#include <nuttx/userspace.h>
#include <nuttx/lib/lib.h>
#include <nuttx/mm/mm.h>

#if defined(CONFIG_BUILD_PROTECTED) && !defined(__KERNEL__)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: userspace_entrypoint
 *
 * Description:
 *   User-space application entry point.
 *
 ****************************************************************************/

int nxuser_init(int argc, char *argv[])
{
  lib_cxx_initialize();

  return CONFIG_INIT_ENTRYPOINT(argc, argv);
}

/****************************************************************************
 * Name: nxuser_umm_init
 *
 * Description:
 *   User-space heap initialization.  This runs in privileged state before
 *   up_initialize() so that extra user heap regions can be added during
 *   board/architecture initialization.
 *
 ****************************************************************************/

void nxuser_umm_init(FAR const struct userspace_init_s *arg)
{
  DEBUGASSERT(arg);
  DEBUGASSERT(arg->us_heapaddr && arg->us_heapsize > 0);

  umm_initialize(arg->us_heapaddr, arg->us_heapsize);
}

#endif
