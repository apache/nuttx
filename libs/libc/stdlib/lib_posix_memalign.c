/****************************************************************************
 * libs/libc/stdlib/lib_posix_memalign.c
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

#include <stdlib.h>
#include <errno.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#undef posix_memalign
int posix_memalign(FAR void **mem, size_t align, size_t size)
{
  FAR void *ptr;
  int saved_errno;

  if (align < sizeof(void *) || (align & (align - 1)) != 0)
    {
      return EINVAL;
    }

  saved_errno = get_errno();
  ptr = lib_memalign(align, size);
  set_errno(saved_errno);

  if (ptr == NULL)
    {
      return ENOMEM;
    }

  *mem = ptr;
  return OK;
}
