/****************************************************************************
 * libs/libc/nanopb/lib_nanopb.c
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
 * Pre-processor Definitions
 ****************************************************************************/

/* Options of nanopb, defined before its files.  The fields of the type
 * FT_POINTER use the memory of the kernel or of the user, according to the
 * library that is built.
 */

#define PB_ENABLE_MALLOC       1
#define pb_realloc(ptr, size)  lib_realloc(ptr, size)
#define pb_free(ptr)           lib_free(ptr)

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/lib/lib.h>

#include "nanopb/pb_common.c"
#include "nanopb/pb_decode.c"
#include "nanopb/pb_encode.c"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* All of them come from the files included above */
