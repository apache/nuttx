/****************************************************************************
 * arch/tricore/src/common/tricore_llvm.c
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

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

FAR void *__memcpy_assume_aligned(FAR void *dest, FAR const void *src,
                                  unsigned long n);
FAR void *__memmove_assume_aligned(FAR void *dest, FAR const void *src,
                                   unsigned long n);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: __memcpy_assume_aligned
 *
 * Description:
 *   The HighTec LLVM compiler calls this for copies between objects that it
 *   knows to be word aligned.  It is part of the HighTec C library, which
 *   NuttX does not link.
 *
 ****************************************************************************/

FAR void *__memcpy_assume_aligned(FAR void *dest, FAR const void *src,
                                  unsigned long n)
{
  return memcpy(dest, src, n);
}

/****************************************************************************
 * Name: __memmove_assume_aligned
 *
 * Description:
 *   As __memcpy_assume_aligned, for overlapping copies.
 *
 ****************************************************************************/

FAR void *__memmove_assume_aligned(FAR void *dest, FAR const void *src,
                                   unsigned long n)
{
  return memmove(dest, src, n);
}
