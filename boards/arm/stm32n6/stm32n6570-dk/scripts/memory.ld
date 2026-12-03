/****************************************************************************
 * boards/arm/stm32n6/stm32n6570-dk/scripts/memory.ld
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

#include <nuttx/config.h>

/* The boot ROM copies the image (at most 511 KiB) to AXISRAM at 0x34180400
 * and runs it there.
 *
 *   0x34180400               kernel code, .data, .bss and idle stack
 *   CONFIG_NUTTX_USERSPACE   user code, .data and .bss
 *   after the user .bss      kernel heap, then user heap to CONFIG_RAM_END
 *
 * nuttx.bin holds both images.  It boots from NOR only if the user .data
 * ends below 0x34200000.
 */

MEMORY
{
  kram (rwx) : ORIGIN = 0x34180400,
               LENGTH = CONFIG_NUTTX_USERSPACE - 0x34180400
  uram (rwx) : ORIGIN = CONFIG_NUTTX_USERSPACE,
               LENGTH = CONFIG_RAM_END - CONFIG_NUTTX_USERSPACE
}
