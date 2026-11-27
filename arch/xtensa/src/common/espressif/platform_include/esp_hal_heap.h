/****************************************************************************
 * arch/xtensa/src/common/espressif/platform_include/esp_hal_heap.h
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

#ifndef __ARCH_XTENSA_SRC_COMMON_ESPRESSIF_PLATFORM_INCLUDE_ESP_HAL_HEAP_H
#define __ARCH_XTENSA_SRC_COMMON_ESPRESSIF_PLATFORM_INCLUDE_ESP_HAL_HEAP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_MM_KERNEL_HEAP
#  include <stdlib.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void heap_caps_free(void *ptr);

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* In ESP-IDF, free() is equivalent to heap_caps_free().  In NuttX flat
 * builds with CONFIG_MM_KERNEL_HEAP (e.g. CONFIG_ESP32S3_SPIRAM_USER_HEAP),
 * heap_caps_calloc()/malloc() allocate from the kernel heap (g_kmmheap)
 * while libc free() targets the user heap (g_mmheap).  Route free() calls
 * in esp-hal-3rdparty component sources through heap_caps_free() so every
 * heap_caps_* allocation is returned to the heap it came from.
 */

#  define free(p) heap_caps_free(p)
#endif

#endif /* __ARCH_XTENSA_SRC_COMMON_ESPRESSIF_PLATFORM_INCLUDE_ESP_HAL_HEAP_H */
