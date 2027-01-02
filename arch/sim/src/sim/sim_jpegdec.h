/****************************************************************************
 * arch/sim/src/sim/sim_jpegdec.h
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

#ifndef __ARCH_SIM_SRC_SIM_SIM_JPEGDEC_H
#define __ARCH_SIM_SRC_SIM_SIM_JPEGDEC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void *sim_jpegdec_open(void);
void  sim_jpegdec_close(void *dec);
int   sim_jpegdec_decode(void *dec,
                         const void *src, uint32_t src_size,
                         void *dst, uint32_t dst_len, uint32_t *dst_size,
                         uint32_t *width, uint32_t *height,
                         uint32_t out_fmt);

#endif /* __ARCH_SIM_SRC_SIM_SIM_JPEGDEC_H */
