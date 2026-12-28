/****************************************************************************
 * arch/arm/src/ra6m3/ra_icu.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_ICU_H
#define __ARCH_ARM_SRC_RA6M3_ICU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/ra_icu.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

void ra_attach_icu(void);
void ra_clear_ir(int irq);

#endif /* __ARCH_ARM_SRC_RA6M3_ICU_H */
