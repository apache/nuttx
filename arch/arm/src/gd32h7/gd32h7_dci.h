/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dci.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_DCI_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_DCI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/video/imgdata.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_DCI

/****************************************************************************
 * Name: gd32_dci_initialize
 *
 * Description:
 *   Return the digital camera interface (DCI) as an image data driver.  The
 *   board registers it with imgdata_register().
 *
 ****************************************************************************/

struct imgdata_s *gd32_dci_initialize(void);

#endif /* CONFIG_GD32H7_DCI */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_DCI_H */
