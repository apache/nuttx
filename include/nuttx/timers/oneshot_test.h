/****************************************************************************
 * include/nuttx/timers/oneshot_test.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_ONESHOT_TEST_H
#define __INCLUDE_NUTTX_TIMERS_ONESHOT_TEST_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ONESHOT_MOCK_DEVICE_PATH       "/dev/oneshot-mock"
#define ONESHOT_MOCK_CONTROL_PATH      "/dev/oneshot-mockctl"

#define ONESHOT_MOCKIOC_SET_COUNT      _TCIOC(0x0024)
#define ONESHOT_MOCKIOC_GET_COUNT      _TCIOC(0x0025)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_ONESHOT_MOCK_TEST
int oneshot_mock_initialize(void);
#endif

#endif /* __INCLUDE_NUTTX_TIMERS_ONESHOT_TEST_H */
