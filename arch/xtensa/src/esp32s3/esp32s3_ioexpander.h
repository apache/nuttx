/****************************************************************************
 * arch/xtensa/src/esp32s3/esp32s3_ioexpander.h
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

#ifndef __ARCH_XTENSA_SRC_ESP32S3_ESP32S3_IOEXPANDER_H
#define __ARCH_XTENSA_SRC_ESP32S3_ESP32S3_IOEXPANDER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/ioexpander/ioexpander.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: esp32s3_ioexpander_initialize
 *
 * Description:
 *   Instantiate and configure the I/O Expander device driver to use the
 *   provided gpio device instance.
 *
 * Input Parameters:
 *
 * Returned Value:
 *   An ioexpander_dev_s instance on success, NULL on failure.
 *
 ****************************************************************************/

struct ioexpander_dev_s *esp32s3_ioexpander_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ARCH_XTENSA_SRC_ESP32S3_ESP32S3_IOEXPANDER_H */
