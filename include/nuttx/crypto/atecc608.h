/****************************************************************************
 * include/nuttx/crypto/atecc608.h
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

#ifndef __INCLUDE_NUTTX_CRYPTO_ATECC608_H
#define __INCLUDE_NUTTX_CRYPTO_ATECC608_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/crypto/se.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The driver uses the IOCTL commands of nuttx/crypto/se.h.  The key and
 * data IDs are the slot numbers.
 */

#define ATECC608_REVISION_SIZE   4
#define ATECC608_CONFIG_SIZE     128

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Arg of SEIOC_GET_INFO */

struct atecc608_info_s
{
  uint8_t revision[ATECC608_REVISION_SIZE];
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct i2c_master_s;

/****************************************************************************
 * Name: atecc608_register
 *
 * Description:
 *   Register the ATECC608 character device.
 *
 * Input Parameters:
 *   devpath - The full path to the driver, e.g. "/dev/atecc608"
 *   i2c     - The I2C bus of the ATECC608
 *   addr    - The I2C address, 0x60 unless changed in the config zone
 *
 * Returned Value:
 *   Zero on success or a negated errno value on failure.
 *
 ****************************************************************************/

int atecc608_register(FAR const char *devpath, FAR struct i2c_master_s *i2c,
                      uint8_t addr);

#ifdef __cplusplus
}
#endif
#endif /* __INCLUDE_NUTTX_CRYPTO_ATECC608_H */
