/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_atecc608.c
 *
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

#include <errno.h>

#include <nuttx/crypto/atecc608.h>

#include "stm32_i2c.h"
#include "portenta-h7.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ATECC608_I2CBUS  1
#define ATECC608_ADDR    0x60

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_atecc608_initialize
 *
 * Description:
 *   Register the ATECC608 secure element as /dev/atecc608.
 *
 ****************************************************************************/

int stm32_atecc608_initialize(void)
{
  FAR struct i2c_master_s *i2c;

  i2c = stm32_i2cbus_initialize(ATECC608_I2CBUS);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  return atecc608_register("/dev/atecc608", i2c, ATECC608_ADDR);
}
