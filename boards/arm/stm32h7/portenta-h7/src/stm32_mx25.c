/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_mx25.c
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

#include <nuttx/fs/fs.h>
#include <nuttx/mtd/mtd.h>

#include "stm32_qspi.h"
#include "portenta-h7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_mx25_initialize
 *
 * Description:
 *   Register the 16 MB MX25L12833F QSPI NOR flash as an MTD device.
 *
 ****************************************************************************/

int stm32_mx25_initialize(void)
{
  FAR struct qspi_dev_s *qspi;
  FAR struct mtd_dev_s *mtd;

  qspi = stm32_qspi_initialize(0);
  if (qspi == NULL)
    {
      return -ENODEV;
    }

  mtd = mx25rxx_initialize(qspi, true);
  if (mtd == NULL)
    {
      return -ENODEV;
    }

  return register_mtddriver(PORTENTAH7_MX25_PATH, mtd, 0755, NULL);
}
