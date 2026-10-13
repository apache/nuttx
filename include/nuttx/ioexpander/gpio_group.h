/****************************************************************************
 * include/nuttx/ioexpander/gpio_group.h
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

#ifndef __INCLUDE_NUTTX_IOEXPANDER_GPIO_GROUP_H
#define __INCLUDE_NUTTX_IOEXPANDER_GPIO_GROUP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#ifdef CONFIG_GPIO_GROUP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Maximum number of pins in one group: one bit each in a uint32_t */

#define GPIO_GROUP_MAXPINS 32

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

struct ioexpander_dev_s;

/****************************************************************************
 * Name: gpio_group_register
 *
 * Description:
 *   Register a character driver that accesses a fixed group of I/O
 *   expander pins at once.  A read() returns a uint32_t with bit i holding
 *   the level of pins[i]; a write() of a uint32_t drives the pins the same
 *   way.  All pins of a group share one direction.
 *
 * Input Parameters:
 *   ioe       - The I/O expander that owns the pins
 *   pins      - The I/O expander pin IDs, bit 0 first
 *   npins     - Number of pins (1..GPIO_GROUP_MAXPINS)
 *   direction - IOEXPANDER_DIRECTION_IN or IOEXPANDER_DIRECTION_OUT
 *   path      - The device path, e.g. "/dev/gpiogroup0"
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gpio_group_register(FAR struct ioexpander_dev_s *ioe,
                        FAR const uint8_t *pins, uint8_t npins,
                        int direction, FAR const char *path);

#undef EXTERN
#ifdef __cplusplus
}
#endif

#endif /* CONFIG_GPIO_GROUP */
#endif /* __INCLUDE_NUTTX_IOEXPANDER_GPIO_GROUP_H */
