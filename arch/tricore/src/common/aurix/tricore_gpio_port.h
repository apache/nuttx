/****************************************************************************
 * arch/tricore/src/common/aurix/tricore_gpio_port.h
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

#ifndef __ARCH_TRICORE_SRC_COMMON_AURIX_TRICORE_GPIO_PORT_H
#define __ARCH_TRICORE_SRC_COMMON_AURIX_TRICORE_GPIO_PORT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/ioexpander/ioexpander.h>

#ifdef CONFIG_IOEXPANDER

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_gpio_port_initialize
 *
 * Description:
 *   Create the GPIO driver of the 16 pins of a port.  It implements the
 *   NuttX I/O expander interface, so that kernel drivers can use the pins
 *   and gpio_lower_half can register them as /dev/gpioN.  The pins keep
 *   their configuration until a direction is set; an output then starts
 *   with the level last written to the pin.  Pin interrupts are not
 *   supported.
 *
 * Input Parameters:
 *   port - Port number, for example 3 for P03
 *
 * Returned Value:
 *   The driver of the port, or NULL if the port is not valid or no memory
 *   is left.
 *
 ****************************************************************************/

FAR struct ioexpander_dev_s *tricore_gpio_port_initialize(int port);

#endif /* CONFIG_IOEXPANDER */
#endif /* __ARCH_TRICORE_SRC_COMMON_AURIX_TRICORE_GPIO_PORT_H */
