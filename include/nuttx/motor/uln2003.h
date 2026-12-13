/****************************************************************************
 * include/nuttx/motor/uln2003.h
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

#ifndef __INCLUDE_NUTTX_MOTOR_ULN2003_H
#define __INCLUDE_NUTTX_MOTOR_ULN2003_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include <nuttx/motor/stepper.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_STEPPER_ULN2003)

/* Bits of the mask given to the phases() callback.  A bit set means that
 * the corresponding input must be driven high, i.e. the coil is energized
 * (the ULN2003 is an inverting sink driver).
 */

#define ULN2003_IN1 (1 << 0)
#define ULN2003_IN2 (1 << 1)
#define ULN2003_IN3 (1 << 2)
#define ULN2003_IN4 (1 << 3)

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct uln2003_ops_s
{
  /* Initialize the control, called at register step */

  CODE void (*initialize)(void);

  /* Drive the four inputs IN1..IN4 according to the ULN2003_INx mask.
   * A mask of zero releases all the coils.
   */

  CODE void (*phases)(uint8_t mask);
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: uln2003_register
 *
 * Description:
 *   Register the uln2003 character device as 'devpath'
 *
 * Input Parameters:
 *   devpath - The full path to the driver to register. E.g., "/dev/stepper0"
 *   ops     - Operations on the concrete hardware
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int uln2003_register(FAR const char *devpath,
                     FAR const struct uln2003_ops_s *ops);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_STEPPER_ULN2003 */
#endif /* __INCLUDE_NUTTX_MOTOR_ULN2003_H */
