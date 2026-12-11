/****************************************************************************
 * include/nuttx/input/ipod_clickwheel.h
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

#ifndef __INCLUDE_NUTTX_INPUT_IPOD_CLICKWHEEL_H
#define __INCLUDE_NUTTX_INPUT_IPOD_CLICKWHEEL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The click wheel module of the iPod sends 32-bit frames on a clock of its
 * own.  The lower half is the receiver of the frames: it passes each one to
 * ipod_clickwheel_frame() and implements these methods.
 */

struct ipod_clickwheel_lowerhalf_s;
struct ipod_clickwheel_ops_s
{
  /* Switch the receiver on.  Called when the device is first opened. */

  CODE int (*start)(FAR struct ipod_clickwheel_lowerhalf_s *lower);

  /* Switch the receiver off.  Called when the device is last closed. */

  CODE void (*stop)(FAR struct ipod_clickwheel_lowerhalf_s *lower);

  /* Send one command word to the module.  NULL if the receiver has no
   * line to the module.
   */

  CODE int (*send)(FAR struct ipod_clickwheel_lowerhalf_s *lower,
                   uint32_t command);
};

struct ipod_clickwheel_lowerhalf_s
{
  FAR const struct ipod_clickwheel_ops_s *ops;
  FAR void *priv;               /* Used by the upper half */
};

/* The hold switch of the iPod, if the board has one.  The driver reports
 * it as KEYCODE_LSCROLLLOCK, pressed while hold is on.
 */

struct ipod_clickwheel_hold_s
{
  /* Return true while hold is on. */

  CODE bool (*state)(FAR const struct ipod_clickwheel_hold_s *hold);

  /* Attach and enable an interrupt on each change of the switch, or
   * disable and detach it if isr is NULL.
   */

  CODE int (*attach)(FAR const struct ipod_clickwheel_hold_s *hold,
                     xcpt_t isr, FAR void *arg);
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: ipod_clickwheel_register
 *
 * Description:
 *   Register the click wheel as a keyboard on the keyboard upper half.
 *
 * Input Parameters:
 *   lower   - The receiver of the frames
 *   hold    - The hold switch, or NULL if there is none
 *   devpath - The path of the device, such as "/dev/kbd0"
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ipod_clickwheel_register(FAR struct ipod_clickwheel_lowerhalf_s *lower,
                             FAR const struct ipod_clickwheel_hold_s *hold,
                             FAR const char *devpath);

/****************************************************************************
 * Name: ipod_clickwheel_frame
 *
 * Description:
 *   Decode one frame and report the keys that changed.  The lower half
 *   calls it from a thread, one frame at a time.
 *
 * Input Parameters:
 *   lower - The receiver of the frames
 *   frame - The frame, with the bit that was received first in bit 0
 *
 * Returned Value:
 *   Zero (OK) on success; -EPROTO if the word is not a frame of the module,
 *   as after a slip of the bit count.
 *
 ****************************************************************************/

int ipod_clickwheel_frame(FAR struct ipod_clickwheel_lowerhalf_s *lower,
                          uint32_t frame);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_INPUT_IPOD_CLICKWHEEL_H */
