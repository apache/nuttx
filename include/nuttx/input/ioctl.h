/****************************************************************************
 * include/nuttx/input/ioctl.h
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

#ifndef __INCLUDE_NUTTX_INPUT_IOCTL_H
#define __INCLUDE_NUTTX_INPUT_IOCTL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define _JOYIOC_MASK         (0x001f)
#define _JOYIOC_TYPE(cmd)    ((cmd) & ~_JOYIOC_MASK)
#define _JOYIOC_NBR(cmd)     ((cmd) & _JOYIOC_MASK)

/* Discrete Joystick (see nuttx/include/input/djoystick.h */

#define _DJOYBASE            (0x0000) /* Offset in the _JOYBASE numbers */

#define _DJOYIOCVALID(c)     (_IOC_TYPE(c)==_JOYBASE && \
                              (_IOC_NR(c) & ~_JOYIOC_MASK)==_DJOYBASE)
#define _DJOYIOC(nr)         _JOYIOC(_DJOYBASE + (nr))
#define _DJOYIOCR(nr,t)      _IOR(_JOYBASE, _DJOYBASE + (nr), t)
#define _DJOYIOCW(nr,t)      _IOW(_JOYBASE, _DJOYBASE + (nr), t)
#define _DJOYIOCWR(nr,t)     _IOWR(_JOYBASE, _DJOYBASE + (nr), t)

/* Analog Joystick (see nuttx/include/input/ajoystick.h */

#define _AJOYBASE            (0x0020) /* Offset in the _JOYBASE numbers */

#define _AJOYIOCVALID(c)     (_IOC_TYPE(c)==_JOYBASE && \
                              (_IOC_NR(c) & ~_JOYIOC_MASK)==_AJOYBASE)
#define _AJOYIOC(nr)         _JOYIOC(_AJOYBASE + (nr))
#define _AJOYIOCR(nr,t)      _IOR(_JOYBASE, _AJOYBASE + (nr), t)
#define _AJOYIOCW(nr,t)      _IOW(_JOYBASE, _AJOYBASE + (nr), t)
#define _AJOYIOCWR(nr,t)     _IOWR(_JOYBASE, _AJOYBASE + (nr), t)

/* Nunchuck Wii controller */

#define _NUNCKIOCBASE        (0x0040) /* Offset in the _JOYBASE numbers */

#define _NUNCHUCKIOCVALID(c) (_IOC_TYPE(c)==_JOYBASE && \
                              (_IOC_NR(c) & ~_JOYIOC_MASK)==_NUNCKIOCBASE)
#define _NUNCHUCKIOC(nr)     _JOYIOC(_NUNCKIOCBASE + (nr))
#define _NUNCHUCKIOCR(nr,t)  _IOR(_JOYBASE, _NUNCKIOCBASE + (nr), t)
#define _NUNCHUCKIOCW(nr,t)  _IOW(_JOYBASE, _NUNCKIOCBASE + (nr), t)
#define _NUNCHUCKIOCWR(nr,t) _IOWR(_JOYBASE, _NUNCKIOCBASE + (nr), t)

#endif /* __INCLUDE_NUTTX_INPUT_IOCTL_H */
