/****************************************************************************
 * arch/arm/include/gd32h7/edout.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_EDOUT_H
#define __ARCH_ARM_INCLUDE_GD32H7_EDOUT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ioctl commands of the encoder divided output (EDOUT), /dev/edout.
 *
 * EDOUT outputs a location as the A, B and Z pulses of an incremental
 * encoder with 16 to 65536 edges per turn (a multiple of 4).  The
 * hardware works by update periods, paced by a trigger routed through
 * TRIGSEL: in each period it outputs the number of edges given before the
 * period started, evenly spread over the period.
 *
 * Usage: EDOUTIOC_CONFIGURE, optionally EDOUTIOC_SETZ, EDOUTIOC_START,
 * then one EDOUTIOC_SETPOS or EDOUTIOC_MOVE per update period, and
 * EDOUTIOC_STOP.  A second command in the same update period replaces the
 * edges of the first one.
 */

#define _EDOUTIOCBASE        (0xa1)

#define _EDOUTIOCVALID(c)    (_IOC_TYPE(c) == _EDOUTIOCBASE)
#define _EDOUTIOC(nr)        _IO(_EDOUTIOCBASE, nr)
#define _EDOUTIOCR(nr, t)    _IOR(_EDOUTIOCBASE, nr, t)
#define _EDOUTIOCW(nr, t)    _IOW(_EDOUTIOCBASE, nr, t)

/* Set the edges per turn, the scale of the positions, the initial position,
 * the polarity of B and the update rate.  EDOUT must be stopped.
 * Argument: FAR const struct edout_config_s *.
 */

#define EDOUTIOC_CONFIGURE   _EDOUTIOCW(1, struct edout_config_s)

/* Set the Z pulse, after EDOUTIOC_CONFIGURE, which turns it off.
 * Argument: FAR const struct edout_zconfig_s *.
 */

#define EDOUTIOC_SETZ        _EDOUTIOCW(2, struct edout_zconfig_s)

/* Start and stop the outputs.  No argument. */

#define EDOUTIOC_START       _EDOUTIOC(3)
#define EDOUTIOC_STOP        _EDOUTIOC(4)

/* Move to a position, 0 to resolution - 1, by the shortest way.  While
 * EDOUT is stopped the outputs jump to the position at once; while it
 * runs the edges are output in the next update period.
 * Argument: uint32_t.
 */

#define EDOUTIOC_SETPOS      _EDOUTIOCW(5, uint32_t)

/* Output a number of edges in the next update period: a positive number
 * counts the location up, a negative one down.  EDOUT must be running.
 * Argument: int32_t.
 */

#define EDOUTIOC_MOVE        _EDOUTIOCW(6, int32_t)

/* Read the location of the outputs, 0 to edges - 1, in edges.
 * Argument: FAR uint32_t *.
 */

#define EDOUTIOC_GETPOS      _EDOUTIOCR(7, uint32_t)

/* Polarity of the B phase (struct edout_config_s polarity) */

#define EDOUT_POL_POSITIVE   0
#define EDOUT_POL_NEGATIVE   1

/* Z pulse modes (struct edout_zconfig_s mode) */

#define EDOUT_ZMODE_LOCATION 0     /* At a location of the turn */
#define EDOUT_ZMODE_EDGES    1     /* At an edge of each update period */

/* Edges per turn */

#define EDOUT_EDGES_MIN      16
#define EDOUT_EDGES_MAX      65536

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct edout_config_s
{
  uint32_t edges;      /* Edges per turn, 16..65536, a multiple of 4 */
  uint32_t resolution; /* Positions per turn of EDOUTIOC_SETPOS, 0: edges */
  uint32_t position;   /* Initial position, 0..resolution - 1 */
  uint32_t rate;       /* Update periods per second */
  uint8_t  polarity;   /* EDOUT_POL_POSITIVE or EDOUT_POL_NEGATIVE */
};

struct edout_zconfig_s
{
  uint8_t  mode;       /* EDOUT_ZMODE_LOCATION or EDOUT_ZMODE_EDGES */
  uint8_t  width;      /* Pulse width in edges, 0 disables Z */
  uint16_t start;      /* Location (0..edges - 1) or edge of the period */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_EDOUT_H */
