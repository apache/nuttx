/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_ospimmap.c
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
#include <string.h>
#include <syslog.h>

#include <nuttx/compiler.h>

#include "gd32h759i-start.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Linker symbols (scripts/ospimmap.ld): the section, at 0x90000000 */

extern const char _sospimmap[];
extern const char _eospimmap[];

/* The NuttX logo, placed by the linker in the OSPI flash and programmed
 * there by the debug probe.  It is only read through _sospimmap, so that
 * the compiler cannot replace strlen() with the length it knows.
 */

locate_data(".ospimmap.rodata") used_data
static const char g_ospimmap_logo[] =
  " _   _       _   _   __  __\n"
  "| \\ | |_   _| |_| |_ \\ \\/ /\n"
  "|  \\| | | | | __| __| \\  /\n"
  "| |\\  | |_| | |_| |_  /  \\\n"
  "|_| \\_|\\__,_|\\__|\\__|/_/\\_\\\n"
  "\n"
  "Read in place from the GD25Q128E quad SPI NOR flash\n"
  "on OSPI0 of the GD32H759I-START, mapped at 0x90000000.\n";

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ospimmap_initialize
 *
 * Description:
 *   Once the flash is mapped in memory, take the length of the logo and
 *   print it, both read in place at 0x90000000.  The expected length is a
 *   constant of the code in the internal flash.
 *
 ****************************************************************************/

int gd32_ospimmap_initialize(void)
{
  const char *logo = _sospimmap;
  size_t expected = sizeof(g_ospimmap_logo) - 1;
  size_t len = strnlen(logo, _eospimmap - _sospimmap);

  syslog(LOG_INFO, "OSPI: logo at %p, strlen %zu (expected %zu)\n",
         logo, len, expected);

  if (len != expected)
    {
      syslog(LOG_ERR, "OSPI: the logo is not in the flash: program the "
             "image with a flash algorithm for the OSPI flash\n");
      return -EIO;
    }

  syslog(LOG_INFO, "%s", logo);
  return OK;
}
