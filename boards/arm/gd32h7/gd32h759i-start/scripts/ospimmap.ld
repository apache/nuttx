/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/scripts/ospimmap.ld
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

/* Linker script fragment added to ld.script with
 * CONFIG_GD32H759I_START_OSPI_LOGO: the .ospimmap section is loaded and
 * read at 0x90000000, in the first 4 KiB sector of the 16 MiB quad SPI NOR
 * flash on OSPI0.  Its load address is the flash itself: the debug probe
 * programs it there with a flash algorithm (FLM) for the GD25Q128E, like
 * an external loader, and the image keeps no copy in the internal flash.
 * The window only exists once the board has mapped the flash, late in the
 * bring-up: nothing else of the image may be placed there.
 *
 * GNU ld needs this fragment before ld.script on the command line, as for
 * include/nuttx/linker/common-insert.ld ("INSERT AFTER .data" fails with
 * ".data not found for insert" otherwise).
 */

MEMORY
{
  ospimmap (r) : ORIGIN = 0x90000000, LENGTH = 4K
}

SECTIONS
{
  .ospimmap :
    {
      _sospimmap = ABSOLUTE(.);
      KEEP(*(.ospimmap .ospimmap.*))
      _eospimmap = ABSOLUTE(.);
    } > ospimmap
}
INSERT AFTER .data;
