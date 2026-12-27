/****************************************************************************
 * boards/arm/n32h7/bft_v1/scripts/flash.ld
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
 * implied.  See the License for the specific language governing
 * permissions and limitations under the License.
 *
 ****************************************************************************/

/* The image runs from the window of the external flash at 0x17000000.  A
 * bootloader opens the window and starts the image.  The vectors and the
 * input sections that the .text output section lists are copied to ITCM at
 * start-up; everything else runs where it is in the window, which costs
 * many times the cycles of ITCM.  The lists hold the interrupt dispatch, the
 * scheduler, and the memory and string routines.  Nothing of the image is
 * located in the 4 KiB backup SRAM at 0x38000000.
 */

/* Specify the memory areas */
MEMORY
{
ITCMRAM  (xrw) : ORIGIN = 0x00000000, LENGTH = __n32_itcm_size
DTCMRAM  (xrw) : ORIGIN = 0x20000000, LENGTH = __n32_dtcm_size
AXI_RAM  (xrw) : ORIGIN = 0x24000000, LENGTH = 128K
AHB_RAM  (xrw) : ORIGIN = 0x30000000, LENGTH = 352K
XIP      (rx ) : ORIGIN = 0x17000000, LENGTH = 4096K
}

/* Entry Point */
OUTPUT_ARCH(arm)
EXTERN(_vectors)
ENTRY(_stext)

/* Define output sections */
SECTIONS
{
    _sivectors = LOADADDR(.vectors);

    .vectors :
    {
        _svectors = ABSOLUTE(.);
        *(.vectors)
        _evectors = ABSOLUTE(.);
    } > ITCMRAM AT > XIP

    _sitext = LOADADDR(.text);

    .text :
    {
        _stext = ABSOLUTE(.);

        /* The members of libarch.a are listed one by one: the vectors and
         * the start-up code stay in the window, where they run first
         */

        *libarch.a:arm_doirq.o(.text .text.*)
        *libarch.a:arm_exception.o(.text .text.*)
        *libarch.a:n32_irq.o(.text .text.*)
        *libarch.a:n32_mpuinit.o(.text .text.*)
        *libarch.a:arm_hardfault.o(.text .text.*)
        *libarch.a:arm_trigger_irq.o(.text .text.*)
        *libarch.a:arm_svcall.o(.text .text.*)
        *libarch.a:arm_memfault.o(.text .text.*)
        *libarch.a:arm_schedulesigaction.o(.text .text.*)
        *libarch.a:arm_sigdeliver.o(.text .text.*)
        *libarch.a:arm_cache.o(.text .text.*)
        *libarch.a:arm_fpuconfig.o(.text .text.*)
        *libarch.a:arm_mpu.o(.text .text.*)
        *libarch.a:n32_rcc.o(.text .text.*)
        *libarch.a:n32_lowputc.o(.text .text.*)
        *libarch.a:n32_serial.o(.text .text.*)
        *libarch.a:n32_dma.o(.text .text.*)
        *libarch.a:n32_pwr.o(.text .text.*)
        *libarch.a:arm_modifyreg.o(.text .text.*)
        *libarch.a:n32_gpio.o(.text .text.*)
        *libarch.a:arm_saveusercontext.o(.text .text.*)
        *libarch.a:n32_allocateheap.o(.text .text.*)
        *libarch.a:n32_timerisr.o(.text .text.*)
        *libarch.a:n32_idle.o(.text .text.*)
        *libarch.a:arm_createstack.o(.text .text.*)
        *libarch.a:arm_exit.o(.text .text.*)
        *libarch.a:arm_getintstack.o(.text .text.*)
        *libarch.a:arm_initialize.o(.text .text.*)
        *libarch.a:arm_releasestack.o(.text .text.*)
        *libarch.a:arm_registerdump.o(.text .text.*)
        *libarch.a:arm_stackframe.o(.text .text.*)
        *libarch.a:arm_usestack.o(.text .text.*)
        *libarch.a:arm_checkstack.o(.text .text.*)
        *libarch.a:arm_initialstate.o(.text .text.*)
        *libarch.a:n32_usbhsdev.o(.text .text.*)
        *libarch.a:arm_nputs.o(.text .text.*)
        *libarch.a:arm_tcbinfo.o(.text .text.*)
        *libarch.a:arm_cpuinfo.o(.text .text.*)
        *libarch.a:n32_exti_gpio.o(.text .text.*)
        *libarch.a:n32_i2c.o(.text .text.*)
        *libarch.a:n32_uid.o(.text .text.*)
        *libarch.a:n32_flash.o(.text .text.*)
        *libarch.a:n32_spi.o(.text .text.*)
        *libarch.a:n32_sdmmc.o(.text .text.*)
        *libarch.a:arm_systemreset.o(.text .text.*)

        /* The scheduler, the memory allocator and the string routines run
         * on every interrupt and on every context switch
         */

        *libsched.a:(.text.*sched* .text.*sem* .text.*irq* .text.*clock* .text.*sig* .text.*delay* .text.*wd_* .text.*timer* .text.*critical*)
        *libc.a:(.text.mem* .text.str* .text.*sem* .text.nxsig* .text.clock*)
        *libm.a:(.text.*sin* .text.*cos* .text.*atan* .text.*sqrt* .text.*exp*)
        *libmm.a:(.text .text.*)
        *libgcc.a:(.text .text.*)
        . = ALIGN(4);
        _etext = ABSOLUTE(.);
    } > ITCMRAM AT > XIP

    .init_section :
    {
        _sinit = ABSOLUTE(.);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
        KEEP(*(.init_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .ctors))
        _einit = ABSOLUTE(.);
    } > ITCMRAM AT > XIP

    .ARM.extab :
    {
        __extab_start = ABSOLUTE(.);
        *(.ARM.extab*)
        __extab_end = ABSOLUTE(.);
    } > ITCMRAM AT > XIP

    .ARM.exidx :
    {
        __exidx_start = ABSOLUTE(.);
        *(.ARM.exidx*)
        __exidx_end = ABSOLUTE(.);
    } > ITCMRAM AT > XIP

    /* Everything that is not listed above runs from the window in place
     */

    .xiptext :
    {
        *(.text .text.*)
        *(.fixup)
        *(.gnu.warning)
        *(.gnu.linkonce.t.*)
        *(.glue_7)
        *(.glue_7t)
        *(.got)
    } > XIP

    .rodata :
    {
        *(.rodata .rodata.*)
        *(.gnu.linkonce.r.*)
        *(.gcc_except_table)
    } > XIP

    .data :
    {
        _sdata = ABSOLUTE(.);
        *(.data .data.*)
        *(.gnu.linkonce.d.*)
        CONSTRUCTORS
        . = ALIGN(4);
        _edata = ABSOLUTE(.);
    } > DTCMRAM AT > XIP

    _eronly = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        _sbss_rel = ABSOLUTE(.);
        *(.bss .bss.*)
        *(.gnu.linkonce.b.*)
        *(COMMON)
        . = ALIGN(8);
        _ebss_rel = ABSOLUTE(.);
    } > DTCMRAM

    ASSERT(_ebss_rel + __n32_idle_size <= ORIGIN(DTCMRAM) + LENGTH(DTCMRAM),
           "DTCM overflow: idle stack does not fit")

    /* Static data with locate_data(".ahb_ram") is located at the start of
     * the AHB SRAM; the rest of it is added to the heap
     */

    .ahb_ram_reserve (NOLOAD) :
    {
        *(.ahb_ram)
        . = ALIGN(4);
        _ahbram_heap_start = ABSOLUTE(.);
    } > AHB_RAM

    /* Static data with locate_data(".axi_ram") is located at the start of
     * the AXI SRAM; the rest of it is added to the heap
     */

    .axi_ram_reserve (NOLOAD) :
    {
        _sbss = ABSOLUTE(.);
        *(.axi_ram)
        . = ALIGN(4);
        _ebss = ABSOLUTE(.);
        _axiram_heap_start = ABSOLUTE(.);
    } > AXI_RAM

    /* Stabs debugging sections. */

    .stab 0 : { *(.stab) }
    .stabstr 0 : { *(.stabstr) }
    .stab.excl 0 : { *(.stab.excl) }
    .stab.exclstr 0 : { *(.stab.exclstr) }
    .stab.index 0 : { *(.stab.index) }
    .stab.indexstr 0 : { *(.stab.indexstr) }
    .comment 0 : { *(.comment) }
    .debug_abbrev 0 : { *(.debug_abbrev) }
    .debug_info 0 : { *(.debug_info) }
    .debug_line 0 : { *(.debug_line) }
    .debug_pubnames 0 : { *(.debug_pubnames) }
    .debug_aranges 0 : { *(.debug_aranges) }
}
