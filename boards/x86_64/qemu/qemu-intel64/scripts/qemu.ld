/****************************************************************************
 * boards/x86_64/qemu/qemu-intel64/scripts/qemu.ld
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

#include <nuttx/config.h>

OUTPUT_ARCH(i386:x86-64)
ENTRY(__pmode_entry)
SECTIONS
{

    . = 0x0;

    .realmode : {
        . = ALIGN(8);
        KEEP(*(.multiboot))
        *(.realmode)
    }

    . = 0x100000;
    _kernel_physical_start = .;

    .multiboot1 : {
        . = ALIGN(8);
        KEEP(*(.multiboot1))
    }

    .loader.text : {
        . = ALIGN(8);
        *(.loader.text)
    }

    .loader.rodata : {
        *(.loader.rodata)
        *(.note.nuttx)
    }

    .loader.tdata_tbss : {
        *(.loader.tdata)
        *(.loader.tbss)
    }

    .loader.data : {
        *(.loader.data)
    }

    .loader.bss : {
        *(.loader.bss)
    }

    . = ALIGN(0x1000);
      _boot_end = .;

    . += 0x100000000;
    _kernel_virtual_start = .;

    .text : AT(_boot_end)
    {
        _stext = ABSOLUTE(.);
        . = ALIGN(8);
        KEEP(*(.multiboot))
        *(.text .text.*)
        *(.gnu.linkonce.t.*)
        _etext = ABSOLUTE(.);
    }

    .init_section ALIGN(0x1000) :
    {
        _sinit = ABSOLUTE(.);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
        KEEP(*(.init_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .ctors))
        . = ALIGN(4096);
        _einit = ABSOLUTE(.);
    }

#ifdef CONFIG_MM_KASAN_GLOBAL
    .kasan.unused : {
        *(.data..LASANLOC*)
    }
    .kasan.global : {
        KEEP (*(.data..LASAN0))
        KEEP (*(.data.rel.local..LASAN0))
    }
    .kasan.shadows : {
        *(.kasan.shadows)
    }
#endif

    .rodata ALIGN(0x1000) :
    {
        _srodata = ABSOLUTE(.);
        *(.rodata .rodata.*)
        *(.lrodata .lrodata.*)
        *(.fixup)
        *(.gnu.warning)
        *(.glue_7)
        *(.glue_7t)
        *(.got)
        *(.gcc_except_table)
        *(.gnu.linkonce.r.*)
        *(.note.gnu.*)
#ifdef CONFIG_COVERAGE_MINI
        . = ALIGN(8);
        __start__llvm_prf_names = .;
        KEEP (*(__llvm_prf_names));
        . = ALIGN(8);
        __end__llvm_prf_names = .;
        . = ALIGN(8);
        __start__llvm_prf_data = .;
        KEEP(*(__llvm_prf_data));
        . = ALIGN(8);
        __end__llvm_prf_data = .;
#endif
        _erodata = ABSOLUTE(.);
    }

    .eh_frame ALIGN(0x1000) :
    {
        KEEP(*(.eh_frame))
    }

    . = ALIGN(8);
    .tdata_tbss ALIGN(0x1000) :
    {
        _ertonly = ABSOLUTE(.);      /* For tls_initialize() */
        _stdata = ABSOLUTE(.);
        *(.tdata .tdata.* .gnu.linkonce.td.*);
        _etdata = ABSOLUTE(.);
        _stbss = ABSOLUTE(.);
        *(.tbss .tbss.* .gnu.linkonce.tb.* .tcommon);
        . = ALIGN(16);
        _etbss = ABSOLUTE(.);
    }

    .data ALIGN(0x1000) :
    {
        _sdata = ABSOLUTE(.);
        *(.data .data.*)
        *(.ldata .ldata.*)
        *(.PyRuntime)
        *(.gnu.linkonce.d.*)
        CONSTRUCTORS
#ifdef CONFIG_COVERAGE_MINI
        . = ALIGN(8);
        __start__llvm_prf_cnts = .;
        KEEP(*(__llvm_prf_cnts));
        . = ALIGN(8);
        __end__llvm_prf_cnts = .;
#endif
        . = ALIGN(4);
        _edata = ABSOLUTE(.);
    }

    .bss ALIGN(0x1000) :
    {
        _sbss = ABSOLUTE(.);
        *(.bss .bss.*)
        *(.lbss .lbss.*)
        *(.gnu.linkonce.b.*)
        *(COMMON)
        . = ALIGN(16);
        _ebss = ABSOLUTE(.);
    }

    _kernel_virtual_end = .;

    _kernel_physical_end = (LOADADDR (.bss) + SIZEOF (.bss) + 0xFFF) & 0xFFFFFFFFFFFFF000;

    /* Stabs debugging sections */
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
#ifdef CONFIG_COVERAGE_MINI
    __llvm_covfun 0 : { KEEP(*(__llvm_covfun)) }
    __llvm_covmap 0 : { KEEP(*(__llvm_covmap)) }
#endif
}
