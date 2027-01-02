/****************************************************************************
 * boards/arm/qemu/qemu-armv7a/scripts/dramboot.ld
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

OUTPUT_ARCH(arm)
ENTRY(__start)

MEMORY
{
  ROM (rx) : ORIGIN = CONFIG_FLASH_START, LENGTH = CONFIG_FLASH_SIZE
  RAM (rwx): ORIGIN = CONFIG_RAM_START,   LENGTH = CONFIG_RAM_SIZE
}

SECTIONS
{

  .text : {
      _stext = .;            /* Text section */
      __text_start = .;
      *(.vectors)
      *(.text*)
      *(.fixup)
      *(.gnu.warning)
  } > ROM

  . = ALIGN(4096);

  .init_section : {
      _sinit = ABSOLUTE(.);
      KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
      KEEP(*(.init_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .ctors))
      _einit = ABSOLUTE(.);
      . = ALIGN(4096);
      _etext = .; /* End_1 of .text */
      _sztext = _etext - _stext;
  } > ROM

  .ARM.extab :
  {
      *(.ARM.extab*)
  } > ROM

  /* .ARM.exidx is sorted, so has to go in its own output section.  */

  PROVIDE_HIDDEN (__exidx_start = .);
  .ARM.exidx :
  {
      *(.ARM.exidx* .gnu.linkonce.armexidx.*)
  } > ROM
  PROVIDE_HIDDEN (__exidx_end = .);

  .rodata : {
      _srodata = .;          /* Read-only data */
      *(.rodata*)
      *(.data.rel.ro*)
      KEEP(*(SORT(.scattered_array*)));
      . = ALIGN(4);
      _erodata = .;
  } > ROM

#ifdef CONFIG_MM_KASAN_GLOBAL
  .kasan.shadows : {
      KEEP(*(.kasan.shadows))
  } > ROM
  .kasan.unused : {
    *(.data..LASANLOC*)
  } > RAM
  .kasan.global : {
    KEEP (*(.data..LASAN0))
    KEEP (*(.data.rel.local..LASAN0))
  } > RAM
#endif

#ifdef CONFIG_COVERAGE_ALL
  /* LLVM coverage function-name table (read-only).
   *
   * Emitted as its own dedicated section so that llvm-cov, run later
   * against the final ELF, can locate the name table by the section
   * name "__llvm_prf_names".  The on-device LLVM profile runtime also
   * walks this blob (via __start/__end__llvm_prf_names) to write the
   * names into the .profraw, so it must remain allocatable; it is
   * read-only, hence placed directly in ROM.
   */
  __llvm_prf_names : {
      . = ALIGN(8);
      __start__llvm_prf_names = .;
      KEEP(*(__llvm_prf_names))
      . = ALIGN(8);
      __end__llvm_prf_names = .;
  } > ROM
#endif

  .tdata : {
      _stdata = ABSOLUTE(.);
      *(.tdata .tdata.* .gnu.linkonce.td.*);
      _etdata = ABSOLUTE(.);
  } > ROM

  .tbss : {
      _stbss = ABSOLUTE(.);
      *(.tbss .tbss.* .gnu.linkonce.tb.* .tcommon);
      _etbss = ABSOLUTE(.);
  } > ROM

  _eronly = LOADADDR(.data);
  .data : {                    /* Data */
      _sdata = .;
      *(.data*)
      . = ALIGN(8);
#ifdef CONFIG_COVERAGE_ALL
        /* LLVM profile counters and data (writable, must live in RAM).
         *
         * __llvm_prf_names is intentionally NOT placed here: it is the
         * read-only function-name table that llvm-cov locates by the
         * section name "__llvm_prf_names".  Folding it into .data drops
         * that name, so it is emitted as its own dedicated ROM section
         * below instead (see the __llvm_prf_names output section).
         */
        . = ALIGN(8);
        __start__llvm_prf_cnts = .;
        *(__llvm_prf_cnts)
        . = ALIGN(8);
        __end__llvm_prf_cnts = .;
        . = ALIGN(8);
        __start__llvm_prf_data = .;
        *(__llvm_prf_data)
        . = ALIGN(8);
        __end__llvm_prf_data = .;
#endif
      __start_impls = .;
      *(.impls)
      KEEP(*(.impls))
      . = ALIGN(4);
      __stop_impls = .;
      _edata = .;
  } > RAM AT > ROM

  /* .noinit and .bss have no load data, but the linker gives them the load
   * addresses after .data.  If they follow it without a gap, .data and .bss
   * are in one segment, and QEMU writes zeros for .bss to the flash.  This
   * is slow and takes a lot of memory.  The extra byte always makes a gap.
   */

  .noinit : AT(LOADADDR(.data) + SIZEOF(.data) + 1) {
      _snoinit = ABSOLUTE(.);
      *(.noinit*)
      _enoinit = ABSOLUTE(.);
  } > RAM

  .bss : AT(LOADADDR(.data) + SIZEOF(.data) + SIZEOF(.noinit) + 1) {
       _sbss = .;
       *(.bss*)
#ifdef CONFIG_TLS_LOG2_MAXSTACK
       . = ALIGN(1 << CONFIG_TLS_LOG2_MAXSTACK);
#else
       . = ALIGN(4096);
#endif
       _ebss = .;
  } > RAM

  _ertonly = LOADADDR(.tdata);

  .tdata : {
      _stdata = ABSOLUTE(.);
      *(.tdata .tdata.* .gnu.linkonce.td.*);
      _etdata = ABSOLUTE(.);
  } > ROM

  .tbss : {
      _stbss = ABSOLUTE(.);
      *(.tbss .tbss.* .gnu.linkonce.tb.* .tcommon);
      _etbss = ABSOLUTE(.);
  } > ROM

  /* Sections to be discarded */
  /DISCARD/ : {
       *(.exit.text)
       *(.exit.data)
       *(.exitcall.exit)
  }

  /* Stabs debugging sections.  */
  .stab 0 : { *(.stab) }
  .stabstr 0 : { *(.stabstr) }
  .stab.excl 0 : { *(.stab.excl) }
  .stab.exclstr 0 : { *(.stab.exclstr) }
  .stab.index 0 : { *(.stab.index) }
  .stab.indexstr 0 : { *(.stab.indexstr) }
  .comment 0 : { *(.comment) }

#ifdef CONFIG_COVERAGE_ALL
  /* LLVM coverage mapping metadata (host-side only).
   *
   * These hold the static region/expression mapping (__llvm_covmap) and
   * per-function records (__llvm_covfun) that llvm-cov needs together with
   * __llvm_prf_names to render a report from a .profraw.  They are pure
   * host-side metadata: given an explicit address of 0 and NO output
   * memory region, so they are NOT loaded into the runtime image, while
   * KEEP() guards them against --gc-sections.  Naming them explicitly lets
   * llvm-cov consume the final ELF directly, with no relocatable relink.
   */
  __llvm_covfun 0 : { KEEP(*(__llvm_covfun)) }
  __llvm_covmap 0 : { KEEP(*(__llvm_covmap)) }
#endif
}

