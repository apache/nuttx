/****************************************************************************
 * boards/arm64/qemu/qemu-armv8a/scripts/dramboot.ld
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
#include <arch/chip/chip.h>

OUTPUT_ARCH(aarch64)

ENTRY(__start)

PHDRS
{
  text PT_LOAD ;
}

SECTIONS
{
  . = CONFIG_LOAD_BASE;  /* load address derived from CONFIG_RAM_START */

  /* where the global variable out-of-bounds detection information located */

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

  _start = .;
  _stext = .;      /* Text section */
  .text : {
       *(.start .start.*)      /* Place __start here */
       *(.text)
       *(.text.cold)
       *(.text.unlikely)
       *(.fixup)
       *(.gnu.warning)
  } :text = 0x9090

  . = ALIGN(4096);

  .init_section : {
        _sinit = ABSOLUTE(.);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
        KEEP(*(.init_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .ctors))
        _einit = ABSOLUTE(.);
  }

  . = ALIGN(4096);

  .vector : {
        _vector_start = .;
        KEEP(*(.exc_vector_table))
        KEEP(*(".exc_vector_table.*"))
        KEEP(*(.vectors))
       _vector_end = .;
  } :text
  . = ALIGN(4096);
  _etext = .; /* End_1 of .text */
  _sztext = _etext - _stext;

#ifdef CONFIG_ARCH_USE_TEXT_HEAP
  /* Executable heap for dynamically loaded code (qemu_textheap.c).  Only
   * reserved when that heap is built, so other images do not carry 1MB of
   * unused space.
   */

  _sload = .;
  . += 1048576;
  _eload = .;
  _szload = _eload - _sload;
#endif

  . = ALIGN(4096);
  .rodata : {
        _srodata = .;          /* Read-only data */
       *(.rodata)
       *(.rodata.*)
       *(.data.rel.ro)
       *(.data.rel.ro.*)
  } :text
  . = ALIGN(4096);
  _erodata = .;                /* End of read-only data */
  _szrodata = _erodata - _srodata;

#ifdef CONFIG_COVERAGE_ALL
  /* LLVM coverage function-name table (read-only).
   *
   * Emitted as its own dedicated section so that llvm-cov, run later
   * against the final ELF, can locate the name table by the section
   * name "__llvm_prf_names".  The on-device LLVM profile runtime also
   * walks this blob (via __start/__end__llvm_prf_names) to write the
   * names into the .profraw, so it must remain allocatable; it is
   * read-only, hence placed in the read-only load region.
   */
  __llvm_prf_names : {
        . = ALIGN(8);
        __start__llvm_prf_names = .;
        KEEP(*(__llvm_prf_names))
        . = ALIGN(8);
        __end__llvm_prf_names = .;
  } :text
  . = ALIGN(4096);
#endif

  .tdata : {
      _stdata = ABSOLUTE(.);
      *(.tdata .tdata.* .gnu.linkonce.td.*);
      _etdata = ABSOLUTE(.);
  } :text

  .tbss : {
      _stbss = ABSOLUTE(.);
      *(.tbss .tbss.* .gnu.linkonce.tb.* .tcommon);
      _etbss = ABSOLUTE(.);
  } :text

  _eronly = .;  /* End of read-only data */

  . = ALIGN(4096);
  .data : {                    /* Data */
        _sdata = .;
       *(.data.page_aligned)
       *(.data)
       . = ALIGN(8);
#ifdef CONFIG_COVERAGE_ALL
        /* LLVM profile counters and data (writable, must live in RAM).
         *
         * __llvm_prf_names is intentionally NOT placed here: it is the
         * read-only function-name table that llvm-cov locates by the
         * section name "__llvm_prf_names".  Folding it into .data drops
         * that name, so it is emitted as its own dedicated read-only
         * section above instead (see the __llvm_prf_names output section).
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
       *(.data.rel)
       *(.data.rel.*)
       CONSTRUCTORS
  } :text
  _edata = .; /* End+1 of .data */

#ifdef CONFIG_PERCPU_SECTION
  /* Per-CPU sections for BMP (CONFIG_PERCPU_SECTION).  Core 0's percpu
   * .data/.bss live here; arm64_boot_primary_c_routine() copies the init
   * image (_sdata_percpu.._edata_percpu, loaded at _ldata_percpu) into each
   * core's slot, spaced by _percpu_offset.  .percpu_reserved backs the other
   * CONFIG_NCPUS-1 cores.  Mirrors boards/arm64/fvp-v8r .../dramboot.ld.
   */

  . = ALIGN(64);
  _ldata_percpu = LOADADDR(.percpu_data);
  .percpu_data : {             /* percpu Data */
       _sdata_percpu = .;
       *(.data..percpu)
       . = ALIGN(8);
       _edata_percpu = .;
  } :text

  .percpu_bss : {              /* percpu BSS */
       _sbss_percpu = .;
       *(.bss..percpu)
       . = ALIGN(64);
       _ebss_percpu = .;
  } :text

  _percpu_size = _ebss_percpu - _sdata_percpu;
  _percpu_offset = _percpu_size;

  .percpu_reserved : {         /* Reserved ram for percpu core-N */
       . = . + _percpu_size * (CONFIG_NCPUS - 1);
  } :text
  . = ALIGN(4096);
#endif

  .bss : {                     /* BSS */
       . = ALIGN(8);
       _sbss = .;
       *(.bss)
       . = ALIGN(8);
  } :text
  . = ALIGN(4096);
  _ebss = .;
  _szbss = _ebss - _sbss;

  .initstack : {             /* INIT STACK */
       _s_initstack = .;
       *(.initstack)
       . = ALIGN(16);
  } :text
  . = ALIGN(4096);
  _e_initstack = . ;
  g_idle_topstack = . ;

  _szdata = _e_initstack - _sdata;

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
   * host-side metadata: given an explicit address of 0 and NO load
   * region, so they are NOT loaded into the runtime image, while KEEP()
   * guards them against --gc-sections.  Naming them explicitly lets
   * llvm-cov consume the final ELF directly, with no relocatable relink.
   */
  __llvm_covfun 0 : { KEEP(*(__llvm_covfun)) }
  __llvm_covmap 0 : { KEEP(*(__llvm_covmap)) }
#endif
}

