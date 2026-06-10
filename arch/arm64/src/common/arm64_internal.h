/****************************************************************************
 * arch/arm64/src/common/arm64_internal.h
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

#ifndef __ARCH_ARM64_SRC_COMMON_ARM64_INTERNAL_H
#define __ARCH_ARM64_SRC_COMMON_ARM64_INTERNAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <nuttx/compiler.h>
#  include <nuttx/arch.h>
#  include <nuttx/tls.h>
#  include <sys/types.h>
#  include <stdint.h>
#  include <syscall.h>
#endif
#include <nuttx/irq.h>

#include "arm64_arch.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Determine which (if any) console driver to use.  If a console is enabled
 * and no other console device is specified, then a serial console is
 * assumed.
 */

#ifndef CONFIG_DEV_CONSOLE
#  undef  USE_SERIALDRIVER
#  undef  USE_EARLYSERIALINIT
#else
#  if defined(CONFIG_LWL_CONSOLE)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#  elif defined(CONFIG_CONSOLE_SYSLOG)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#  elif defined(CONFIG_SERIAL_RTT_CONSOLE)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#  elif defined(CONFIG_RPMSG_UART_CONSOLE)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#  elif defined(CONFIG_RPMSG_UART_RAW_CONSOLE)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#  else
#    define USE_SERIALDRIVER 1
#    define USE_EARLYSERIALINIT 1
#  endif
#endif

/* If some other device is used as the console, then the serial driver may
 * still be needed.  Let's assume that if the upper half serial driver is
 * built, then the lower half will also be needed.  There is no need for
 * the early serial initialization in this case.
 */

#if !defined(USE_SERIALDRIVER) && defined(CONFIG_STANDARD_SERIAL)
#  define USE_SERIALDRIVER 1
#endif

/* Check if an interrupt stack size is configured */

#ifndef CONFIG_ARCH_INTERRUPTSTACK
#  define CONFIG_ARCH_INTERRUPTSTACK 0
#endif

/* This is the value used to mark the stack for subsequent stack monitoring
 * logic.
 */

#define STACK_COLOR    0xdeaddead
#define HEAP_COLOR     'h'

#ifndef CONFIG_UP
#  define STACK_WORDS   (CONFIG_IDLETHREAD_STACKSIZE >> 2)
#endif

/* Context switching */

#define arm64_fullcontextrestore() \
  do \
    { \
      sys_call0(SYS_restore_context); \
    } \
  while (1)

#ifdef CONFIG_ARCH_SHADOW_STACK
#  define IDLETHREAD_SHADOW STACKFRAME_ALIGN_DOWN( \
          CONFIG_ARCH_STACK_SPLIT_RATIO * (CONFIG_IDLETHREAD_STACKSIZE >> 7))
#  define INTERRUPTSTACK_SHADOW STACKFRAME_ALIGN_DOWN( \
          CONFIG_ARCH_STACK_SPLIT_RATIO * (CONFIG_ARCH_INTERRUPTSTACK >> 7))
#else
#  define IDLETHREAD_SHADOW 0
#  define INTERRUPTSTACK_SHADOW 0
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__
typedef void (*up_vector_t)(void);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__
#ifdef __cplusplus
extern "C"
{
#endif

#define INIT_STACK_DEFINE(sym, size) \
    char locate_data(".initstack") \
     aligned_data(STACK_ALIGNMENT) sym[size]

#define INIT_STACK_ARRAY_DEFINE(sym, n, size) \
    char locate_data(".initstack") \
     aligned_data(STACK_ALIGNMENT) sym[n][size]

#define INIT_STACK_DEFINE_EXTERN(sym, size) \
    extern char sym[size]

#define INIT_STACK_ARRAY_DEFINE_EXTERN(sym, n, size) \
    extern char sym[n][size]

#define STACK_PTR_TO_FRAME(type, ptr) \
    (type *)STACKFRAME_ALIGN_DOWN((uintptr_t)(ptr) - sizeof(type))

#define INTSTACK_SIZE        STACKFRAME_ALIGN_DOWN(CONFIG_ARCH_INTERRUPTSTACK)

#if defined(CONFIG_ARCH_HIPRI_INTERRUPT) || defined(CONFIG_ARCH_TRUSTZONE_SECURE)
INIT_STACK_ARRAY_DEFINE_EXTERN(g_interrupt_fiq_stack, CONFIG_NCPUS,
                               INTSTACK_SIZE);
#endif

INIT_STACK_ARRAY_DEFINE_EXTERN(g_cpu_idlestackalloc, CONFIG_NCPUS,
                               CONFIG_IDLETHREAD_STACKSIZE);

INIT_STACK_ARRAY_DEFINE_EXTERN(g_interrupt_stack, CONFIG_NCPUS,
                               INTSTACK_SIZE);

/* This is the beginning of heap as provided from arm64_head.S.
 * This is the first address in DRAM after the loaded
 * program + bss + idle stack.  The end of the heap is
 * CONFIG_RAM_END
 */

/* Address of the saved user stack pointer */

#if CONFIG_ARCH_INTERRUPTSTACK > 3
extern uint8_t g_intstackalloc[]; /* Allocated stack base */
extern uint8_t g_intstacktop[];   /* Initial top of interrupt stack */
#else
#  error CONFIG_ARCH_INTERRUPTSTACK must be defined (4096 at least) at arm64
#endif

/* These symbols are setup by the linker script.
 *
 * Memory layout for Nuttx at arm64 for FLAT Build
 *
 *    +-------------------------+ <- RAM BASE
 *    |                         |
 *    |<<<<<<<<<<<<<<<<<<<<<<<<<| <- LOAD_BASE
 *    |   text(code) section    |
 *    |   vector table          |
 *    +-------------------------+-- page align(4096)
 *    |   rodata section        |
 *    +-------------------------+-- page align(4096)
 *    |   data/bss section      |
 *    +-------------------------+-- page align(4096)
 *    |   initstack section     |
 *    +-------------------------+-- page align(4096)
 *    |   heap alloc area       |
 *    |                         |
 *    |                         |
 *    |                         |
 *    +-------------------------+
 *
 * Note:
 *  1. initstack is for idle_thread and interrupt stack,
 *    it has dedicated stack for IRQ handler in arm64
 *  2. Every section with different memory attribute,
 *    please check mmu_nxrt_regions at arm64_mmu.c
 *
 * please check dramboot.ld at specified platform for more detail
 */

extern uint8_t _stext[];            /* Start of .text */
extern uint8_t _etext[];            /* End of .text */
extern uint8_t _sztext[];           /* Size of .text */
extern uint8_t _srodata[];          /* Start of .rodata */
extern uint8_t _erodata[];          /* End+1 of .rodata */
extern uint8_t _szrodata[];         /* Size of .rodata */
extern const uint8_t _eronly[];     /* End+1 of read only section (.text + .rodata) */
extern const uint8_t _ertonly[];    /* End+1 of read only section + data section */
extern uint8_t _sdata[];            /* Start of .data */
extern uint8_t _edata[];            /* End+1 of .data */
extern uint8_t _sbss[];             /* Start of .bss */
extern uint8_t _ebss[];             /* End+1 of .bss */
extern uint8_t _szdata[];           /* Size of data(.data + .bss) */
extern uint8_t _e_initstack[];      /* End+1 of .initstack */
extern uint8_t g_idle_topstack[];   /* End+1 of heap */
extern uint8_t _stdata[];           /* Start of .tdata */
extern uint8_t _etdata[];           /* End+1 of .tdata */
extern uint8_t _stbss[];            /* Start of .tbss */
extern uint8_t _etbss[];            /* End+1 of .tbss */

#ifdef CONFIG_PERCPU_SECTION
extern uint8_t _ldata_percpu[];    /* Start of .percpu ram */
extern uint8_t _sdata_percpu[];    /* Start of .percpu_data */
extern uint8_t _edata_percpu[];    /* End+1 of .percpu_data */
extern uint8_t _sbss_percpu[];     /* Start of .percpu_bss */
extern uint8_t _ebss_percpu[];     /* End+1 of .percpu_bss */
extern uint8_t _percpu_size[];     /* percpu size */
#endif

#  define _START_TEXT  _stext
#  define _END_TEXT    _etext
#  define _START_BSS   _sbss
#  define _END_BSS     _ebss
#  define _DATA_INIT   _eronly
#  define _START_DATA  _sdata
#  define _END_DATA    _edata
#  define _START_TDATA _stdata
#  define _END_TDATA   _etdata
#  define _START_TBSS  _stbss
#  define _END_TBSS    _etbss

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void arm64_new_task(struct tcb_s *tcb);

void arm64_jump_to_user(uint64_t entry, uint64_t x0,
                        uint64_t x1, uint64_t x2,
                        uint64_t sp_el0, uint64_t *regs) noreturn_function;

/* Low level initialization provided by chip logic */

void arm64_chip_boot(void);

int arm64_psci_init(const char *method);

void __start(void);
void arm64_secondary_start(void);

/* Boot sequence functions called from arm64_head.S */

void arm64_boot_elx_init(void);
void arm64_boot_elx_downgrade(uint64_t switch_addr);
void arm64_boot_primary_c_routine(void);

/* Signal handling **********************************************************/

void arm64_sigdeliver(void);

/* Power management *********************************************************/

#ifdef CONFIG_PM
void arm64_pminitialize(void);
#else
#  define arm64_pminitialize()
#endif

/* Interrupt handling */

/* Exception handling logic unique to the Cortex-A and Cortex-R families
 * (but should be back-ported to the ARM7 and ARM9 families).
 */

/* Interrupt acknowledge and dispatch */

uint64_t *arm64_doirq(int irq, uint64_t *regs);

/* Paging support */

#ifdef CONFIG_LEGACY_PAGING
void arm64_pginitialize(void);
#else /* CONFIG_LEGACY_PAGING */
#  define arm64_pginitialize()
#endif /* CONFIG_LEGACY_PAGING */

uint64_t *arm64_syscall(uint64_t *regs);

/* Low level serial output **************************************************/

void arm64_lowputc(char ch);

#ifdef USE_SERIALDRIVER
/****************************************************************************
 * Name: arm64_serialinit
 *
 * Description:
 *   Register serial console and serial ports.  This assumes
 *   that arm64_earlyserialinit was called previously.
 *
 ****************************************************************************/

void arm64_serialinit(void);
#endif

#ifdef USE_EARLYSERIALINIT

/****************************************************************************
 * Name: arm64_earlyserialinit
 *
 * Description:
 *   Performs the low level UART initialization early in debug so that the
 *   serial console will be available during boot up.  This must be called
 *   before arm64_serialinit.
 *
 * Note:
 *   This function assumes that low level hardware configuration
 *   including all clocking and pin configuration -- was performed
 *   earlier in the boot sequence(eg bootloader).
 *
 ****************************************************************************/

void arm64_earlyserialinit(void);
#endif

/* DMA */

#ifdef CONFIG_ARCH_DMA
void weak_function arm64_dma_initialize(void);
#endif

/* Memory management */

#if CONFIG_MM_REGIONS > 1
void arm64_addregion(void);
#else
#  define arm64_addregion()
#endif

/* Networking */

/* Defined in board/xyz_network.c for board-specific Ethernet
 * implementations, or chip/xyx_ethernet.c for chip-specific Ethernet
 * implementations, or common/arm_etherstub.c for a corner case where the
 * network is enabled yet there is no Ethernet driver to be initialized.
 *
 * Use of common/arm_etherstub.c is deprecated.  The preferred mechanism is
 * to use CONFIG_NETDEV_LATEINIT=y to suppress the call to
 * arm_netinitialize() in up_initialize().  Then this stub would not be
 * needed.
 */

#if defined(CONFIG_NET) && !defined(CONFIG_NETDEV_LATEINIT)
void arm64_netinitialize(void);
#else
#  define arm64_netinitialize()
#endif

/* USB */

#ifdef CONFIG_USBDEV
void arm64_usbinitialize(void);
void arm64_usbuninitialize(void);
#else
#  define arm64_usbinitialize()
#  define arm64_usbuninitialize()
#endif

/* Debug */

#ifdef CONFIG_STACK_COLORATION
size_t arm64_stack_check(void *stackbase, size_t nbytes);
void arm64_stack_color(void *stackbase, size_t nbytes);
#endif

#ifdef CONFIG_ARCH_HAVE_DEBUG
int arm64_enable_dbgmonitor(void);
#endif

#ifdef CONFIG_SMP
void arm64_timer_secondary_init(void);
#endif

/****************************************************************************
 * Name: arm64_color_intstack
 *
 * Description:
 *   Set the interrupt stack to a value so that later we can determine how
 *   much stack space was used by interrupt handling logic
 *
 ****************************************************************************/

#if defined(CONFIG_STACK_COLORATION) && CONFIG_ARCH_INTERRUPTSTACK > 3
static inline_function void arm64_color_intstack(void)
{
  arm64_stack_color((void *)up_get_intstackbase(this_cpu()),
                    INTSTACK_SIZE);
}
#else
#  define arm64_color_intstack()
#endif

#ifdef __cplusplus
}
#endif
#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM64_SRC_COMMON_ARM64_INTERNAL_H */
