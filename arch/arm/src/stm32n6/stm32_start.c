/****************************************************************************
 * arch/arm/src/stm32n6/stm32_start.c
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

#include <stdint.h>
#include <assert.h>
#include <debug.h>

#include <nuttx/cache.h>
#include <nuttx/init.h>
#include <nuttx/macro.h>
#include <arch/barriers.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "nvic.h"

#include "stm32.h"
#include "stm32_gpio.h"
#include "stm32_pwr.h"
#include "stm32_rif.h"
#include "stm32_start.h"
#include "stm32_userspace.h"
#include "hardware/stm32n6xxx_bsec.h"
#include "hardware/stm32n6xxx_ramcfg.h"
#include "hardware/stm32n6xxx_syscfg.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Cortex-M55 CCR.LOB (Low-Overhead Branch) enable bit.  Not yet exposed by
 * the generic armv8-m nvic.h.
 */

#define NVIC_CFGCON_LOB             (1 << 19)

#define HEAP_BASE  ((uintptr_t)_ebss + CONFIG_IDLETHREAD_STACKSIZE)

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Top of the idle thread stack; the heap begins immediately above it. */

const uintptr_t g_idle_topstack = HEAP_BASE;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_DEBUG_FEATURES
#  define showprogress(c) arm_lowputc(c)
#else
#  define showprogress(c)
#endif

/* Cortex-M55 ARMv8.1-M Low-Overhead Branch: enables WLS/DLS/LE.
 * CCR.LOB resets to 0; enable before any loop the compiler may lower
 * with LE (and before MVE code, which is gated on the same bit).
 */

static inline void stm32_enable_lob(void)
{
  uint32_t regval;

  regval  = getreg32(NVIC_CFGCON);
  regval |= NVIC_CFGCON_LOB;
  putreg32(regval, NVIC_CFGCON);
  UP_ISB();
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* __start_c() carries the real boot logic; __start() below is a naked
 * dispatcher that clears the boot-ROM stack limits before any prologue.
 * __start_c is reached via "b __start_c" from __start's inline asm and
 * therefore must have external linkage.
 */

void __start_c(void) noinstrument_function;

/* Called from __start before the system clock is set up.  On some STM32
 * families it runs before .data and .bss are initialized, so it must not
 * rely on them.  A bootloader can hand over to the ROM bootloader here.
 */

void stm32_preclock_hook(void) weak_function;

/****************************************************************************
 * Name: __start
 *
 * Description:
 *   Reset entry point.  The STM32N6 boot ROM (DEV mode) leaves MSPLIM and
 *   PSPLIM set such that the first stack push from C code can fault, and
 *   it jumps here with MSP still pointing into its own stack in AXISRAM1.
 *   This function is naked so the limits can be cleared and MSP loaded
 *   from the vector table, as a hardware reset would, before any
 *   compiler-generated prologue runs.  It then tail-calls __start_c.
 *
 *   The boot ROM enables only AXISRAM1/2, but .data, .bss and the idle
 *   stack may extend into AXISRAM3.  AXISRAM3-6 are clocked and taken out
 *   of RAMCFG shutdown here, before anything uses memory.
 *
 ****************************************************************************/

void __attribute__((naked)) noinstrument_function __start(void)
{
  /* Clear the stack limits, clock all AXISRAM banks and the RAMCFG, clear
   * SRAMSD of AXISRAM3-6, then load MSP from the vector table.
   */

  __asm__ volatile ("mov r0, #0\n\t"
                    "msr msplim, r0\n\t"
                    "msr psplim, r0\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RCC_MEMENSR) "\n\t"
                    "ldr r1, =" STRINGIFY(RCC_MEMENR_ALLAXISRAM |
                                          RCC_MEMENR_CACHEAXIRAMEN) "\n\t"
                    "str r1, [r0]\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RCC_AHB2ENSR) "\n\t"
                    "ldr r1, =" STRINGIFY(RCC_AHB2ENR_RAMCFGEN) "\n\t"
                    "str r1, [r0]\n\t"
                    "dsb\n\t"
                    "ldr r2, =" STRINGIFY(RAMCFG_CR_SRAMSD) "\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RAMCFG_AXISRAM3_CR) "\n\t"
                    "ldr r1, [r0]\n\t"
                    "bic r1, r1, r2\n\t"
                    "str r1, [r0]\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RAMCFG_AXISRAM4_CR) "\n\t"
                    "ldr r1, [r0]\n\t"
                    "bic r1, r1, r2\n\t"
                    "str r1, [r0]\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RAMCFG_AXISRAM5_CR) "\n\t"
                    "ldr r1, [r0]\n\t"
                    "bic r1, r1, r2\n\t"
                    "str r1, [r0]\n\t"
                    "ldr r0, =" STRINGIFY(STM32_RAMCFG_AXISRAM6_CR) "\n\t"
                    "ldr r1, [r0]\n\t"
                    "bic r1, r1, r2\n\t"
                    "str r1, [r0]\n\t"
                    "dsb\n\t"
                    "ldr r0, =_vectors\n\t"
                    "ldr r0, [r0]\n\t"
                    "msr msp, r0\n\t"
                    "isb\n\t"
                    "b __start_c\n\t");
}

/****************************************************************************
 * Name: __start_c
 *
 * Description:
 *   The C-level boot path, reached from the naked __start dispatcher.
 *
 ****************************************************************************/

void __start_c(void)
{
  const uint32_t *src;
  uint32_t *dest;

  /* The DEV-mode boot ROM leaves VTOR pointing at its own ROM region.  Set
   * VTOR to our SRAM vector table before enabling any exception path.
   */

  putreg32((uint32_t)_vectors, NVIC_VECTAB);

  /* When chain-loaded by a first-stage boot loader, SysTick may be left
   * running.  Disable it and clear any pending interrupt so it does
   * not fire before NuttX has attached its handler.
   */

  putreg32(0, NVIC_SYSTICK_CTRL);
  putreg32(NVIC_INTCTRL_PENDSTCLR, NVIC_INTCTRL);

#ifdef CONFIG_STM32N6_DEBUG
  /* Enable BSEC before accessing its debug control registers. */

  putreg32(RCC_APB4HENR_BSECEN, STM32_RCC_APB4HENSR);
  (void)getreg32(STM32_RCC_APB4HENR);

  /* The boot ROM can close debug access in flash boot mode.  Reopen it
   * at the current protection level before clock and memory initialization
   * so a debugger can attach without changing the boot pins.
   */

  putreg32(BSEC_AP_UNLOCK_UNLOCK, STM32_BSEC_AP_UNLOCK);
  putreg32(BSEC_DBGCR_AUTH_SEC | BSEC_DBGCR_UNLOCK |
           ((getreg32(STM32_BSEC_HDPLSR) & BSEC_HDPLSR_HDPL_MASK) <<
            BSEC_DBGCR_AUTH_HDPL_SHIFT), STM32_BSEC_DBGCR);
#endif

  /* Force plain SLEEP (not DEEPSLEEP) on WFI so the system clock keeps
   * running and SysTick continues to wake us.  Cleared once here so
   * up_idle() does not need to touch it on every idle entry.
   */

  modifyreg32(NVIC_SYSCON, NVIC_SYSCON_SLEEPDEEP, 0);

  /* Enable the FPU before stm32_clockconfig and the rest of init.  With
   * hard-float ABI the compiler may emit FPU instructions later, and any
   * exception entry will try to push FP context -- both require CP10/CP11.
   */

  arm_fpuconfig();

  /* Clear .bss inline rather than calling memset, so global state is sane
   * even if anything depends on it during the rest of __start.
   */

  for (dest = (uint32_t *)_sbss; dest < (uint32_t *)_ebss; )
    {
      *dest++ = 0;
    }

  /* Copy .data from its load address to SRAM.  For SRAM-only DEV-mode
   * builds the linker arranges _eronly == _sdata so the copy is skipped;
   * the explicit check avoids corrupting .data when alignment padding
   * would otherwise leave a gap between _eronly and _sdata.
   */

  if (&_eronly[0] != &_sdata[0])
    {
      for (src = (const uint32_t *)_eronly,
           dest = (uint32_t *)_sdata; dest < (uint32_t *)_edata;
          )
        {
          *dest++ = *src++;
        }
    }

  stm32_enable_lob();

  /* Let the board act before the system clock is set up. */

  if (stm32_preclock_hook)
    {
      stm32_preclock_hook();
    }

  stm32_clockconfig();

  /* Give the enabled bus masters access to Secure memory */

  stm32_rifconfig();

  /* Per ES0620, BSECEN must remain set or WFI/sleep fails.  Set it via
   * the atomic SET register, together with SYSCFGEN which we need below.
   */

  putreg32(RCC_APB4HENR_SYSCFGEN | RCC_APB4HENR_BSECEN,
           STM32_RCC_APB4HENSR);

  /* Enable the LPEN bits that keep clocks running through WFI (CSLEEP).
   * Without these, WFI halts the clocks for the AXISRAM banks, the FLEXRAM
   * and any enabled peripherals, and the system never wakes up.
   */

  putreg32(RCC_BUSLPENR_ACLKNLPEN | RCC_BUSLPENR_ACLKNCLPEN,
           STM32_RCC_BUSLPENSR);
  putreg32(RCC_MEMLPENR_ALLAXISRAM | RCC_MEMLPENR_FLEXRAMLPEN |
           RCC_MEMLPENR_CACHEAXIRAMLPEN, STM32_RCC_MEMLPENSR);
#ifdef CONFIG_STM32_LPUART1
  putreg32(RCC_APB4LLPENR_LPUART1LPEN, STM32_RCC_APB4LLPENSR);
#endif
#ifdef CONFIG_STM32_USART1
  putreg32(RCC_APB2LPENR_USART1LPEN, STM32_RCC_APB2LPENSR);
#endif
#ifdef CONFIG_STM32_USART2
  putreg32(RCC_APB1LLPENR_USART2LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_USART3
  putreg32(RCC_APB1LLPENR_USART3LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_UART4
  putreg32(RCC_APB1LLPENR_UART4LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_UART5
  putreg32(RCC_APB1LLPENR_UART5LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_USART6
  putreg32(RCC_APB2LPENR_USART6LPEN, STM32_RCC_APB2LPENSR);
#endif
#ifdef CONFIG_STM32_UART7
  putreg32(RCC_APB1LLPENR_UART7LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_UART8
  putreg32(RCC_APB1LLPENR_UART8LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_UART9
  putreg32(RCC_APB2LPENR_UART9LPEN, STM32_RCC_APB2LPENSR);
#endif
#ifdef CONFIG_STM32_USART10
  putreg32(RCC_APB2LPENR_USART10LPEN, STM32_RCC_APB2LPENSR);
#endif
#ifdef CONFIG_STM32_I2C1
  putreg32(RCC_APB1LLPENR_I2C1LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_I2C2
  putreg32(RCC_APB1LLPENR_I2C2LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_I2C3
  putreg32(RCC_APB1LLPENR_I2C3LPEN, STM32_RCC_APB1LLPENSR);
#endif
#ifdef CONFIG_STM32_I2C4
  putreg32(RCC_APB4LLPENR_I2C4LPEN, STM32_RCC_APB4LLPENSR);
#endif
#ifdef CONFIG_STM32_TIM
  putreg32(RCC_APB1LLPENR_ALLTIM, STM32_RCC_APB1LLPENSR);
  putreg32(RCC_APB2LPENR_ALLTIM, STM32_RCC_APB2LPENSR);
#endif
#ifdef CONFIG_STM32_LPTIM
  putreg32(RCC_APB1LLPENR_LPTIM1LPEN, STM32_RCC_APB1LLPENSR);
  putreg32(RCC_APB4LLPENR_ALLLPTIM, STM32_RCC_APB4LLPENSR);
#endif

  /* Mark the board's I/O voltage domains as supply-valid before any GPIO
   * pad is driven.  The mask of PWR_SVMCR3_* bits is board-specific and
   * provided by board.h via BOARD_PWR_VDDIO.
   */

  stm32_pwr_enablevddio(BOARD_PWR_VDDIO);

  /* VDDIO4 and VDDIO5 (SDMMC2 pads) are validated in PWR SVMCR1 and
   * SVMCR2 when the board provides BOARD_PWR_VDDIO4 (PWR_SVMCR1_* bits)
   * and BOARD_PWR_VDDIO5 (PWR_SVMCR2_* bits).
   */

#ifdef BOARD_PWR_VDDIO4
  modifyreg32(STM32_PWR_SVMCR1, 0, BOARD_PWR_VDDIO4);
#endif

#ifdef BOARD_PWR_VDDIO5
  modifyreg32(STM32_PWR_SVMCR2, 0, BOARD_PWR_VDDIO5);
#endif

  /* Apply the ES0620 I/O-compensation mitigation (write 0x287) to the
   * domains we use.  Only VDDIO2, VDDIO3 and the board's VDDIO4/5 are
   * touched: the other VDDIOxCCCR registers cannot be accessed without
   * their VDDIOxSV bit set first (separate ES0620 erratum).
   */

  putreg32(SYSCFG_CCCR_ES0620_MANUAL, STM32_SYSCFG_VDDIO2CCCR);
  putreg32(SYSCFG_CCCR_ES0620_MANUAL, STM32_SYSCFG_VDDIO3CCCR);
#ifdef BOARD_PWR_VDDIO4
  putreg32(SYSCFG_CCCR_ES0620_MANUAL, STM32_SYSCFG_VDDIO4CCCR);
#endif
#ifdef BOARD_PWR_VDDIO5
  putreg32(SYSCFG_CCCR_ES0620_MANUAL, STM32_SYSCFG_VDDIO5CCCR);
#endif
  putreg32(SYSCFG_CCCR_ES0620_MANUAL, STM32_SYSCFG_VDDCCCR);

  putreg32((uint32_t)_vectors, STM32_SYSCFG_INITSVTORCR);

  /* Read-back to ensure prior SYSCFG writes complete */

  (void)getreg32(STM32_SYSCFG_VDDCCCR);

  stm32_lowsetup();

#ifdef USE_EARLYSERIALINIT
  arm_earlyserialinit();
#endif

  stm32_board_initialize();

  /* Enable the L1 I- and D-caches when configured.  As on STM32H7, this
   * is done after the board initialization.
   */

  up_enable_icache();
  up_enable_dcache();

#ifdef CONFIG_BUILD_PROTECTED
  /* Initialize the user .data and .bss, then restrict user mode to its
   * memory.
   */

  stm32_userspace();
#endif

  /* Final DSB+ISB after SCB writes (VTOR, SYSTICK_CTRL, SYSCFG INITSVTORCR)
   * before handing off to NuttX.
   */

  UP_DSB();
  UP_ISB();

  showprogress('\r');
  showprogress('\n');

  nx_start();

  /* Shouldn't get here */

  for (; ; );
}
