/****************************************************************************
 * arch/arm/src/rp23xx/rp23xx_start.c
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
#include <stdbool.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <sys/param.h>

#include <nuttx/init.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "rp23xx_config.h"
#include "rp23xx_clock.h"
#include "rp23xx_uart.h"
#include "rp23xx_mpu.h"
#include "hardware/rp23xx_sio.h"

#ifdef CONFIG_RP23XX_PM_SUSPEND
#  include "rp23xx_pm.h"
#  include "rp23xx_serial.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define IDLE_STACK ((uint32_t)_ebss + CONFIG_IDLETHREAD_STACKSIZE)

/****************************************************************************
 * Public Data
 ****************************************************************************/

const uintptr_t g_idle_topstack = IDLE_STACK;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: showprogress
 *
 * Description:
 *   Print a character on the UART to show boot status.
 *
 ****************************************************************************/

#if defined(CONFIG_DEBUG_FEATURES) && defined(HAVE_SERIAL_CONSOLE)
#  define showprogress(c) arm_lowputc((uint32_t)c)
#else
#  define showprogress(c)
#endif

/****************************************************************************
 * Name: rp23xx_hwinit
 *
 * Description:
 *   Set up the hardware of the switched core: clocks, pins, spinlocks, FPU,
 *   console and board.  A resume from suspend to RAM does this too, but not
 *   the memory initialisation of __start.
 *
 * Input Parameters:
 *   resume - True when this is a resume rather than a cold boot.
 *
 ****************************************************************************/

static void rp23xx_hwinit(bool resume)
{
  size_t i;

  UNUSED(resume);

  /* Errata RP2350-E2 SIO SPINLOCK writes are mirrored at +0x80 offset
   * Use only safe SPINLOCKS
   * The following SIO spinlocks can be used normally as they do not alias
   * with writable registers: 5, 6, 7, 10, 11, and 18 through 31.
   */

  const uint8_t safe_spinlocks[] =
  {
    5,  6,  7,  10, 11, 18, 19,
    20, 21, 22, 23, 24, 25, 26,
    27, 28, 29, 30, 31
  };

  /* Set up clock */

  rp23xx_clockconfig();
  rp23xx_boardearlyinitialize();

  /* Initialize spinlock states
   * Errata RP2350-E2 SIO SPINLOCK writes are mirrored at +0x80 offset
   * Use only safe SPINLOCKS
   * The following SIO spinlocks can be used normally as they do not alias
   * with writable registers: 5, 6, 7, 10, 11, and 18 through 31.
   */

  for (i = 0; i < nitems(safe_spinlocks); i++)
    {
      putreg32(0, RP23XX_SIO_SPINLOCK(safe_spinlocks[i]));
    }

  /* Initialize the FPU */

  arm_fpuconfig();

  /* Configure the uart so that we can get debug output as soon as possible */

  rp23xx_lowsetup();
  showprogress('A');

  /* Perform early serial initialization.  On a resume, the UARTs are reset
   * but the driver state is not, so restore the hardware from it.
   */

#ifdef USE_EARLYSERIALINIT
#  ifdef CONFIG_RP23XX_PM_SUSPEND
  if (resume)
    {
      rp23xx_serial_resume();
    }
  else
#  endif
    {
      arm_earlyserialinit();
    }

#endif
  showprogress('B');

  /* For the case of the separate user-/kernel-space build, perform whatever
   * platform specific initialization of the user memory is required.
   * Normally this just means initializing the user space .data and .bss
   * segments.
   */

#ifdef CONFIG_BUILD_PROTECTED
  /* Not on a resume: the user data and bss hold the resumed state */

  if (!resume)
    {
      rp23xx_userspace();
      showprogress('C');
    }
#endif

  /* Initialize onboard resources */

  rp23xx_boardinitialize();
  showprogress('D');
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_RP23XX_PM_SUSPEND

/****************************************************************************
 * Name: rp23xx_resume_boot
 *
 * Description:
 *   The rest of a boot that is a resume from suspend to RAM.  __start
 *   branches here on its own stack.  Does not return.
 *
 ****************************************************************************/

void rp23xx_resume_boot(void)
{
  rp23xx_hwinit(true);

  /* The IO bank lost its dormant-wake enables */

  rp23xx_pm_gpio_wakeup_restore();

#ifdef CONFIG_RP23XX_PM_QUIESCE_PADS
  /* The pads came back reset, and a resume does not run
   * arm_pminitialize()
   */

  rp23xx_pm_pads_quiesce();
#endif

  showprogress('\r');
  showprogress('\n');

  rp23xx_pm_resume();

  for (; ; );
}
#endif

/****************************************************************************
 * Name: __start
 *
 * Description:
 *   This is the reset entry point.
 *
 ****************************************************************************/

void __start(void)
{
#ifdef CONFIG_BOOT_RUNFROMFLASH
  const uint32_t *src;
#endif
  uint32_t       *dest;

  /* Set MSP to the top of the IDLE stack */

  __asm__ __volatile__ ("\tmsr msp, %0\n" :: "r" (g_idle_topstack));
  __asm__ __volatile__ ("msr CONTROL, %0\n" :: "r" (0));
  __asm__ __volatile__ ("isb sy");

  if (this_cpu() != 0)
    {
      while (1)
        {
          __asm__ volatile ("wfe");
        }
    }

#ifdef CONFIG_RP23XX_PM_SUSPEND
  /* A resume comes through the bootrom like a cold boot.  Check before
   * .bss and .data are touched, and leave the idle stack at once: the idle
   * thread still runs on it.
   */

  if (rp23xx_pm_resume_pending())
    {
      __asm__ __volatile__
      (
        "msr msp, %0\n"
        "b   rp23xx_resume_boot\n"
        :
        : "r" (&g_pm_resume_stack[RP23XX_PM_RESUME_STACK_WORDS])
        : "memory"
      );
    }
#endif

  /* Clear .bss.  We'll do this inline (vs. calling memset) just to be
   * certain that there are no issues with the state of global variables.
   */

  for (dest = (uint32_t *)_sbss; dest < (uint32_t *)_ebss; )
    {
      *dest++ = 0;
    }

  /* Move the initialized data section from its temporary holding spot in
   * FLASH into the correct place in SRAM.  The correct place in SRAM is
   * give by _sdata and _edata.  The temporary location is in FLASH at the
   * end of all of the other read-only data (.text, .rodata) at _eronly.
   */

#ifdef CONFIG_BOOT_RUNFROMFLASH
  for (src = (const uint32_t *)_eronly,
       dest = (uint32_t *)_sdata; dest < (uint32_t *)_edata;
      )
    {
      *dest++ = *src++;
    }
#endif

  rp23xx_hwinit(false);

#ifdef CONFIG_SMP
  /* Let the atomic operations exclude the other core */

  rp23xx_mpu_share_sram();
#endif

#ifdef CONFIG_ARCH_PERF_EVENTS
  up_perf_init((void *)BOARD_SYS_FREQ);
#endif

  /* Then start NuttX */

  showprogress('\r');
  showprogress('\n');

  nx_start();

  /* Shouldn't get here */

  for (; ; );
}
