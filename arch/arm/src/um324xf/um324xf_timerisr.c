/****************************************************************************
 * arch/arm/src/um324xf/um324xf_timerisr.c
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
#include <time.h>
#include <assert.h>
#include <debug.h>
#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "nvic.h"
#include "clock/clock.h"
#include "arm_internal.h"
#include "chip.h"
#include "um324xf_rcc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Verify that the nominal SysTick reload value fits the 24-bit counter */

#define SYSTICK_RELOAD ((BOARD_HCLK_FREQUENCY / CLK_TCK) - 1)

#if SYSTICK_RELOAD > 0x00ffffff
#  error SYSTICK_RELOAD exceeds the range of the 24-bit RELOAD register
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int um324xf_timerisr(int irq, FAR uint32_t *regs, FAR void *arg)
{
  /* Process timer interrupt */

  nxsched_process_timer();
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void up_timer_initialize(void)
{
  uint32_t regval;
  uint32_t reload;

  /* Set the SysTick interrupt to the default priority */

  regval = getreg32(NVIC_SYSH12_15_PRIORITY);
  regval &= ~NVIC_SYSH_PRIORITY_PR15_MASK;
  regval |= (NVIC_SYSH_PRIORITY_DEFAULT << NVIC_SYSH_PRIORITY_PR15_SHIFT);
  putreg32(regval, NVIC_SYSH12_15_PRIORITY);

  /* SysTick clocked by core HCLK (336 MHz) */

  reload = (um324xf_get_hclk() / CLK_TCK) - 1ul;
  DEBUGASSERT(reload <= 0x00fffffful);

  putreg32(0, NVIC_SYSTICK_CTRL);
  putreg32(reload, NVIC_SYSTICK_RELOAD);
  putreg32(0, NVIC_SYSTICK_CURRENT);

  /* Attach the timer interrupt vector */

  irq_attach(UM324XF_IRQ_SYSTICK, (xcpt_t)um324xf_timerisr, NULL);

  /* Enable SysTick with core clock and SysTick IRQ */

  putreg32(NVIC_SYSTICK_CTRL_CLKSOURCE |
           NVIC_SYSTICK_CTRL_TICKINT |
           NVIC_SYSTICK_CTRL_ENABLE,
           NVIC_SYSTICK_CTRL);

  up_enable_irq(UM324XF_IRQ_SYSTICK);
}
