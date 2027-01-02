/****************************************************************************
 * arch/arm/src/um324xf/um324xf_lowputc.c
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
#include <errno.h>

#include <nuttx/irq.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/um324xf_rcm.h"
#include "hardware/um324xf_uart.h"
#include "um324xf_rcc.h"
#include "um324xf_gpio.h"
#include "um324xf_lowputc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Select the active serial console UART (0-based hardware UART0..UART5) */

#if defined(CONFIG_UART0_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART0)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART0_BASE
#  define CONSOLE_BAUD        CONFIG_UART0_BAUD
#  define CONSOLE_BITS        CONFIG_UART0_BITS
#  define CONSOLE_PARITY      CONFIG_UART0_PARITY
#  define CONSOLE_2STOP       CONFIG_UART0_2STOP
#  ifdef BOARD_UART0_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART0_TX_GPIO
#  endif
#  ifdef BOARD_UART0_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART0_RX_GPIO
#  endif
#elif defined(CONFIG_UART1_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART1)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART1_BASE
#  define CONSOLE_BAUD        CONFIG_UART1_BAUD
#  define CONSOLE_BITS        CONFIG_UART1_BITS
#  define CONSOLE_PARITY      CONFIG_UART1_PARITY
#  define CONSOLE_2STOP       CONFIG_UART1_2STOP
#  ifdef BOARD_UART1_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART1_TX_GPIO
#  endif
#  ifdef BOARD_UART1_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART1_RX_GPIO
#  endif
#elif defined(CONFIG_UART2_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART2)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART2_BASE
#  define CONSOLE_BAUD        CONFIG_UART2_BAUD
#  define CONSOLE_BITS        CONFIG_UART2_BITS
#  define CONSOLE_PARITY      CONFIG_UART2_PARITY
#  define CONSOLE_2STOP       CONFIG_UART2_2STOP
#  ifdef BOARD_UART2_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART2_TX_GPIO
#  endif
#  ifdef BOARD_UART2_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART2_RX_GPIO
#  endif
#elif defined(CONFIG_UART3_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART3)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART3_BASE
#  define CONSOLE_BAUD        CONFIG_UART3_BAUD
#  define CONSOLE_BITS        CONFIG_UART3_BITS
#  define CONSOLE_PARITY      CONFIG_UART3_PARITY
#  define CONSOLE_2STOP       CONFIG_UART3_2STOP
#  ifdef BOARD_UART3_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART3_TX_GPIO
#  endif
#  ifdef BOARD_UART3_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART3_RX_GPIO
#  endif
#elif defined(CONFIG_UART4_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART4)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART4_BASE
#  define CONSOLE_BAUD        CONFIG_UART4_BAUD
#  define CONSOLE_BITS        CONFIG_UART4_BITS
#  define CONSOLE_PARITY      CONFIG_UART4_PARITY
#  define CONSOLE_2STOP       CONFIG_UART4_2STOP
#  ifdef BOARD_UART4_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART4_TX_GPIO
#  endif
#  ifdef BOARD_UART4_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART4_RX_GPIO
#  endif
#elif defined(CONFIG_UART5_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART5)
#  define HAVE_CONSOLE        1
#  define CONSOLE_BASE        UM324XF_UART5_BASE
#  define CONSOLE_BAUD        CONFIG_UART5_BAUD
#  define CONSOLE_BITS        CONFIG_UART5_BITS
#  define CONSOLE_PARITY      CONFIG_UART5_PARITY
#  define CONSOLE_2STOP       CONFIG_UART5_2STOP
#  ifdef BOARD_UART5_TX_GPIO
#    define CONSOLE_TX_GPIO   BOARD_UART5_TX_GPIO
#  endif
#  ifdef BOARD_UART5_RX_GPIO
#    define CONSOLE_RX_GPIO   BOARD_UART5_RX_GPIO
#  endif
#else
#  undef HAVE_CONSOLE
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void um324xf_uart_enable_clk(uintptr_t base)
{
  switch (base)
    {
      case UM324XF_UART0_BASE:
        modifyreg32(UM324XF_RCM_APB2CKENR, 0, RCM_APB2_UART0);
        break;
      case UM324XF_UART1_BASE:
        modifyreg32(UM324XF_RCM_APB0CKENR, 0, RCM_APB0_UART1);
        break;
      case UM324XF_UART2_BASE:
        modifyreg32(UM324XF_RCM_APB1CKENR, 0, RCM_APB1_UART2);
        break;
      case UM324XF_UART3_BASE:
        modifyreg32(UM324XF_RCM_APB1CKENR, 0, RCM_APB1_UART3);
        break;
      case UM324XF_UART4_BASE:
        modifyreg32(UM324XF_RCM_APB1CKENR, 0, RCM_APB1_UART4);
        break;
      case UM324XF_UART5_BASE:
        modifyreg32(UM324XF_RCM_APB1CKENR, 0, RCM_APB1_UART5);
        break;
      default:
        break;
    }
}

static bool um324xf_uart_wait_not_busy(uintptr_t base, bool reset_fifo)
{
  uint32_t timeout = 100000u;

  while ((getreg32(base + UM324XF_UART_USR_OFFSET) & UART_USR_BUSY) != 0)
    {
      if (--timeout == 0)
        {
          uint32_t mcr;

          if (!reset_fifo)
            {
              return false;
            }

          /* Force idle via internal loopback + FIFO reset */

          mcr = getreg32(base + UM324XF_UART_MCR_OFFSET);
          putreg32(mcr | UART_MCR_LB, base + UM324XF_UART_MCR_OFFSET);
          putreg32(UART_FCR_FIFOE | UART_FCR_RFIFOR | UART_FCR_XFIFOR,
                   base + UM324XF_UART_FCR_OFFSET);
          (void)getreg32(base + UM324XF_UART_RBR_OFFSET);
          (void)getreg32(base + UM324XF_UART_USR_OFFSET);
          putreg32(mcr, base + UM324XF_UART_MCR_OFFSET);

          return (getreg32(base + UM324XF_UART_USR_OFFSET) &
                  UART_USR_BUSY) == 0;
        }
    }

  return true;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: um324xf_uart_clkfreq
 *
 * Description:
 *   Return APB kernel clock frequency for UART0..UART5:
 *     UART0 -> PCLK2 (336 MHz)
 *     UART1 -> PCLK0 (168 MHz)
 *     UART2..5 -> PCLK1 (336 MHz)
 *
 ****************************************************************************/

uint32_t um324xf_uart_clkfreq(uintptr_t base)
{
  if (base == UM324XF_UART0_BASE)
    {
      return um324xf_get_pclk2();
    }
  else if (base == UM324XF_UART1_BASE)
    {
      return um324xf_get_pclk0();
    }

  return um324xf_get_pclk1();
}

/****************************************************************************
 * Name: um324xf_uart_configure
 *
 * Description:
 *   Configure DesignWare 16550 UART baud rate (including 6-bit /64 DLF
 *   fractional divisor), framing, FIFOs, and optional hardware RTS/CTS.
 *
 ****************************************************************************/

int um324xf_uart_configure(uintptr_t base, uint32_t baud, uint32_t parity,
                           uint32_t nbits, bool stop2, bool hwflow,
                           bool reset_fifo)
{
  irqstate_t flags;
  uint64_t div64;
  uint32_t pclk;
  uint32_t dl;
  uint32_t dlf;
  uint32_t lcr = 0;
  uint32_t fcr = UART_FCR_FIFOE | UART_FCR_RT_8;
  int attempt;

  if (baud == 0)
    {
      return -EINVAL;
    }

  um324xf_uart_enable_clk(base);
  pclk = um324xf_uart_clkfreq(base);

  /* Divisor in 1/64ths: (pclk / (16 * baud)) * 64 = (pclk * 4) / baud */

  div64 = (((uint64_t)pclk * 4ull) + (baud / 2u)) / baud;
  dl    = (uint32_t)(div64 >> 6);
  dlf   = (uint32_t)(div64 & 0x3full);
  if (dl == 0 || dl > 0xffffu)
    {
      return -EINVAL;
    }

  /* Build LCR framing bits */

  switch (nbits)
    {
      case 5:
        lcr |= UART_LCR_DLS_5B;
        break;
      case 6:
        lcr |= UART_LCR_DLS_6B;
        break;
      case 7:
        lcr |= UART_LCR_DLS_7B;
        break;
      case 8:
      default:
        lcr |= UART_LCR_DLS_8B;
        break;
    }

  if (stop2)
    {
      lcr |= UART_LCR_STOP;
    }

  if (parity == 1)
    {
      lcr |= UART_LCR_PEN;
    }
  else if (parity == 2)
    {
      lcr |= (UART_LCR_PEN | UART_LCR_EPS);
    }

  if (reset_fifo)
    {
      fcr |= (UART_FCR_RFIFOR | UART_FCR_XFIFOR);
    }

  /* Poll USR.BUSY outside the critical section so other UART interrupts
   * remain unmasked, then verify idle in O(1) inside a short critical
   * section around the DLAB=1 divisor-latch window.
   */

  for (attempt = 0; attempt < 3; attempt++)
    {
      if (!um324xf_uart_wait_not_busy(base, reset_fifo))
        {
          return -EBUSY;
        }

      flags = enter_critical_section();

      if ((getreg32(base + UM324XF_UART_USR_OFFSET) & UART_USR_BUSY) != 0)
        {
          leave_critical_section(flags);
          continue;
        }

      /* Disable UART interrupts while reprogramming divisor latches */

      putreg32(0, base + UM324XF_UART_IER_OFFSET);

      /* Configure 9-bit extension in LCRE while USR.BUSY == 0 */

      putreg32((nbits == 9) ? UART_LCRE_DLS_E : 0u,
               base + UM324XF_UART_LCRE_OFFSET);

      if ((getreg32(base + UM324XF_UART_USR_OFFSET) & UART_USR_BUSY) != 0)
        {
          leave_critical_section(flags);
          continue;
        }

      /* Write DLF before latching DLL/DLH under LCR.DLAB = 1 */

      putreg32(dlf, base + UM324XF_UART_DLF_OFFSET);
      putreg32(lcr | UART_LCR_DLAB, base + UM324XF_UART_LCR_OFFSET);
      putreg32(dl & 0xffu, base + UM324XF_UART_DLL_OFFSET);
      putreg32((dl >> 8) & 0xffu, base + UM324XF_UART_DLH_OFFSET);

      /* Clear DLAB and apply final line framing */

      putreg32(lcr, base + UM324XF_UART_LCR_OFFSET);

      /* Enable 16-byte RX/TX FIFOs; only reset FIFOs during initial setup */

      putreg32(fcr, base + UM324XF_UART_FCR_OFFSET);

      /* Configure hardware auto-flow control if requested */

      putreg32(hwflow ? (UART_MCR_AFCE | UART_MCR_RTS) : 0u,
               base + UM324XF_UART_MCR_OFFSET);

      /* Clear any latent busy/line status */

      (void)getreg32(base + UM324XF_UART_USR_OFFSET);
      (void)getreg32(base + UM324XF_UART_LSR_OFFSET);

      leave_critical_section(flags);
      return OK;
    }

  return -EBUSY;
}

/****************************************************************************
 * Name: um324xf_lowsetup
 ****************************************************************************/

void um324xf_lowsetup(void)
{
#ifdef HAVE_CONSOLE
#  ifdef CONSOLE_TX_GPIO
  if (CONSOLE_TX_GPIO != 0)
    {
      um324xf_configgpio(CONSOLE_TX_GPIO);
    }

#  endif
#  ifdef CONSOLE_RX_GPIO
  if (CONSOLE_RX_GPIO != 0)
    {
      um324xf_configgpio(CONSOLE_RX_GPIO);
    }

#  endif
  (void)um324xf_uart_configure(CONSOLE_BASE, CONSOLE_BAUD, CONSOLE_PARITY,
                               CONSOLE_BITS, CONSOLE_2STOP != 0, false,
                               true);
#endif
}

/****************************************************************************
 * Name: arm_lowputc
 ****************************************************************************/

void arm_lowputc(char ch)
{
#ifdef HAVE_CONSOLE
  uint32_t timeout = 200000u;

  while ((getreg32(CONSOLE_BASE + UM324XF_UART_LSR_OFFSET) &
          UART_LSR_THRE) == 0)
    {
      if (--timeout == 0)
        {
          break;
        }
    }

  putreg32((uint32_t)ch & 0xffu, CONSOLE_BASE + UM324XF_UART_THR_OFFSET);
#else
  UNUSED(ch);
#endif
}
