/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_lowputc.c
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

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_config.h"
#include "gd32h7_gpio.h"
#include "gd32h7_lowputc.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_usart.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Console parameters.  The kernel clock of USART0/1/2/5 is selected in
 * RCU_CFG1/CFG4 and is the APB clock after reset (RCU_USARTSEL_APB), which
 * this port keeps.  UART3/4/6/7 always run from the APB1 clock.
 */

#if defined(CONSOLE_USART0)
#  define CONSOLE_BASE     GD32H7_USART0_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK2_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_USART0_BAUD
#elif defined(CONSOLE_USART1)
#  define CONSOLE_BASE     GD32H7_USART1_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_USART1_BAUD
#elif defined(CONSOLE_USART2)
#  define CONSOLE_BASE     GD32H7_USART2_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_USART2_BAUD
#elif defined(CONSOLE_UART3)
#  define CONSOLE_BASE     GD32H7_UART3_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_UART3_BAUD
#elif defined(CONSOLE_UART4)
#  define CONSOLE_BASE     GD32H7_UART4_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_UART4_BAUD
#elif defined(CONSOLE_USART5)
#  define CONSOLE_BASE     GD32H7_USART5_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK2_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_USART5_BAUD
#elif defined(CONSOLE_UART6)
#  define CONSOLE_BASE     GD32H7_UART6_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_UART6_BAUD
#elif defined(CONSOLE_UART7)
#  define CONSOLE_BASE     GD32H7_UART7_BASE
#  define CONSOLE_CLOCK    BOARD_PCLK1_FREQUENCY
#  define CONSOLE_BAUD     CONFIG_UART7_BAUD
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_usart_configure
 *
 * Description:
 *   Configure a U(S)ART for 8N1 at the given baud rate, oversampling by 16,
 *   and enable it with the transmitter and the receiver.
 *
 ****************************************************************************/

void gd32h7_usart_configure(uintptr_t base, uint32_t clock, uint32_t baud)
{
  putreg32(0, base + GD32H7_USART_CTL0_OFFSET);
  putreg32(0, base + GD32H7_USART_CTL1_OFFSET);
  putreg32(0, base + GD32H7_USART_CTL2_OFFSET);
  putreg32((clock + baud / 2) / baud, base + GD32H7_USART_BAUD_OFFSET);
  putreg32(USART_CTL0_UEN | USART_CTL0_TEN | USART_CTL0_REN,
           base + GD32H7_USART_CTL0_OFFSET);
}

/****************************************************************************
 * Name: gd32h7_lowsetup
 *
 * Description:
 *   Enable the clock and configure the pins of the enabled U(S)ARTs, then
 *   set up the console.  The pins come from board.h (GPIO_<name>_TX/RX,
 *   and GPIO_<name>_DE for a port in RS485 mode, held at its inactive
 *   level until the port is opened).
 *
 ****************************************************************************/

void gd32h7_lowsetup(void)
{
#ifdef CONFIG_GD32H7_USART0
  modifyreg32(GD32H7_RCU_APB2EN, 0, RCU_APB2EN_USART0EN);
  gd32_gpio_config(GPIO_USART0_TX);
  gd32_gpio_config(GPIO_USART0_RX);
#  ifdef CONFIG_USART0_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_USART0_DE,
                                CONFIG_USART0_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_USART1
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_USART1EN);
  gd32_gpio_config(GPIO_USART1_TX);
  gd32_gpio_config(GPIO_USART1_RX);
#  ifdef CONFIG_USART1_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_USART1_DE,
                                CONFIG_USART1_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_USART2
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_USART2EN);
  gd32_gpio_config(GPIO_USART2_TX);
  gd32_gpio_config(GPIO_USART2_RX);
#  ifdef CONFIG_USART2_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_USART2_DE,
                                CONFIG_USART2_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_UART3
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_UART3EN);
  gd32_gpio_config(GPIO_UART3_TX);
  gd32_gpio_config(GPIO_UART3_RX);
#  ifdef CONFIG_UART3_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_UART3_DE,
                                CONFIG_UART3_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_UART4
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_UART4EN);
  gd32_gpio_config(GPIO_UART4_TX);
  gd32_gpio_config(GPIO_UART4_RX);
#  ifdef CONFIG_UART4_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_UART4_DE,
                                CONFIG_UART4_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_USART5
  modifyreg32(GD32H7_RCU_APB2EN, 0, RCU_APB2EN_USART5EN);
  gd32_gpio_config(GPIO_USART5_TX);
  gd32_gpio_config(GPIO_USART5_RX);
#  ifdef CONFIG_USART5_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_USART5_DE,
                                CONFIG_USART5_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_UART6
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_UART6EN);
  gd32_gpio_config(GPIO_UART6_TX);
  gd32_gpio_config(GPIO_UART6_RX);
#  ifdef CONFIG_UART6_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_UART6_DE,
                                CONFIG_UART6_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef CONFIG_GD32H7_UART7
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_UART7EN);
  gd32_gpio_config(GPIO_UART7_TX);
  gd32_gpio_config(GPIO_UART7_RX);
#  ifdef CONFIG_UART7_RS485
  gd32_gpio_config(GD32_DE_IDLE(GPIO_UART7_DE,
                                CONFIG_UART7_RS485_DIR_POLARITY));
#  endif
#endif

#ifdef HAVE_SERIAL_CONSOLE
  gd32h7_usart_configure(CONSOLE_BASE, CONSOLE_CLOCK, CONSOLE_BAUD);
#endif
}

/****************************************************************************
 * Name: arm_lowputc
 *
 * Description:
 *   Output one byte on the serial console
 *
 ****************************************************************************/

void arm_lowputc(char ch)
{
#ifdef HAVE_SERIAL_CONSOLE
  while ((getreg32(CONSOLE_BASE + GD32H7_USART_STAT_OFFSET) &
          USART_STAT_TBE) == 0)
    {
    }

  putreg32((uint32_t)ch, CONSOLE_BASE + GD32H7_USART_TDATA_OFFSET);
#endif
}
