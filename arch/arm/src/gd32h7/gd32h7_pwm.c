/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pwm.c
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
#include <inttypes.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/timers/pwm.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_pwm.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_PWM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of output channels (CH0..CH3) of a timer */

#define GD32_PWM_CHAN_MAX      4

/* Output pin of each channel.  A channel that is not enabled in Kconfig
 * has no pin (0) and is refused by pwm_start().
 */

#ifdef CONFIG_GD32H7_TIMER0_CH0
#  ifndef GPIO_TIMER0_CH0OUT
#    error "CONFIG_GD32H7_TIMER0_CH0 needs GPIO_TIMER0_CH0OUT in board.h"
#  endif
#  define PWM_TIMER0_CH0_PIN  GPIO_TIMER0_CH0OUT
#else
#  define PWM_TIMER0_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH1
#  ifndef GPIO_TIMER0_CH1OUT
#    error "CONFIG_GD32H7_TIMER0_CH1 needs GPIO_TIMER0_CH1OUT in board.h"
#  endif
#  define PWM_TIMER0_CH1_PIN  GPIO_TIMER0_CH1OUT
#else
#  define PWM_TIMER0_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH2
#  ifndef GPIO_TIMER0_CH2OUT
#    error "CONFIG_GD32H7_TIMER0_CH2 needs GPIO_TIMER0_CH2OUT in board.h"
#  endif
#  define PWM_TIMER0_CH2_PIN  GPIO_TIMER0_CH2OUT
#else
#  define PWM_TIMER0_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH3
#  ifndef GPIO_TIMER0_CH3OUT
#    error "CONFIG_GD32H7_TIMER0_CH3 needs GPIO_TIMER0_CH3OUT in board.h"
#  endif
#  define PWM_TIMER0_CH3_PIN  GPIO_TIMER0_CH3OUT
#else
#  define PWM_TIMER0_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER1_CH0
#  ifndef GPIO_TIMER1_CH0OUT
#    error "CONFIG_GD32H7_TIMER1_CH0 needs GPIO_TIMER1_CH0OUT in board.h"
#  endif
#  define PWM_TIMER1_CH0_PIN  GPIO_TIMER1_CH0OUT
#else
#  define PWM_TIMER1_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH1
#  ifndef GPIO_TIMER1_CH1OUT
#    error "CONFIG_GD32H7_TIMER1_CH1 needs GPIO_TIMER1_CH1OUT in board.h"
#  endif
#  define PWM_TIMER1_CH1_PIN  GPIO_TIMER1_CH1OUT
#else
#  define PWM_TIMER1_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH2
#  ifndef GPIO_TIMER1_CH2OUT
#    error "CONFIG_GD32H7_TIMER1_CH2 needs GPIO_TIMER1_CH2OUT in board.h"
#  endif
#  define PWM_TIMER1_CH2_PIN  GPIO_TIMER1_CH2OUT
#else
#  define PWM_TIMER1_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH3
#  ifndef GPIO_TIMER1_CH3OUT
#    error "CONFIG_GD32H7_TIMER1_CH3 needs GPIO_TIMER1_CH3OUT in board.h"
#  endif
#  define PWM_TIMER1_CH3_PIN  GPIO_TIMER1_CH3OUT
#else
#  define PWM_TIMER1_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER2_CH0
#  ifndef GPIO_TIMER2_CH0OUT
#    error "CONFIG_GD32H7_TIMER2_CH0 needs GPIO_TIMER2_CH0OUT in board.h"
#  endif
#  define PWM_TIMER2_CH0_PIN  GPIO_TIMER2_CH0OUT
#else
#  define PWM_TIMER2_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH1
#  ifndef GPIO_TIMER2_CH1OUT
#    error "CONFIG_GD32H7_TIMER2_CH1 needs GPIO_TIMER2_CH1OUT in board.h"
#  endif
#  define PWM_TIMER2_CH1_PIN  GPIO_TIMER2_CH1OUT
#else
#  define PWM_TIMER2_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH2
#  ifndef GPIO_TIMER2_CH2OUT
#    error "CONFIG_GD32H7_TIMER2_CH2 needs GPIO_TIMER2_CH2OUT in board.h"
#  endif
#  define PWM_TIMER2_CH2_PIN  GPIO_TIMER2_CH2OUT
#else
#  define PWM_TIMER2_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH3
#  ifndef GPIO_TIMER2_CH3OUT
#    error "CONFIG_GD32H7_TIMER2_CH3 needs GPIO_TIMER2_CH3OUT in board.h"
#  endif
#  define PWM_TIMER2_CH3_PIN  GPIO_TIMER2_CH3OUT
#else
#  define PWM_TIMER2_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER3_CH0
#  ifndef GPIO_TIMER3_CH0OUT
#    error "CONFIG_GD32H7_TIMER3_CH0 needs GPIO_TIMER3_CH0OUT in board.h"
#  endif
#  define PWM_TIMER3_CH0_PIN  GPIO_TIMER3_CH0OUT
#else
#  define PWM_TIMER3_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH1
#  ifndef GPIO_TIMER3_CH1OUT
#    error "CONFIG_GD32H7_TIMER3_CH1 needs GPIO_TIMER3_CH1OUT in board.h"
#  endif
#  define PWM_TIMER3_CH1_PIN  GPIO_TIMER3_CH1OUT
#else
#  define PWM_TIMER3_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH2
#  ifndef GPIO_TIMER3_CH2OUT
#    error "CONFIG_GD32H7_TIMER3_CH2 needs GPIO_TIMER3_CH2OUT in board.h"
#  endif
#  define PWM_TIMER3_CH2_PIN  GPIO_TIMER3_CH2OUT
#else
#  define PWM_TIMER3_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH3
#  ifndef GPIO_TIMER3_CH3OUT
#    error "CONFIG_GD32H7_TIMER3_CH3 needs GPIO_TIMER3_CH3OUT in board.h"
#  endif
#  define PWM_TIMER3_CH3_PIN  GPIO_TIMER3_CH3OUT
#else
#  define PWM_TIMER3_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER4_CH0
#  ifndef GPIO_TIMER4_CH0OUT
#    error "CONFIG_GD32H7_TIMER4_CH0 needs GPIO_TIMER4_CH0OUT in board.h"
#  endif
#  define PWM_TIMER4_CH0_PIN  GPIO_TIMER4_CH0OUT
#else
#  define PWM_TIMER4_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH1
#  ifndef GPIO_TIMER4_CH1OUT
#    error "CONFIG_GD32H7_TIMER4_CH1 needs GPIO_TIMER4_CH1OUT in board.h"
#  endif
#  define PWM_TIMER4_CH1_PIN  GPIO_TIMER4_CH1OUT
#else
#  define PWM_TIMER4_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH2
#  ifndef GPIO_TIMER4_CH2OUT
#    error "CONFIG_GD32H7_TIMER4_CH2 needs GPIO_TIMER4_CH2OUT in board.h"
#  endif
#  define PWM_TIMER4_CH2_PIN  GPIO_TIMER4_CH2OUT
#else
#  define PWM_TIMER4_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH3
#  ifndef GPIO_TIMER4_CH3OUT
#    error "CONFIG_GD32H7_TIMER4_CH3 needs GPIO_TIMER4_CH3OUT in board.h"
#  endif
#  define PWM_TIMER4_CH3_PIN  GPIO_TIMER4_CH3OUT
#else
#  define PWM_TIMER4_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER7_CH0
#  ifndef GPIO_TIMER7_CH0OUT
#    error "CONFIG_GD32H7_TIMER7_CH0 needs GPIO_TIMER7_CH0OUT in board.h"
#  endif
#  define PWM_TIMER7_CH0_PIN  GPIO_TIMER7_CH0OUT
#else
#  define PWM_TIMER7_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH1
#  ifndef GPIO_TIMER7_CH1OUT
#    error "CONFIG_GD32H7_TIMER7_CH1 needs GPIO_TIMER7_CH1OUT in board.h"
#  endif
#  define PWM_TIMER7_CH1_PIN  GPIO_TIMER7_CH1OUT
#else
#  define PWM_TIMER7_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH2
#  ifndef GPIO_TIMER7_CH2OUT
#    error "CONFIG_GD32H7_TIMER7_CH2 needs GPIO_TIMER7_CH2OUT in board.h"
#  endif
#  define PWM_TIMER7_CH2_PIN  GPIO_TIMER7_CH2OUT
#else
#  define PWM_TIMER7_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH3
#  ifndef GPIO_TIMER7_CH3OUT
#    error "CONFIG_GD32H7_TIMER7_CH3 needs GPIO_TIMER7_CH3OUT in board.h"
#  endif
#  define PWM_TIMER7_CH3_PIN  GPIO_TIMER7_CH3OUT
#else
#  define PWM_TIMER7_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER14_CH0
#  ifndef GPIO_TIMER14_CH0OUT
#    error "CONFIG_GD32H7_TIMER14_CH0 needs GPIO_TIMER14_CH0OUT in board.h"
#  endif
#  define PWM_TIMER14_CH0_PIN  GPIO_TIMER14_CH0OUT
#else
#  define PWM_TIMER14_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER14_CH1
#  ifndef GPIO_TIMER14_CH1OUT
#    error "CONFIG_GD32H7_TIMER14_CH1 needs GPIO_TIMER14_CH1OUT in board.h"
#  endif
#  define PWM_TIMER14_CH1_PIN  GPIO_TIMER14_CH1OUT
#else
#  define PWM_TIMER14_CH1_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER15_CH0
#  ifndef GPIO_TIMER15_CH0OUT
#    error "CONFIG_GD32H7_TIMER15_CH0 needs GPIO_TIMER15_CH0OUT in board.h"
#  endif
#  define PWM_TIMER15_CH0_PIN  GPIO_TIMER15_CH0OUT
#else
#  define PWM_TIMER15_CH0_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER16_CH0
#  ifndef GPIO_TIMER16_CH0OUT
#    error "CONFIG_GD32H7_TIMER16_CH0 needs GPIO_TIMER16_CH0OUT in board.h"
#  endif
#  define PWM_TIMER16_CH0_PIN  GPIO_TIMER16_CH0OUT
#else
#  define PWM_TIMER16_CH0_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER22_CH0
#  ifndef GPIO_TIMER22_CH0OUT
#    error "CONFIG_GD32H7_TIMER22_CH0 needs GPIO_TIMER22_CH0OUT in board.h"
#  endif
#  define PWM_TIMER22_CH0_PIN  GPIO_TIMER22_CH0OUT
#else
#  define PWM_TIMER22_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER22_CH1
#  ifndef GPIO_TIMER22_CH1OUT
#    error "CONFIG_GD32H7_TIMER22_CH1 needs GPIO_TIMER22_CH1OUT in board.h"
#  endif
#  define PWM_TIMER22_CH1_PIN  GPIO_TIMER22_CH1OUT
#else
#  define PWM_TIMER22_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER22_CH2
#  ifndef GPIO_TIMER22_CH2OUT
#    error "CONFIG_GD32H7_TIMER22_CH2 needs GPIO_TIMER22_CH2OUT in board.h"
#  endif
#  define PWM_TIMER22_CH2_PIN  GPIO_TIMER22_CH2OUT
#else
#  define PWM_TIMER22_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER22_CH3
#  ifndef GPIO_TIMER22_CH3OUT
#    error "CONFIG_GD32H7_TIMER22_CH3 needs GPIO_TIMER22_CH3OUT in board.h"
#  endif
#  define PWM_TIMER22_CH3_PIN  GPIO_TIMER22_CH3OUT
#else
#  define PWM_TIMER22_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER23_CH0
#  ifndef GPIO_TIMER23_CH0OUT
#    error "CONFIG_GD32H7_TIMER23_CH0 needs GPIO_TIMER23_CH0OUT in board.h"
#  endif
#  define PWM_TIMER23_CH0_PIN  GPIO_TIMER23_CH0OUT
#else
#  define PWM_TIMER23_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER23_CH1
#  ifndef GPIO_TIMER23_CH1OUT
#    error "CONFIG_GD32H7_TIMER23_CH1 needs GPIO_TIMER23_CH1OUT in board.h"
#  endif
#  define PWM_TIMER23_CH1_PIN  GPIO_TIMER23_CH1OUT
#else
#  define PWM_TIMER23_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER23_CH2
#  ifndef GPIO_TIMER23_CH2OUT
#    error "CONFIG_GD32H7_TIMER23_CH2 needs GPIO_TIMER23_CH2OUT in board.h"
#  endif
#  define PWM_TIMER23_CH2_PIN  GPIO_TIMER23_CH2OUT
#else
#  define PWM_TIMER23_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER23_CH3
#  ifndef GPIO_TIMER23_CH3OUT
#    error "CONFIG_GD32H7_TIMER23_CH3 needs GPIO_TIMER23_CH3OUT in board.h"
#  endif
#  define PWM_TIMER23_CH3_PIN  GPIO_TIMER23_CH3OUT
#else
#  define PWM_TIMER23_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER30_CH0
#  ifndef GPIO_TIMER30_CH0OUT
#    error "CONFIG_GD32H7_TIMER30_CH0 needs GPIO_TIMER30_CH0OUT in board.h"
#  endif
#  define PWM_TIMER30_CH0_PIN  GPIO_TIMER30_CH0OUT
#else
#  define PWM_TIMER30_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER30_CH1
#  ifndef GPIO_TIMER30_CH1OUT
#    error "CONFIG_GD32H7_TIMER30_CH1 needs GPIO_TIMER30_CH1OUT in board.h"
#  endif
#  define PWM_TIMER30_CH1_PIN  GPIO_TIMER30_CH1OUT
#else
#  define PWM_TIMER30_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER30_CH2
#  ifndef GPIO_TIMER30_CH2OUT
#    error "CONFIG_GD32H7_TIMER30_CH2 needs GPIO_TIMER30_CH2OUT in board.h"
#  endif
#  define PWM_TIMER30_CH2_PIN  GPIO_TIMER30_CH2OUT
#else
#  define PWM_TIMER30_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER30_CH3
#  ifndef GPIO_TIMER30_CH3OUT
#    error "CONFIG_GD32H7_TIMER30_CH3 needs GPIO_TIMER30_CH3OUT in board.h"
#  endif
#  define PWM_TIMER30_CH3_PIN  GPIO_TIMER30_CH3OUT
#else
#  define PWM_TIMER30_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER31_CH0
#  ifndef GPIO_TIMER31_CH0OUT
#    error "CONFIG_GD32H7_TIMER31_CH0 needs GPIO_TIMER31_CH0OUT in board.h"
#  endif
#  define PWM_TIMER31_CH0_PIN  GPIO_TIMER31_CH0OUT
#else
#  define PWM_TIMER31_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER31_CH1
#  ifndef GPIO_TIMER31_CH1OUT
#    error "CONFIG_GD32H7_TIMER31_CH1 needs GPIO_TIMER31_CH1OUT in board.h"
#  endif
#  define PWM_TIMER31_CH1_PIN  GPIO_TIMER31_CH1OUT
#else
#  define PWM_TIMER31_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER31_CH2
#  ifndef GPIO_TIMER31_CH2OUT
#    error "CONFIG_GD32H7_TIMER31_CH2 needs GPIO_TIMER31_CH2OUT in board.h"
#  endif
#  define PWM_TIMER31_CH2_PIN  GPIO_TIMER31_CH2OUT
#else
#  define PWM_TIMER31_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER31_CH3
#  ifndef GPIO_TIMER31_CH3OUT
#    error "CONFIG_GD32H7_TIMER31_CH3 needs GPIO_TIMER31_CH3OUT in board.h"
#  endif
#  define PWM_TIMER31_CH3_PIN  GPIO_TIMER31_CH3OUT
#else
#  define PWM_TIMER31_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER40_CH0
#  ifndef GPIO_TIMER40_CH0OUT
#    error "CONFIG_GD32H7_TIMER40_CH0 needs GPIO_TIMER40_CH0OUT in board.h"
#  endif
#  define PWM_TIMER40_CH0_PIN  GPIO_TIMER40_CH0OUT
#else
#  define PWM_TIMER40_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER40_CH1
#  ifndef GPIO_TIMER40_CH1OUT
#    error "CONFIG_GD32H7_TIMER40_CH1 needs GPIO_TIMER40_CH1OUT in board.h"
#  endif
#  define PWM_TIMER40_CH1_PIN  GPIO_TIMER40_CH1OUT
#else
#  define PWM_TIMER40_CH1_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER41_CH0
#  ifndef GPIO_TIMER41_CH0OUT
#    error "CONFIG_GD32H7_TIMER41_CH0 needs GPIO_TIMER41_CH0OUT in board.h"
#  endif
#  define PWM_TIMER41_CH0_PIN  GPIO_TIMER41_CH0OUT
#else
#  define PWM_TIMER41_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER41_CH1
#  ifndef GPIO_TIMER41_CH1OUT
#    error "CONFIG_GD32H7_TIMER41_CH1 needs GPIO_TIMER41_CH1OUT in board.h"
#  endif
#  define PWM_TIMER41_CH1_PIN  GPIO_TIMER41_CH1OUT
#else
#  define PWM_TIMER41_CH1_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER42_CH0
#  ifndef GPIO_TIMER42_CH0OUT
#    error "CONFIG_GD32H7_TIMER42_CH0 needs GPIO_TIMER42_CH0OUT in board.h"
#  endif
#  define PWM_TIMER42_CH0_PIN  GPIO_TIMER42_CH0OUT
#else
#  define PWM_TIMER42_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER42_CH1
#  ifndef GPIO_TIMER42_CH1OUT
#    error "CONFIG_GD32H7_TIMER42_CH1 needs GPIO_TIMER42_CH1OUT in board.h"
#  endif
#  define PWM_TIMER42_CH1_PIN  GPIO_TIMER42_CH1OUT
#else
#  define PWM_TIMER42_CH1_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER43_CH0
#  ifndef GPIO_TIMER43_CH0OUT
#    error "CONFIG_GD32H7_TIMER43_CH0 needs GPIO_TIMER43_CH0OUT in board.h"
#  endif
#  define PWM_TIMER43_CH0_PIN  GPIO_TIMER43_CH0OUT
#else
#  define PWM_TIMER43_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER43_CH1
#  ifndef GPIO_TIMER43_CH1OUT
#    error "CONFIG_GD32H7_TIMER43_CH1 needs GPIO_TIMER43_CH1OUT in board.h"
#  endif
#  define PWM_TIMER43_CH1_PIN  GPIO_TIMER43_CH1OUT
#else
#  define PWM_TIMER43_CH1_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER44_CH0
#  ifndef GPIO_TIMER44_CH0OUT
#    error "CONFIG_GD32H7_TIMER44_CH0 needs GPIO_TIMER44_CH0OUT in board.h"
#  endif
#  define PWM_TIMER44_CH0_PIN  GPIO_TIMER44_CH0OUT
#else
#  define PWM_TIMER44_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER44_CH1
#  ifndef GPIO_TIMER44_CH1OUT
#    error "CONFIG_GD32H7_TIMER44_CH1 needs GPIO_TIMER44_CH1OUT in board.h"
#  endif
#  define PWM_TIMER44_CH1_PIN  GPIO_TIMER44_CH1OUT
#else
#  define PWM_TIMER44_CH1_PIN  0
#endif

/* Break: BREAK0 from the BRKIN0 pin, outputs at their inactive level
 * while CCHP_POEN is clear (IOS) and while a channel is disabled (ROS).
 */

#define PWM_BRKCCHP  (TIMER_CCHP_BRK0EN | TIMER_CCHP_IOS | TIMER_CCHP_ROS)

/* Complementary output pin (MCHm) of each channel, dead time and break
 * input of the timers that have them.  An output that is not enabled in
 * Kconfig has no pin (0) and stays off.
 */

#ifdef CONFIG_GD32H7_TIMER0_MCH0
#  ifndef GPIO_TIMER0_MCH0OUT
#    error "CONFIG_GD32H7_TIMER0_MCH0 needs GPIO_TIMER0_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER0_MCH0_PIN  GPIO_TIMER0_MCH0OUT
#else
#  define PWM_TIMER0_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_MCH1
#  ifndef GPIO_TIMER0_MCH1OUT
#    error "CONFIG_GD32H7_TIMER0_MCH1 needs GPIO_TIMER0_MCH1OUT in board.h"
#  endif
#  define PWM_TIMER0_MCH1_PIN  GPIO_TIMER0_MCH1OUT
#else
#  define PWM_TIMER0_MCH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_MCH2
#  ifndef GPIO_TIMER0_MCH2OUT
#    error "CONFIG_GD32H7_TIMER0_MCH2 needs GPIO_TIMER0_MCH2OUT in board.h"
#  endif
#  define PWM_TIMER0_MCH2_PIN  GPIO_TIMER0_MCH2OUT
#else
#  define PWM_TIMER0_MCH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_MCH3
#  ifndef GPIO_TIMER0_MCH3OUT
#    error "CONFIG_GD32H7_TIMER0_MCH3 needs GPIO_TIMER0_MCH3OUT in board.h"
#  endif
#  define PWM_TIMER0_MCH3_PIN  GPIO_TIMER0_MCH3OUT
#else
#  define PWM_TIMER0_MCH3_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_DEADTIME
#  define PWM_TIMER0_DEADTIME  CONFIG_GD32H7_TIMER0_DEADTIME
#else
#  define PWM_TIMER0_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_BREAK
#  ifndef GPIO_TIMER0_BRKIN0
#    error "CONFIG_GD32H7_TIMER0_BREAK needs GPIO_TIMER0_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER0_BRKPIN  GPIO_TIMER0_BRKIN0
#  define PWM_TIMER0_BRKCCHP (PWM_BRKCCHP | PWM_TIMER0_BRKP | \
                               PWM_TIMER0_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER0_BREAK_HIGH
#    define PWM_TIMER0_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER0_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER0_BREAK_AUTO
#    define PWM_TIMER0_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER0_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER0_BRKPIN  0
#  define PWM_TIMER0_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER7_MCH0
#  ifndef GPIO_TIMER7_MCH0OUT
#    error "CONFIG_GD32H7_TIMER7_MCH0 needs GPIO_TIMER7_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER7_MCH0_PIN  GPIO_TIMER7_MCH0OUT
#else
#  define PWM_TIMER7_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_MCH1
#  ifndef GPIO_TIMER7_MCH1OUT
#    error "CONFIG_GD32H7_TIMER7_MCH1 needs GPIO_TIMER7_MCH1OUT in board.h"
#  endif
#  define PWM_TIMER7_MCH1_PIN  GPIO_TIMER7_MCH1OUT
#else
#  define PWM_TIMER7_MCH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_MCH2
#  ifndef GPIO_TIMER7_MCH2OUT
#    error "CONFIG_GD32H7_TIMER7_MCH2 needs GPIO_TIMER7_MCH2OUT in board.h"
#  endif
#  define PWM_TIMER7_MCH2_PIN  GPIO_TIMER7_MCH2OUT
#else
#  define PWM_TIMER7_MCH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_MCH3
#  ifndef GPIO_TIMER7_MCH3OUT
#    error "CONFIG_GD32H7_TIMER7_MCH3 needs GPIO_TIMER7_MCH3OUT in board.h"
#  endif
#  define PWM_TIMER7_MCH3_PIN  GPIO_TIMER7_MCH3OUT
#else
#  define PWM_TIMER7_MCH3_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_DEADTIME
#  define PWM_TIMER7_DEADTIME  CONFIG_GD32H7_TIMER7_DEADTIME
#else
#  define PWM_TIMER7_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_BREAK
#  ifndef GPIO_TIMER7_BRKIN0
#    error "CONFIG_GD32H7_TIMER7_BREAK needs GPIO_TIMER7_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER7_BRKPIN  GPIO_TIMER7_BRKIN0
#  define PWM_TIMER7_BRKCCHP (PWM_BRKCCHP | PWM_TIMER7_BRKP | \
                               PWM_TIMER7_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER7_BREAK_HIGH
#    define PWM_TIMER7_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER7_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER7_BREAK_AUTO
#    define PWM_TIMER7_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER7_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER7_BRKPIN  0
#  define PWM_TIMER7_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER14_MCH0
#  ifndef GPIO_TIMER14_MCH0OUT
#    error "CONFIG_GD32H7_TIMER14_MCH0 needs GPIO_TIMER14_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER14_MCH0_PIN  GPIO_TIMER14_MCH0OUT
#else
#  define PWM_TIMER14_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER14_DEADTIME
#  define PWM_TIMER14_DEADTIME  CONFIG_GD32H7_TIMER14_DEADTIME
#else
#  define PWM_TIMER14_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER14_BREAK
#  ifndef GPIO_TIMER14_BRKIN0
#    error "CONFIG_GD32H7_TIMER14_BREAK needs GPIO_TIMER14_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER14_BRKPIN  GPIO_TIMER14_BRKIN0
#  define PWM_TIMER14_BRKCCHP (PWM_BRKCCHP | PWM_TIMER14_BRKP | \
                               PWM_TIMER14_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER14_BREAK_HIGH
#    define PWM_TIMER14_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER14_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER14_BREAK_AUTO
#    define PWM_TIMER14_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER14_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER14_BRKPIN  0
#  define PWM_TIMER14_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER15_MCH0
#  ifndef GPIO_TIMER15_MCH0OUT
#    error "CONFIG_GD32H7_TIMER15_MCH0 needs GPIO_TIMER15_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER15_MCH0_PIN  GPIO_TIMER15_MCH0OUT
#else
#  define PWM_TIMER15_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER15_DEADTIME
#  define PWM_TIMER15_DEADTIME  CONFIG_GD32H7_TIMER15_DEADTIME
#else
#  define PWM_TIMER15_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER15_BREAK
#  ifndef GPIO_TIMER15_BRKIN0
#    error "CONFIG_GD32H7_TIMER15_BREAK needs GPIO_TIMER15_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER15_BRKPIN  GPIO_TIMER15_BRKIN0
#  define PWM_TIMER15_BRKCCHP (PWM_BRKCCHP | PWM_TIMER15_BRKP | \
                               PWM_TIMER15_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER15_BREAK_HIGH
#    define PWM_TIMER15_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER15_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER15_BREAK_AUTO
#    define PWM_TIMER15_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER15_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER15_BRKPIN  0
#  define PWM_TIMER15_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER16_MCH0
#  ifndef GPIO_TIMER16_MCH0OUT
#    error "CONFIG_GD32H7_TIMER16_MCH0 needs GPIO_TIMER16_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER16_MCH0_PIN  GPIO_TIMER16_MCH0OUT
#else
#  define PWM_TIMER16_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER16_DEADTIME
#  define PWM_TIMER16_DEADTIME  CONFIG_GD32H7_TIMER16_DEADTIME
#else
#  define PWM_TIMER16_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER16_BREAK
#  ifndef GPIO_TIMER16_BRKIN0
#    error "CONFIG_GD32H7_TIMER16_BREAK needs GPIO_TIMER16_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER16_BRKPIN  GPIO_TIMER16_BRKIN0
#  define PWM_TIMER16_BRKCCHP (PWM_BRKCCHP | PWM_TIMER16_BRKP | \
                               PWM_TIMER16_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER16_BREAK_HIGH
#    define PWM_TIMER16_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER16_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER16_BREAK_AUTO
#    define PWM_TIMER16_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER16_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER16_BRKPIN  0
#  define PWM_TIMER16_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER40_MCH0
#  ifndef GPIO_TIMER40_MCH0OUT
#    error "CONFIG_GD32H7_TIMER40_MCH0 needs GPIO_TIMER40_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER40_MCH0_PIN  GPIO_TIMER40_MCH0OUT
#else
#  define PWM_TIMER40_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER40_DEADTIME
#  define PWM_TIMER40_DEADTIME  CONFIG_GD32H7_TIMER40_DEADTIME
#else
#  define PWM_TIMER40_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER40_BREAK
#  ifndef GPIO_TIMER40_BRKIN0
#    error "CONFIG_GD32H7_TIMER40_BREAK needs GPIO_TIMER40_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER40_BRKPIN  GPIO_TIMER40_BRKIN0
#  define PWM_TIMER40_BRKCCHP (PWM_BRKCCHP | PWM_TIMER40_BRKP | \
                               PWM_TIMER40_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER40_BREAK_HIGH
#    define PWM_TIMER40_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER40_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER40_BREAK_AUTO
#    define PWM_TIMER40_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER40_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER40_BRKPIN  0
#  define PWM_TIMER40_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER41_MCH0
#  ifndef GPIO_TIMER41_MCH0OUT
#    error "CONFIG_GD32H7_TIMER41_MCH0 needs GPIO_TIMER41_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER41_MCH0_PIN  GPIO_TIMER41_MCH0OUT
#else
#  define PWM_TIMER41_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER41_DEADTIME
#  define PWM_TIMER41_DEADTIME  CONFIG_GD32H7_TIMER41_DEADTIME
#else
#  define PWM_TIMER41_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER41_BREAK
#  ifndef GPIO_TIMER41_BRKIN0
#    error "CONFIG_GD32H7_TIMER41_BREAK needs GPIO_TIMER41_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER41_BRKPIN  GPIO_TIMER41_BRKIN0
#  define PWM_TIMER41_BRKCCHP (PWM_BRKCCHP | PWM_TIMER41_BRKP | \
                               PWM_TIMER41_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER41_BREAK_HIGH
#    define PWM_TIMER41_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER41_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER41_BREAK_AUTO
#    define PWM_TIMER41_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER41_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER41_BRKPIN  0
#  define PWM_TIMER41_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER42_MCH0
#  ifndef GPIO_TIMER42_MCH0OUT
#    error "CONFIG_GD32H7_TIMER42_MCH0 needs GPIO_TIMER42_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER42_MCH0_PIN  GPIO_TIMER42_MCH0OUT
#else
#  define PWM_TIMER42_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER42_DEADTIME
#  define PWM_TIMER42_DEADTIME  CONFIG_GD32H7_TIMER42_DEADTIME
#else
#  define PWM_TIMER42_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER42_BREAK
#  ifndef GPIO_TIMER42_BRKIN0
#    error "CONFIG_GD32H7_TIMER42_BREAK needs GPIO_TIMER42_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER42_BRKPIN  GPIO_TIMER42_BRKIN0
#  define PWM_TIMER42_BRKCCHP (PWM_BRKCCHP | PWM_TIMER42_BRKP | \
                               PWM_TIMER42_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER42_BREAK_HIGH
#    define PWM_TIMER42_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER42_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER42_BREAK_AUTO
#    define PWM_TIMER42_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER42_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER42_BRKPIN  0
#  define PWM_TIMER42_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER43_MCH0
#  ifndef GPIO_TIMER43_MCH0OUT
#    error "CONFIG_GD32H7_TIMER43_MCH0 needs GPIO_TIMER43_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER43_MCH0_PIN  GPIO_TIMER43_MCH0OUT
#else
#  define PWM_TIMER43_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER43_DEADTIME
#  define PWM_TIMER43_DEADTIME  CONFIG_GD32H7_TIMER43_DEADTIME
#else
#  define PWM_TIMER43_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER43_BREAK
#  ifndef GPIO_TIMER43_BRKIN0
#    error "CONFIG_GD32H7_TIMER43_BREAK needs GPIO_TIMER43_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER43_BRKPIN  GPIO_TIMER43_BRKIN0
#  define PWM_TIMER43_BRKCCHP (PWM_BRKCCHP | PWM_TIMER43_BRKP | \
                               PWM_TIMER43_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER43_BREAK_HIGH
#    define PWM_TIMER43_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER43_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER43_BREAK_AUTO
#    define PWM_TIMER43_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER43_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER43_BRKPIN  0
#  define PWM_TIMER43_BRKCCHP 0
#endif

#ifdef CONFIG_GD32H7_TIMER44_MCH0
#  ifndef GPIO_TIMER44_MCH0OUT
#    error "CONFIG_GD32H7_TIMER44_MCH0 needs GPIO_TIMER44_MCH0OUT in board.h"
#  endif
#  define PWM_TIMER44_MCH0_PIN  GPIO_TIMER44_MCH0OUT
#else
#  define PWM_TIMER44_MCH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER44_DEADTIME
#  define PWM_TIMER44_DEADTIME  CONFIG_GD32H7_TIMER44_DEADTIME
#else
#  define PWM_TIMER44_DEADTIME  0
#endif
#ifdef CONFIG_GD32H7_TIMER44_BREAK
#  ifndef GPIO_TIMER44_BRKIN0
#    error "CONFIG_GD32H7_TIMER44_BREAK needs GPIO_TIMER44_BRKIN0 in board.h"
#  endif
#  define PWM_TIMER44_BRKPIN  GPIO_TIMER44_BRKIN0
#  define PWM_TIMER44_BRKCCHP (PWM_BRKCCHP | PWM_TIMER44_BRKP | \
                               PWM_TIMER44_BRKAUTO)
#  ifdef CONFIG_GD32H7_TIMER44_BREAK_HIGH
#    define PWM_TIMER44_BRKP  TIMER_CCHP_BRK0P
#  else
#    define PWM_TIMER44_BRKP  0
#  endif
#  ifdef CONFIG_GD32H7_TIMER44_BREAK_AUTO
#    define PWM_TIMER44_BRKAUTO TIMER_CCHP_OAEN
#  else
#    define PWM_TIMER44_BRKAUTO 0
#  endif
#else
#  define PWM_TIMER44_BRKPIN  0
#  define PWM_TIMER44_BRKCCHP 0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure represents the state of one PWM timer */

struct gd32_pwmtimer_s
{
  const struct pwm_ops_s *ops;     /* PWM operations (must be first) */
  uint8_t  timid;                  /* Timer number */
  uint8_t  nchan;                  /* Output channels CH0..CHn-1 */
  bool     advanced;               /* TIMER0/7: CHBRKCTL output enables */
  bool     cchp;                   /* CCHP output enable and CREP0 */
  bool     timer32;                /* 32-bit counter (TIMER1/4/22/23) */
  bool     mode1;                  /* PWM mode 1: pulse at period end */
  uint32_t base;                   /* Timer register base address */
  uint32_t rcuen;                  /* RCU clock enable register */
  uint32_t rcurst;                 /* RCU reset register */
  uint32_t rcubit;                 /* Bit of the timer in both registers */
  uint32_t pclk;                   /* Frequency of CK_TIMER */

  /* Output pin of each channel CHm, 0 if the channel is not used */

  uint32_t pincfg[GD32_PWM_CHAN_MAX];

#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  /* Complementary output pin of each channel (MCHm), 0 if not used, and
   * the dead time in nanoseconds.
   */

  uint32_t mpincfg[GD32_PWM_CHAN_MAX];
  uint16_t deadtime;
#endif

#ifdef CONFIG_GD32H7_PWM_BREAK
  /* Break input pin (BRKIN0), 0 if not used, and its CCHP bits */

  uint32_t brkpin;
  uint32_t brkcchp;
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Register access */

static uint32_t pwm_getreg(struct gd32_pwmtimer_s *priv, int offset);
static void pwm_putreg(struct gd32_pwmtimer_s *priv, int offset,
                       uint32_t value);
static void pwm_modifyreg(struct gd32_pwmtimer_s *priv, int offset,
                          uint32_t clrbits, uint32_t setbits);

/* Helpers */

static int  pwm_timer(struct gd32_pwmtimer_s *priv,
                      const struct pwm_info_s *info);
static void pwm_disable_outputs(struct gd32_pwmtimer_s *priv);
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
static int  pwm_dtcfg(struct gd32_pwmtimer_s *priv);
#endif

/* PWM driver methods */

static int pwm_setup(struct pwm_lowerhalf_s *dev);
static int pwm_shutdown(struct pwm_lowerhalf_s *dev);
static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info);
static int pwm_stop(struct pwm_lowerhalf_s *dev);
static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct pwm_ops_s g_pwmops =
{
  .setup       = pwm_setup,
  .shutdown    = pwm_shutdown,
  .start       = pwm_start,
  .stop        = pwm_stop,
  .ioctl       = pwm_ioctl,
};

#ifdef CONFIG_GD32H7_TIMER0_PWM
static struct gd32_pwmtimer_s g_pwm0 =
{
  .ops         = &g_pwmops,
  .timid       = 0,
  .nchan       = 4,
  .advanced    = true,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER0_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER0_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER0EN,
  .pclk        = BOARD_TIMER0_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER0_CH0_PIN, PWM_TIMER0_CH1_PIN,
    PWM_TIMER0_CH2_PIN, PWM_TIMER0_CH3_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER0_MCH0_PIN, PWM_TIMER0_MCH1_PIN,
    PWM_TIMER0_MCH2_PIN, PWM_TIMER0_MCH3_PIN
  },
  .deadtime    = PWM_TIMER0_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER0_BRKPIN,
  .brkcchp     = PWM_TIMER0_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER1_PWM
static struct gd32_pwmtimer_s g_pwm1 =
{
  .ops         = &g_pwmops,
  .timid       = 1,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER1_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER1_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER1EN,
  .pclk        = BOARD_TIMER1_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER1_CH0_PIN, PWM_TIMER1_CH1_PIN,
    PWM_TIMER1_CH2_PIN, PWM_TIMER1_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER2_PWM
static struct gd32_pwmtimer_s g_pwm2 =
{
  .ops         = &g_pwmops,
  .timid       = 2,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER2_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER2_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER2EN,
  .pclk        = BOARD_TIMER2_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER2_CH0_PIN, PWM_TIMER2_CH1_PIN,
    PWM_TIMER2_CH2_PIN, PWM_TIMER2_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER3_PWM
static struct gd32_pwmtimer_s g_pwm3 =
{
  .ops         = &g_pwmops,
  .timid       = 3,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER3_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER3_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER3EN,
  .pclk        = BOARD_TIMER3_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER3_CH0_PIN, PWM_TIMER3_CH1_PIN,
    PWM_TIMER3_CH2_PIN, PWM_TIMER3_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER4_PWM
static struct gd32_pwmtimer_s g_pwm4 =
{
  .ops         = &g_pwmops,
  .timid       = 4,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER4_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER4_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER4EN,
  .pclk        = BOARD_TIMER4_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER4_CH0_PIN, PWM_TIMER4_CH1_PIN,
    PWM_TIMER4_CH2_PIN, PWM_TIMER4_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER7_PWM
static struct gd32_pwmtimer_s g_pwm7 =
{
  .ops         = &g_pwmops,
  .timid       = 7,
  .nchan       = 4,
  .advanced    = true,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER7_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER7_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER7EN,
  .pclk        = BOARD_TIMER7_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER7_CH0_PIN, PWM_TIMER7_CH1_PIN,
    PWM_TIMER7_CH2_PIN, PWM_TIMER7_CH3_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER7_MCH0_PIN, PWM_TIMER7_MCH1_PIN,
    PWM_TIMER7_MCH2_PIN, PWM_TIMER7_MCH3_PIN
  },
  .deadtime    = PWM_TIMER7_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER7_BRKPIN,
  .brkcchp     = PWM_TIMER7_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER14_PWM
static struct gd32_pwmtimer_s g_pwm14 =
{
  .ops         = &g_pwmops,
  .timid       = 14,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER14_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER14_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER14EN,
  .pclk        = BOARD_TIMER14_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER14_CH0_PIN, PWM_TIMER14_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER14_MCH0_PIN
  },
  .deadtime    = PWM_TIMER14_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER14_BRKPIN,
  .brkcchp     = PWM_TIMER14_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER15_PWM
static struct gd32_pwmtimer_s g_pwm15 =
{
  .ops         = &g_pwmops,
  .timid       = 15,
  .nchan       = 1,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER15_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER15_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER15EN,
  .pclk        = BOARD_TIMER15_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER15_CH0_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER15_MCH0_PIN
  },
  .deadtime    = PWM_TIMER15_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER15_BRKPIN,
  .brkcchp     = PWM_TIMER15_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER16_PWM
static struct gd32_pwmtimer_s g_pwm16 =
{
  .ops         = &g_pwmops,
  .timid       = 16,
  .nchan       = 1,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER16_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER16_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER16EN,
  .pclk        = BOARD_TIMER16_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER16_CH0_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER16_MCH0_PIN
  },
  .deadtime    = PWM_TIMER16_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER16_BRKPIN,
  .brkcchp     = PWM_TIMER16_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER22_PWM
static struct gd32_pwmtimer_s g_pwm22 =
{
  .ops         = &g_pwmops,
  .timid       = 22,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER22_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER22_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER22EN,
  .pclk        = BOARD_TIMER22_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER22_CH0_PIN, PWM_TIMER22_CH1_PIN,
    PWM_TIMER22_CH2_PIN, PWM_TIMER22_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER23_PWM
static struct gd32_pwmtimer_s g_pwm23 =
{
  .ops         = &g_pwmops,
  .timid       = 23,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER23_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER23_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER23EN,
  .pclk        = BOARD_TIMER23_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER23_CH0_PIN, PWM_TIMER23_CH1_PIN,
    PWM_TIMER23_CH2_PIN, PWM_TIMER23_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER30_PWM
static struct gd32_pwmtimer_s g_pwm30 =
{
  .ops         = &g_pwmops,
  .timid       = 30,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER30_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER30_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER30EN,
  .pclk        = BOARD_TIMER30_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER30_CH0_PIN, PWM_TIMER30_CH1_PIN,
    PWM_TIMER30_CH2_PIN, PWM_TIMER30_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER31_PWM
static struct gd32_pwmtimer_s g_pwm31 =
{
  .ops         = &g_pwmops,
  .timid       = 31,
  .nchan       = 4,
  .advanced    = false,
  .cchp        = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER31_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER31_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER31EN,
  .pclk        = BOARD_TIMER31_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER31_CH0_PIN, PWM_TIMER31_CH1_PIN,
    PWM_TIMER31_CH2_PIN, PWM_TIMER31_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER40_PWM
static struct gd32_pwmtimer_s g_pwm40 =
{
  .ops         = &g_pwmops,
  .timid       = 40,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER40_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER40_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER40EN,
  .pclk        = BOARD_TIMER40_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER40_CH0_PIN, PWM_TIMER40_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER40_MCH0_PIN
  },
  .deadtime    = PWM_TIMER40_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER40_BRKPIN,
  .brkcchp     = PWM_TIMER40_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER41_PWM
static struct gd32_pwmtimer_s g_pwm41 =
{
  .ops         = &g_pwmops,
  .timid       = 41,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER41_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER41_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER41EN,
  .pclk        = BOARD_TIMER41_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER41_CH0_PIN, PWM_TIMER41_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER41_MCH0_PIN
  },
  .deadtime    = PWM_TIMER41_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER41_BRKPIN,
  .brkcchp     = PWM_TIMER41_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER42_PWM
static struct gd32_pwmtimer_s g_pwm42 =
{
  .ops         = &g_pwmops,
  .timid       = 42,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER42_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER42_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER42EN,
  .pclk        = BOARD_TIMER42_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER42_CH0_PIN, PWM_TIMER42_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER42_MCH0_PIN
  },
  .deadtime    = PWM_TIMER42_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER42_BRKPIN,
  .brkcchp     = PWM_TIMER42_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER43_PWM
static struct gd32_pwmtimer_s g_pwm43 =
{
  .ops         = &g_pwmops,
  .timid       = 43,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER43_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER43_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER43EN,
  .pclk        = BOARD_TIMER43_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER43_CH0_PIN, PWM_TIMER43_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER43_MCH0_PIN
  },
  .deadtime    = PWM_TIMER43_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER43_BRKPIN,
  .brkcchp     = PWM_TIMER43_BRKCCHP,
#endif
};
#endif

#ifdef CONFIG_GD32H7_TIMER44_PWM
static struct gd32_pwmtimer_s g_pwm44 =
{
  .ops         = &g_pwmops,
  .timid       = 44,
  .nchan       = 2,
  .advanced    = false,
  .cchp        = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER44_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER44_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER44EN,
  .pclk        = BOARD_TIMER44_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER44_CH0_PIN, PWM_TIMER44_CH1_PIN
  },
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  .mpincfg     =
  {
    PWM_TIMER44_MCH0_PIN
  },
  .deadtime    = PWM_TIMER44_DEADTIME,
#endif
#ifdef CONFIG_GD32H7_PWM_BREAK
  .brkpin      = PWM_TIMER44_BRKPIN,
  .brkcchp     = PWM_TIMER44_BRKCCHP,
#endif
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pwm_getreg
 ****************************************************************************/

static uint32_t pwm_getreg(struct gd32_pwmtimer_s *priv, int offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: pwm_putreg
 ****************************************************************************/

static void pwm_putreg(struct gd32_pwmtimer_s *priv, int offset,
                       uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: pwm_modifyreg
 ****************************************************************************/

static void pwm_modifyreg(struct gd32_pwmtimer_s *priv, int offset,
                          uint32_t clrbits, uint32_t setbits)
{
  modifyreg32(priv->base + offset, clrbits, setbits);
}

/****************************************************************************
 * Name: pwm_disable_outputs
 *
 * Description:
 *   Disable every output of the timer and stop the counter.
 *
 ****************************************************************************/

static void pwm_disable_outputs(struct gd32_pwmtimer_s *priv)
{
  /* Disable the counter and all of the channel outputs */

  pwm_modifyreg(priv, GD32H7_TIMER_CTL0_OFFSET, TIMER_CTL0_CEN, 0);
  pwm_putreg(priv, GD32H7_TIMER_CHCTL2_OFFSET, 0);

  /* Disable the primary output of the timers that have a break
   * function: the advanced timers and the general level3 and level4
   * timers.
   */

  if (priv->cchp)
    {
      pwm_modifyreg(priv, GD32H7_TIMER_CCHP_OFFSET, TIMER_CCHP_POEN, 0);
    }

#ifdef CONFIG_GD32H7_GD32H77X_78X
  /* The advanced timers of this line have one more output enable per
   * channel.
   */

  if (priv->advanced)
    {
      pwm_modifyreg(priv, GD32H7_TIMER_CHBRKCTL_OFFSET,
                    TIMER_CHBRKCTL_CHPOEN_MASK, 0);
    }
#endif
}

#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
/****************************************************************************
 * Name: pwm_dtcfg
 *
 * Description:
 *   Return the DTCFG field of CCHP for the dead time of the timer, rounded
 *   up to the next value the field can hold; -EINVAL if it is too long.
 *   tDTS is the CK_TIMER period (CKDIV = 1).
 *
 ****************************************************************************/

static int pwm_dtcfg(struct gd32_pwmtimer_s *priv)
{
  uint32_t tdts;

  tdts = ((uint64_t)priv->deadtime * priv->pclk + NSEC_PER_SEC - 1) /
         NSEC_PER_SEC;

  if (tdts < TIMER_CCHP_DTCFG_MUL2)
    {
      return tdts;
    }
  else if (tdts <= 2 * 127)
    {
      return TIMER_CCHP_DTCFG_MUL2 | ((tdts + 1) / 2 - 64);
    }
  else if (tdts <= 8 * 63)
    {
      return TIMER_CCHP_DTCFG_MUL8 | ((tdts + 7) / 8 - 32);
    }
  else if (tdts <= TIMER_CCHP_DTCFG_MAXTDTS)
    {
      return TIMER_CCHP_DTCFG_MUL16 | ((tdts + 15) / 16 - 32);
    }

  pwmerr("ERROR: TIMER%u dead time too long\n", priv->timid);
  return -EINVAL;
}
#endif

/****************************************************************************
 * Name: pwm_timer
 *
 * Description:
 *   (Re-)configure the timer resolution and the channel duty cycles.
 *
 ****************************************************************************/

static int pwm_timer(struct gd32_pwmtimer_s *priv,
                     const struct pwm_info_s *info)
{
  uint64_t ticks;
  uint64_t carmax;
  uint64_t prescaler;
  uint32_t period;
  uint32_t chctl0;
  uint32_t chctl1;
  uint32_t chctl2;
  uint32_t ctl0;
  bool     reload;
  int      i;

  if (info->frequency == 0)
    {
      return -EINVAL;
    }

  /* Number of CK_TIMER cycles in one period of the pulse train */

#ifdef CONFIG_PWM_FREQUENCY_FIXED
  ticks = ((uint64_t)priv->pclk << 32) / info->frequency;
#else
  ticks = (uint64_t)priv->pclk / info->frequency;
#endif

  /* The period is at most carmax counter cycles, so that a compare value
   * of 'period' (100 % duty) still fits in the CHxCV register.  Select the
   * smallest prescaler that brings the period within that range, for the
   * best duty cycle resolution.
   */

  carmax    = priv->timer32 ? TIMER_CAR_MAX32 : TIMER_CAR_MAX16;
  prescaler = (ticks + carmax - 1) / carmax;
  if (prescaler < 1)
    {
      prescaler = 1;
    }

  if (prescaler > TIMER_PSC_MAX + 1)
    {
      pwmerr("ERROR: TIMER%u frequency too low\n", priv->timid);
      return -EINVAL;
    }

  period = (uint32_t)(ticks / prescaler);
  if (period < 2)
    {
      pwmerr("ERROR: TIMER%u frequency too high\n", priv->timid);
      return -EINVAL;
    }

  pwminfo("TIMER%u CK_TIMER: %" PRIu32 " PSC: %" PRIu32 " CAR: %" PRIu32
          "\n", priv->timid, priv->pclk, (uint32_t)prescaler - 1,
          period - 1);

  /* Check the requested channels before the timer is touched.  The upper
   * half numbers the channels from 1; channel 0 is skipped and channel -1
   * ends the list.
   */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      int8_t channel = info->channels[i].channel;

      if (channel < 0)
        {
          break;
        }

      if (channel > 0 && (channel > priv->nchan ||
                          priv->pincfg[channel - 1] == 0))
        {
          pwmerr("ERROR: TIMER%u has no channel %d\n",
                 priv->timid, channel);
          return -EINVAL;
        }
    }

  /* A running timer with the same time base only gets new compare values,
   * which its shadow registers load at the next update event: the period
   * in progress is not cut.  Otherwise the timer is stopped and set up
   * again.
   */

  ctl0   = pwm_getreg(priv, GD32H7_TIMER_CTL0_OFFSET);
  reload = (ctl0 & TIMER_CTL0_CEN) == 0 ||
           pwm_getreg(priv, GD32H7_TIMER_PSC_OFFSET) != prescaler - 1 ||
           pwm_getreg(priv, GD32H7_TIMER_CAR_OFFSET) != period - 1;

  if (reload)
    {
      /* Stop the timer, then edge aligned, up counting, auto-reload
       * preloaded.
       */

      ctl0 &= ~(TIMER_CTL0_CEN | TIMER_CTL0_DIR | TIMER_CTL0_CAM_MASK |
                TIMER_CTL0_CKDIV_MASK | TIMER_CTL0_SPM |
                TIMER_CTL0_UPIFBUEN);
      ctl0 |= TIMER_CTL0_CAM_EDGE | TIMER_CTL0_CKDIV_DIV1 | TIMER_CTL0_ARSE;
      pwm_putreg(priv, GD32H7_TIMER_CTL0_OFFSET, ctl0);

      pwm_putreg(priv, GD32H7_TIMER_PSC_OFFSET, prescaler - 1);
      pwm_putreg(priv, GD32H7_TIMER_CAR_OFFSET, period - 1);

      /* No repetition on the timers that have a repetition counter */

      if (priv->cchp)
        {
          pwm_putreg(priv, GD32H7_TIMER_CREP0_OFFSET, 0);
        }
    }

  /* The general level3 and level4 timers have no CHCTL1 (CH2, CH3) */

  chctl0 = pwm_getreg(priv, GD32H7_TIMER_CHCTL0_OFFSET);
  chctl1 = priv->nchan > 2 ?
           pwm_getreg(priv, GD32H7_TIMER_CHCTL1_OFFSET) : 0;
  chctl2 = pwm_getreg(priv, GD32H7_TIMER_CHCTL2_OFFSET);

  /* Configure the requested channels */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      uint32_t chctl;
      uint32_t ccr;
      int8_t   channel;
      int      index;

      channel = info->channels[i].channel;

      if (channel < 0)
        {
          break;
        }

      if (channel == 0)
        {
          continue;
        }

      index = channel - 1;

      /* Number of counter cycles of the active pulse, rounded to the
       * nearest cycle (at high frequencies a period has only a few
       * cycles and truncation would always shorten the pulse):
       *
       *   ccr / period = duty / 65536
       */

      ccr = ((uint64_t)period * info->channels[i].duty + 0x8000) >> 16;
      if (ccr > period)
        {
          ccr = period;
        }

      /* PWM mode 0 keeps the output active while CNT < CHxCV, PWM mode 1
       * while CNT >= CHxCV.  Both give the same duty cycle; with mode 1
       * the pulse ends the period instead of starting it.
       */

      chctl = TIMER_CHCTL_CHMS_OUTPUT | TIMER_CHCTL_CHCOMSEN;

      if (priv->mode1)
        {
          chctl |= TIMER_CHCTL_CHCOMCTL_PWM1;
          ccr    = period - ccr;
        }
      else
        {
          chctl |= TIMER_CHCTL_CHCOMCTL_PWM0;
        }

      if (index < 2)
        {
          chctl0 &= ~TIMER_CHCTL_MASK(index);
          chctl0 |= chctl << TIMER_CHCTL_SHIFT(index);
        }
      else
        {
          chctl1 &= ~TIMER_CHCTL_MASK(index);
          chctl1 |= chctl << TIMER_CHCTL_SHIFT(index);
        }

      /* Output polarity and output enable */

      chctl2 &= ~TIMER_CHCTL2_MASK(index);
      chctl2 |= TIMER_CHCTL2_CHEN(index);

      if (info->channels[i].cpol == PWM_CPOL_LOW)
        {
          chctl2 |= TIMER_CHCTL2_CHP(index);
        }

#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
      /* The multi mode channel MCHx in complementary mode is the inverse
       * of CHx with the dead time; it has the same polarity.  Only the
       * advanced timers have a dead time enable per channel.
       */

      if (priv->mpincfg[index] != 0)
        {
          chctl2 |= TIMER_CHCTL2_MCHEN(index);

          if (info->channels[i].cpol == PWM_CPOL_LOW)
            {
              chctl2 |= TIMER_CHCTL2_MCHP(index);
            }

          pwm_modifyreg(priv, GD32H7_TIMER_CTL2_OFFSET,
                        TIMER_CTL2_MCHMSEL_MASK(index),
                        TIMER_CTL2_MCHMSEL_COMPL(index) |
                        (priv->advanced ? TIMER_CTL2_DTIENCH(index) : 0));
        }
#endif

#ifdef CONFIG_GD32H7_PWM_BREAK
      /* While CCHP_POEN is clear (break) the outputs take their idle level:
       * make it the inactive level.  ISOxN exists only next to an MCHx.
       */

      if (priv->brkcchp != 0)
        {
          uint32_t iso = TIMER_CTL1_ISO(index);

#  ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
          if (priv->mpincfg[index] != 0)
            {
              iso |= TIMER_CTL1_ISON(index);
            }
#  endif

          pwm_modifyreg(priv, GD32H7_TIMER_CTL1_OFFSET, iso,
                        info->channels[i].cpol == PWM_CPOL_LOW ? iso : 0);
        }
#endif

      pwm_putreg(priv, GD32H7_TIMER_CHCV_OFFSET(index), ccr);

#ifdef CONFIG_GD32H7_GD32H77X_78X
      /* This line has one more output enable per channel */

      if (priv->advanced)
        {
          pwm_modifyreg(priv, GD32H7_TIMER_CHBRKCTL_OFFSET, 0,
                        TIMER_CHBRKCTL_CHPOEN(index));
        }
#endif
    }

  pwm_putreg(priv, GD32H7_TIMER_CHCTL0_OFFSET, chctl0);
  if (priv->nchan > 2)
    {
      pwm_putreg(priv, GD32H7_TIMER_CHCTL1_OFFSET, chctl1);
    }

  pwm_putreg(priv, GD32H7_TIMER_CHCTL2_OFFSET, chctl2);

  /* Enable the primary output of the timers that have a break
   * function
   */

  if (priv->cchp)
    {
      pwm_modifyreg(priv, GD32H7_TIMER_CCHP_OFFSET, 0, TIMER_CCHP_POEN);
    }

  if (reload)
    {
      /* Generate an update event to load the shadow registers, then start
       * the counter.
       */

      pwm_putreg(priv, GD32H7_TIMER_SWEVG_OFFSET, TIMER_SWEVG_UPG);
      pwm_modifyreg(priv, GD32H7_TIMER_CTL0_OFFSET, 0, TIMER_CTL0_CEN);
    }

  return OK;
}

/****************************************************************************
 * Name: pwm_setup
 *
 * Description:
 *   This method is called when the driver is opened.  The lower half driver
 *   configures and initializes the device so that it is ready for use.  It
 *   does not start the timer.
 *
 ****************************************************************************/

static int pwm_setup(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;
#if defined(CONFIG_GD32H7_PWM_COMPLEMENTARY) || \
    defined(CONFIG_GD32H7_PWM_BREAK)
  uint32_t cchp;
#endif
#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  int ret;
#endif
  int i;

  /* Enable the timer clock and reset the timer */

  modifyreg32(priv->rcuen, 0, priv->rcubit);
  modifyreg32(priv->rcurst, 0, priv->rcubit);
  modifyreg32(priv->rcurst, priv->rcubit, 0);

#if defined(CONFIG_GD32H7_PWM_COMPLEMENTARY) || \
    defined(CONFIG_GD32H7_PWM_BREAK)
  /* Dead time and break, written while the outputs are still off.  The
   * register protection (PROT) is left at its reset value: these fields
   * stay writable.
   */

  cchp = 0;

#  ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
  ret = pwm_dtcfg(priv);
  if (ret < 0)
    {
      modifyreg32(priv->rcuen, priv->rcubit, 0);
      return ret;
    }

  cchp |= ret;
#  endif

#  ifdef CONFIG_GD32H7_PWM_BREAK
  if (priv->brkpin != 0)
    {
      gd32_gpio_config(priv->brkpin);
      pwm_putreg(priv, GD32H7_TIMER_AFCTL0_OFFSET, TIMER_AFCTL_BRKINEN(0));
      cchp |= priv->brkcchp;
    }
#  endif

  if (cchp != 0)
    {
      pwm_putreg(priv, GD32H7_TIMER_CCHP_OFFSET, cchp);
    }
#endif

  /* Configure the output pins of the enabled channels */

  for (i = 0; i < GD32_PWM_CHAN_MAX; i++)
    {
      if (priv->pincfg[i] != 0)
        {
          gd32_gpio_config(priv->pincfg[i]);
        }

#ifdef CONFIG_GD32H7_PWM_COMPLEMENTARY
      if (priv->mpincfg[i] != 0)
        {
          gd32_gpio_config(priv->mpincfg[i]);
        }
#endif
    }

  return OK;
}

/****************************************************************************
 * Name: pwm_shutdown
 *
 * Description:
 *   This method is called when the driver is closed.  The lower half driver
 *   stops the pulsed output and puts the timer in its reset state.
 *
 ****************************************************************************/

static int pwm_shutdown(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;

  /* Make sure that the outputs are inactive */

  pwm_stop(dev);

  /* Turn the timer clock off */

  modifyreg32(priv->rcuen, priv->rcubit, 0);

  return OK;
}

/****************************************************************************
 * Name: pwm_start
 *
 * Description:
 *   (Re-)initialize the timer resources and start the pulsed output.
 *
 ****************************************************************************/

static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;

  return pwm_timer(priv, info);
}

/****************************************************************************
 * Name: pwm_stop
 *
 * Description:
 *   Stop the pulsed output and reset the timer resources.
 *
 ****************************************************************************/

static int pwm_stop(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;
  irqstate_t flags;

  flags = enter_critical_section();

  pwm_disable_outputs(priv);

  /* Reset the channel configuration and the counter */

  pwm_putreg(priv, GD32H7_TIMER_CHCTL0_OFFSET, 0);
  if (priv->nchan > 2)
    {
      pwm_putreg(priv, GD32H7_TIMER_CHCTL1_OFFSET, 0);
    }

  pwm_putreg(priv, GD32H7_TIMER_DMAINTEN_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_INTF_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_CNT_OFFSET, 0);

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: pwm_ioctl
 *
 * Description:
 *   Lower half logic may support platform-specific ioctl commands.
 *
 ****************************************************************************/

static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg)
{
  /* There are no platform-specific ioctl commands */

  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_pwminitialize
 *
 * Description:
 *   Initialize one timer for use with the upper level PWM driver.
 *
 * Input Parameters:
 *   timer - The timer number: 0..4, 7, 14..16, 22, 23, 30, 31 or
 *           40..44
 *
 * Returned Value:
 *   On success, a pointer to the lower half PWM driver is returned.  NULL
 *   is returned on any failure.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *gd32_pwminitialize(int timer)
{
  struct gd32_pwmtimer_s *lower;

  pwminfo("TIMER%d\n", timer);

  switch (timer)
    {
#ifdef CONFIG_GD32H7_TIMER0_PWM
      case 0:
        lower = &g_pwm0;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER1_PWM
      case 1:
        lower = &g_pwm1;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER2_PWM
      case 2:
        lower = &g_pwm2;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER3_PWM
      case 3:
        lower = &g_pwm3;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER4_PWM
      case 4:
        lower = &g_pwm4;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER7_PWM
      case 7:
        lower = &g_pwm7;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER14_PWM
      case 14:
        lower = &g_pwm14;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER15_PWM
      case 15:
        lower = &g_pwm15;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER16_PWM
      case 16:
        lower = &g_pwm16;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER22_PWM
      case 22:
        lower = &g_pwm22;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER23_PWM
      case 23:
        lower = &g_pwm23;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER30_PWM
      case 30:
        lower = &g_pwm30;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER31_PWM
      case 31:
        lower = &g_pwm31;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER40_PWM
      case 40:
        lower = &g_pwm40;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER41_PWM
      case 41:
        lower = &g_pwm41;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER42_PWM
      case 42:
        lower = &g_pwm42;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER43_PWM
      case 43:
        lower = &g_pwm43;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER44_PWM
      case 44:
        lower = &g_pwm44;
        break;
#endif

      default:
        pwmerr("ERROR: No such timer configured: %d\n", timer);
        return NULL;
    }

  return (struct pwm_lowerhalf_s *)lower;
}

#endif /* CONFIG_GD32H7_PWM */
