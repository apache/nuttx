# ##############################################################################
# arch/arm/src/efr32/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

set(SRCS efr32_start.c efr32_clockconfig.c efr32_irq.c efr32_timerisr.c
         efr32_lowputc.c efr32_gpio.c)

if(CONFIG_EFR32_BURTC)
  list(APPEND SRCS efr32_burtc.c)
endif()

if(CONFIG_EFR32_EMU_TEMP)
  list(APPEND SRCS efr32_emu_temp.c)
endif()

if(CONFIG_EFR32_EUSART_SPI)
  list(APPEND SRCS efr32_spi.c)
endif()

if(CONFIG_EFR32_EUSART_UART)
  list(APPEND SRCS efr32_eusart_serial.c)
endif()

if(CONFIG_EFR32_GPIO_IRQ)
  list(APPEND SRCS efr32_gpioirq.c)
endif()

if(CONFIG_EFR32_I2C)
  list(APPEND SRCS efr32_i2c.c)
endif()

if(CONFIG_EFR32_IADC0)
  list(APPEND SRCS efr32_iadc.c)
endif()

if(CONFIG_EFR32_LFXO)
  list(APPEND SRCS efr32_lfxo.c)
endif()

if(CONFIG_EFR32_USART0)
  list(APPEND SRCS efr32_serial.c)
endif()

if(CONFIG_EFR32_TIMER_PWM)
  list(APPEND SRCS efr32_pwm.c)
endif()

if(CONFIG_EFR32_TIMER_LOWERHALF)
  list(APPEND SRCS efr32_tim_lowerhalf.c)
endif()

if(CONFIG_EFR32_WDOG)
  list(APPEND SRCS efr32_wdog.c)
endif()

target_sources(arch PRIVATE ${SRCS})
