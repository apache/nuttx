# ##############################################################################
# arch/arm/src/lc823450/CMakeLists.txt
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

set(SRCS
    lc823450_allocateheap2.c
    lc823450_start.c
    lc823450_irq.c
    lc823450_timer.c
    lc823450_lowputc.c
    lc823450_serial.c
    lc823450_clockconfig.c
    lc823450_syscontrol.c
    lc823450_gpio.c
    lc823450_hwspinlock.c
    lc823450_atomic.c)

if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS lc823450_idle.c)
endif()

if(CONFIG_WATCHDOG)
  list(APPEND SRCS lc823450_wdt.c)
endif()

if(CONFIG_LC823450_SPIFI)
  list(APPEND SRCS lc823450_spifi2.c)
endif()

if(CONFIG_LC823450_SDIF)
  list(APPEND SRCS lc823450_sdc.c lc823450_sddrv_dep.c)
endif()

if(CONFIG_PWM)
  list(APPEND SRCS lc823450_pwm.c)
endif()

if(CONFIG_I2C)
  list(APPEND SRCS lc823450_i2c.c)
endif()

if(CONFIG_SPI)
  list(APPEND SRCS lc823450_spi.c)
endif()

if(CONFIG_ARCH_DMA)
  list(APPEND SRCS lc823450_dma.c)
endif()

if(CONFIG_RTC)
  list(APPEND SRCS lc823450_rtc.c)
endif()

if(CONFIG_FS_EVFAT)
  list(APPEND SRCS lc823450_evfat.c)
endif()

if(CONFIG_USBDEV)
  list(APPEND SRCS lc823450_usbdev.c)
endif()

if(CONFIG_ADC)
  list(APPEND SRCS lc823450_adc.c)
endif()

if(CONFIG_LC823450_IPL2)
  list(APPEND SRCS lc823450_ipl2.c)
endif()

if(CONFIG_DVFS)
  list(APPEND SRCS lc823450_dvfs2.c lc823450_procfs_dvfs.c)
endif()

if(CONFIG_PM)
  list(APPEND SRCS lc823450_pminitialize.c lc823450_sleep.c)
endif()

if(CONFIG_SMP)
  list(APPEND SRCS lc823450_cpucall.c lc823450_cpustart.c)
endif()

if(CONFIG_ARCH_HAVE_MULTICPU)
  list(APPEND SRCS lc823450_cpuindex.c)
endif()

if(CONFIG_LC823450_SDRAM)
  list(APPEND SRCS lc823450_sdram.c)
endif()

if(CONFIG_LC823450_MTD)
  list(APPEND SRCS lc823450_mtd.c lc823450_mmcl.c)
endif()

if(CONFIG_LC823450_I2S0)
  list(APPEND SRCS lc823450_i2s.c)
endif()

if(CONFIG_BUILD_PROTECTED)
  list(APPEND SRCS lc823450_userspace.c)
endif()

if(CONFIG_ARM_MPU)
  list(APPEND SRCS lc823450_mpuinit2.c)
endif()

target_sources(arch PRIVATE ${SRCS})
