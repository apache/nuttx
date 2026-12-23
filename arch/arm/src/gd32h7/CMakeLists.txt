# ##############################################################################
# arch/arm/src/gd32h7/CMakeLists.txt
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
    gd32h7_start.c
    gd32h7_pmu.c
    gd32h7_clockconfig.c
    gd32h7_irq.c
    gd32h7_timerisr.c
    gd32h7_allocateheap.c
    gd32h7_lowputc.c
    gd32h7_serial.c
    gd32h7_gpio.c)

if(CONFIG_ARM_MPU)
  list(APPEND SRCS gd32h7_mpuinit.c)
endif()

if(CONFIG_GD32H7_EXMC_SDRAM OR CONFIG_GD32H7_EXMC_SDRAM1)
  list(APPEND SRCS gd32h7_exmc.c)
endif()

if(CONFIG_GD32H7_GPIO_IRQ)
  list(APPEND SRCS gd32h7_exti.c)
endif()

if(CONFIG_GD32H7_USBHS)
  list(APPEND SRCS gd32h7_usbhs.c)
endif()

if(CONFIG_GD32H7_USBHS AND CONFIG_USBDEV)
  list(APPEND SRCS gd32h7_usbdev.c)
endif()

if(CONFIG_GD32H7_USBHS AND CONFIG_USBHOST)
  list(APPEND SRCS gd32h7_usbhost.c)
  if(CONFIG_USBHOST_TRACE OR CONFIG_DEBUG_USB)
    list(APPEND SRCS gd32h7_usbhost_trace.c)
  endif()
endif()

if(CONFIG_GD32H7_FWDGT)
  list(APPEND SRCS gd32h7_fwdgt.c)
endif()

if(CONFIG_GD32H7_WWDGT)
  list(APPEND SRCS gd32h7_wwdgt.c)
endif()

if(CONFIG_GD32H7_RNG)
  list(APPEND SRCS gd32h7_rng.c)
endif()

if(CONFIG_GD32H7_CTC)
  list(APPEND SRCS gd32h7_ctc.c)
endif()

if(CONFIG_GD32H7_HWSEM)
  list(APPEND SRCS gd32h7_hwsem.c)
endif()

if(CONFIG_GD32H7_TMU)
  list(APPEND SRCS gd32h7_tmu.c)
endif()

if(CONFIG_GD32H7_FFT)
  list(APPEND SRCS gd32h7_fft.c)
endif()

if(CONFIG_GD32H7_FAC)
  list(APPEND SRCS gd32h7_fac.c)
endif()

if(CONFIG_GD32H7_LPDTS)
  list(APPEND SRCS gd32h7_lpdts.c)
endif()

if(CONFIG_GD32H7_CRC)
  list(APPEND SRCS gd32h7_crc.c)
endif()

if(CONFIG_GD32H7_PROGMEM
   OR CONFIG_GD32H7_ECNVM_MTD
   OR CONFIG_GD32H7_OTP)
  list(APPEND SRCS gd32h7_progmem.c)
endif()

if(CONFIG_GD32H7_OTP)
  list(APPEND SRCS gd32h7_otp.c)
endif()

if(CONFIG_GD32H7_EFUSE)
  list(APPEND SRCS gd32h7_efuse.c)
endif()

if(CONFIG_GD32H7_PWM)
  list(APPEND SRCS gd32h7_pwm.c)
endif()

if(CONFIG_GD32H7_QENCODER)
  list(APPEND SRCS gd32h7_qencoder.c)
endif()

if(CONFIG_GD32H7_TIM_LOWERHALF)
  list(APPEND SRCS gd32h7_tim_lowerhalf.c)
endif()

if(CONFIG_GD32H7_ONESHOT)
  list(APPEND SRCS gd32h7_oneshot_lowerhalf.c)
endif()

if(CONFIG_GD32H7_EDOUT)
  list(APPEND SRCS gd32h7_edout.c)
endif()

if(CONFIG_GD32H7_DMA)
  list(APPEND SRCS gd32h7_dma.c)
endif()

if(CONFIG_GD32H7_MDMA)
  list(APPEND SRCS gd32h7_mdma.c)
endif()

if(CONFIG_GD32H7_ADC)
  list(APPEND SRCS gd32h7_adc.c)
endif()

if(CONFIG_GD32H7_DAC0)
  list(APPEND SRCS gd32h7_dac.c)
endif()

if(CONFIG_GD32H7_TRIGSEL)
  list(APPEND SRCS gd32h7_trigsel.c)
endif()

if(CONFIG_GD32H7_I2C)
  list(APPEND SRCS gd32h7_i2c.c)
endif()

if(CONFIG_GD32H7_SPI)
  list(APPEND SRCS gd32h7_spi.c)
endif()

if(CONFIG_GD32H7_I2S)
  list(APPEND SRCS gd32h7_i2s.c)
endif()

if(CONFIG_GD32H7_SAI)
  list(APPEND SRCS gd32h7_sai.c)
endif()

if(CONFIG_GD32H7_RSPDIF)
  list(APPEND SRCS gd32h7_rspdif.c)
endif()

if(CONFIG_GD32H7_HPDF)
  list(APPEND SRCS gd32h7_hpdf.c)
endif()

if(CONFIG_GD32H7_EDIM)
  list(APPEND SRCS gd32h7_edim.c)
endif()

if(CONFIG_GD32H7_RDCM)
  list(APPEND SRCS gd32h7_rdcm.c)
endif()

if(CONFIG_GD32H7_OSPI)
  list(APPEND SRCS gd32h7_ospi.c)
endif()

if(CONFIG_GD32H7_RTDEC)
  list(APPEND SRCS gd32h7_rtdec.c)
endif()

if(CONFIG_GD32H7_CPDM)
  list(APPEND SRCS gd32h7_cpdm.c)
endif()

if(CONFIG_GD32H7_SDIO)
  list(APPEND SRCS gd32h7_sdio.c)
endif()

if(CONFIG_GD32H7_TLI)
  list(APPEND SRCS gd32h7_tli.c)
endif()

if(CONFIG_GD32H7_IPA)
  list(APPEND SRCS gd32h7_ipa.c)
endif()

if(CONFIG_GD32H7_DCI)
  list(APPEND SRCS gd32h7_dci.c)
endif()

if(CONFIG_GD32H7_GPSI)
  list(APPEND SRCS gd32h7_gpsi.c)
endif()

if(CONFIG_GD32H7_CAN)
  list(APPEND SRCS gd32h7_can.c)
endif()

if(CONFIG_GD32H7_ENET)
  list(APPEND SRCS gd32h7_enet.c)
endif()

if(CONFIG_GD32H7_MDIO)
  list(APPEND SRCS gd32h7_mdio.c)
endif()

if(CONFIG_RTC)
  list(APPEND SRCS gd32h7_rtc.c)
  if(CONFIG_RTC_DRIVER)
    list(APPEND SRCS gd32h7_rtc_lowerhalf.c)
  endif()
endif()

if(CONFIG_GD32H7_CAU)
  list(APPEND SRCS gd32h7_cau.c)
endif()

if(CONFIG_CRYPTO_CRYPTODEV_HARDWARE)
  list(APPEND SRCS gd32h7_crypto.c)
endif()

if(CONFIG_GD32H7_PKCAU)
  list(APPEND SRCS gd32h7_pkcau.c)
endif()

if(CONFIG_GD32H7_PKCAU_MPI)
  list(APPEND SRCS gd32h7_pkcau_mpi.c)
endif()

if(CONFIG_GD32H7_CMP)
  list(APPEND SRCS gd32h7_cmp.c)
endif()

target_sources(arch PRIVATE ${SRCS})
