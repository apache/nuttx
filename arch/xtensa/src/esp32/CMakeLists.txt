# ##############################################################################
# arch/xtensa/src/esp32/CMakeLists.txt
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

set(SRCS esp32_start.c esp32_wdt.c)
if(CONFIG_XTENSA_HAVE_WINDOW_EXCEPTION_HOOKS)
  list(APPEND SRCS esp32_window_hooks.S)
endif()
list(APPEND SRCS esp32_allocateheap.c)
list(APPEND SRCS esp32_systemreset.c esp32_resetcause.c)
list(APPEND SRCS esp32_region.c esp32_rtc_gpio.c)
list(APPEND SRCS esp32_user.c esp32_libc_stubs.c)
list(APPEND SRCS esp32_dma.c)
if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS esp32_idle.c)
endif()
if(CONFIG_BUILD_PROTECTED)
  list(APPEND SRCS esp32_userspace.c)
  if(CONFIG_ESP32_PID)
    list(APPEND SRCS esp32_userspace_pid.c)
  endif()
endif()
if(CONFIG_SCHED_TICKLESS)
  list(APPEND SRCS esp32_tickless.c)
else()
  list(APPEND SRCS esp32_timerisr.c)
endif()
if(CONFIG_XTENSA_IMEM_USE_SEPARATE_HEAP)
  list(APPEND SRCS esp32_imm.c)
endif()
if(CONFIG_DAC)
  list(APPEND SRCS esp32_dac.c)
endif()
if(CONFIG_ESP32_LEDC)
  list(APPEND SRCS esp32_ledc.c)
endif()
if(CONFIG_ESP32_I2C)
  if(CONFIG_ESPRESSIF_I2C_PERIPH_MASTER_MODE)
    list(APPEND SRCS esp32_i2c.c)
  endif()
endif()
if(CONFIG_ESP32_TWAI)
  list(APPEND SRCS esp32_twai.c)
endif()
if(CONFIG_ESP32_PCNT_AS_QE)
  list(APPEND SRCS esp32_qencoder.c)
endif()
if(CONFIG_ESP32_SPI)
  list(APPEND SRCS esp32_spi.c)
  if(CONFIG_SPI_SLAVE)
    list(APPEND SRCS esp32_spi_slave.c)
  endif()
endif()
if(CONFIG_ESP32_SPIRAM)
  list(APPEND SRCS esp32_spiram.c)
  list(APPEND SRCS esp32_psram.c)
  list(APPEND SRCS esp32_himem.c)
  list(APPEND SRCS esp32_himem_chardev.c)
endif()
if(CONFIG_ESP32_EMAC)
  list(APPEND SRCS esp32_emac.c)
endif()
if(CONFIG_SMP)
  list(APPEND SRCS esp32_cpuidlestack.c esp32_cpustart.c
       esp32_intercpu_interrupt.c)
endif()
if(CONFIG_ESP32_UART)
  list(APPEND SRCS esp32_serial.c)
endif()
if(CONFIG_ESP32_RNG)
  list(APPEND SRCS esp32_rng.c)
endif()
if(CONFIG_ESP32_TIMER)
  list(APPEND SRCS esp32_tim.c)
  if(CONFIG_TIMER)
    list(APPEND SRCS esp32_tim_lowerhalf.c)
  endif()
endif()
if(CONFIG_ESP32_ONESHOT)
  list(APPEND SRCS esp32_oneshot.c)
  if(CONFIG_ONESHOT)
    list(APPEND SRCS esp32_oneshot_lowerhalf.c)
  endif()
endif()
if(CONFIG_ESP32_FREERUN)
  list(APPEND SRCS esp32_freerun.c)
endif()
if(CONFIG_ESP32_PARTITION_TABLE)
  list(APPEND SRCS esp32_spiflash.c)
  list(APPEND SRCS esp32_partition.c)
endif()
if(CONFIG_WATCHDOG)
  list(APPEND SRCS esp32_wdt_lowerhalf.c)
endif()
if(CONFIG_ARCH_HAVE_EXTRA_HEAPS)
  list(APPEND SRCS esp32_extraheaps.c)
endif()
if(CONFIG_ESP32_RTC_HEAP)
  list(APPEND SRCS esp32_rtcheap.c)
endif()
if(CONFIG_ESP32_IRAM_HEAP)
  list(APPEND SRCS esp32_iramheap.c)
endif()
if(CONFIG_ARCH_USE_TEXT_HEAP)
  list(APPEND SRCS esp32_textheap.c)
endif()
if(CONFIG_ESP32_TOUCH)
  list(APPEND SRCS esp32_touch.c)
endif()
if(CONFIG_ESP32_AES_ACCELERATOR)
  list(APPEND SRCS esp32_aes.c)
endif()
if(CONFIG_ESP32_SHA_ACCELERATOR)
  list(APPEND SRCS esp32_sha.c)
endif()
if(CONFIG_CRYPTO_CRYPTODEV_HARDWARE)
  list(APPEND SRCS esp32_crypto.c)
endif()
if(CONFIG_ESP32_OPENETH)
  list(APPEND SRCS esp_openeth.c)
endif()
if(CONFIG_ESPRESSIF_WIFI)
  list(APPEND SRCS esp32_wifi_adapter.c)
endif()
if(CONFIG_ESPRESSIF_BLE)
  list(APPEND SRCS esp32_ble_adapter.c esp32_ble.c)
endif()

target_compile_options(
  arch
  PRIVATE -Wno-undef -Wno-unused-variable -fno-jump-tables
          -fno-tree-switch-conversion -Wno-deprecated-declarations
          -fstrict-volatile-bitfields)

# Temporary: the pinned esp-hal-3rdparty still names CONFIG_SMP_NCPUS, which
# NuttX no longer defines.  Map it to CPU_SETSIZE, the count it stood for.
# Remove this once ESP_HAL_3RDPARTY_VERSION includes
# https://github.com/espressif/esp-hal-3rdparty/pull/22.

target_compile_definitions(arch PRIVATE CONFIG_SMP_NCPUS=CPU_SETSIZE)

target_sources(arch PRIVATE ${SRCS})

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../common/espressif espressif)
