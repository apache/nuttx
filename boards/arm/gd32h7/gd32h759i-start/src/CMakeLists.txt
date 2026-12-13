# ##############################################################################
# boards/arm/gd32h7/gd32h759i-start/src/CMakeLists.txt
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

set(SRCS gd32_boot.c gd32_bringup.c)

if(CONFIG_BOARDCTL)
  list(APPEND SRCS gd32_appinit.c)
endif()

if(CONFIG_ARCH_LEDS)
  list(APPEND SRCS gd32_autoleds.c)
else()
  list(APPEND SRCS gd32_userleds.c)
endif()

if(CONFIG_ARCH_BUTTONS)
  list(APPEND SRCS gd32_buttons.c)
endif()

if(CONFIG_GD32H7_USBHS0 AND CONFIG_USBDEV)
  list(APPEND SRCS gd32_usbdev.c)
endif()

if(CONFIG_GD32H7_USBHS0 AND CONFIG_USBHOST)
  list(APPEND SRCS gd32_usbhost.c)
endif()

if(CONFIG_BOARDCTL_RESET)
  list(APPEND SRCS gd32_reset.c)
endif()

if(CONFIG_GD32H7_PWM)
  list(APPEND SRCS gd32_pwm.c)
endif()

if(CONFIG_GD32H7_ADC0)
  list(APPEND SRCS gd32_adc.c)
endif()

if(CONFIG_GD32H7_DAC0)
  list(APPEND SRCS gd32_dac.c)
endif()

if(CONFIG_GD32H7_SPI3)
  list(APPEND SRCS gd32_spi.c)
endif()

if(CONFIG_GD32H7_SDIO1 AND CONFIG_MMCSD_SDIO)
  list(APPEND SRCS gd32_sdio.c)
endif()

if(CONFIG_FAT_DMAMEMORY)
  list(APPEND SRCS gd32_dma_alloc.c)
endif()

if(CONFIG_GD32H7_I2S5)
  list(APPEND SRCS gd32_i2s.c)
endif()

if(CONFIG_GD32H7_OSPI0 AND CONFIG_MTD_GD25)
  list(APPEND SRCS gd32_ospi.c)
endif()

if(CONFIG_GD32H759I_START_OSPI_LOGO)
  list(APPEND SRCS gd32_ospimmap.c)
endif()

target_sources(board PRIVATE ${SRCS})

# The OSPI logo fragment must come before ld.script (INSERT AFTER .data)

set(LDSCRIPTS)
if(CONFIG_GD32H759I_START_OSPI_LOGO)
  list(APPEND LDSCRIPTS "${NUTTX_BOARD_DIR}/scripts/ospimmap.ld")
endif()
list(APPEND LDSCRIPTS "${NUTTX_BOARD_DIR}/scripts/ld.script")
set_property(GLOBAL PROPERTY LD_SCRIPT ${LDSCRIPTS})
