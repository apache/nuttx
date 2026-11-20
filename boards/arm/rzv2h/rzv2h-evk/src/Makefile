############################################################################
# boards/arm/rzv2h/rzv2h-evk/src/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################

include $(TOPDIR)/Make.defs

############################################################################
# Core board initialization files
############################################################################

CSRCS = rzv2h_boot.c rzv2h_bringup.c

# Application examples support
ifeq ($(CONFIG_RZV2H_EXAMPLE_SUPPORT),y)
CSRCS += rzv2h_appexamples.c
endif

############################################################################
# Board-specific initialization
############################################################################

# Application initialization
ifeq ($(CONFIG_BOARDCTL),y)
CSRCS += rzv2h_appinit.c
endif

# Button/Switch support
ifeq ($(CONFIG_ARCH_BUTTONS),y)
CSRCS += rzv2h_buttons.c
endif

# LED support
ifeq ($(CONFIG_ARCH_LEDS),y)
CSRCS += rzv2h_autoleds.c
else
CSRCS += rzv2h_userleds.c
endif

ifeq ($(CONFIG_DEV_GPIO),y)
CSRCS += rzv2h_gpio.c
endif

ifeq ($(CONFIG_RZV2H_QSPI),y)
CSRCS += rzv2h_qspi.c
endif

ifeq ($(CONFIG_RZV2H_RPTUN),y)
CSRCS += rzv2h_rptun.c rzv2h_rsctable.c
endif
############################################################################
# Peripheral driver initialization
############################################################################

ifeq ($(CONFIG_RZV2H_GBETH),y)
CSRCS += rzv2h_gbeth.c
endif

ifeq ($(CONFIG_RZV2H_SPI_B),y)
CSRCS += rzv2h_spi.c
endif

ifeq ($(CONFIG_RZV2H_ADC),y)
CSRCS += rzv2h_adc.c
endif

############################################################################
# Example applications
############################################################################

ifeq ($(CONFIG_RZV2H_SDIO),y)
CSRCS += rzv2h_sdio.c
endif

include $(TOPDIR)/boards/Board.mk
