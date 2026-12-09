############################################################################
# boards/arm/efr32/xg24-ek2703a/src/Makefile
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

CSRCS = efr32_boot.c efr32_bringup.c

ifeq ($(CONFIG_BOARDCTL),y)
CSRCS += efr32_appinit.c
endif

ifeq ($(CONFIG_ARCH_LEDS),y)
CSRCS += efr32_autoleds.c
else
CSRCS += efr32_userleds.c
endif

ifeq ($(CONFIG_ARCH_BUTTONS),y)
CSRCS += efr32_buttons.c
endif

ifeq ($(CONFIG_EFR32_EUSART1_ISSPI),y)
CSRCS += efr32_spi.c
endif

ifeq ($(CONFIG_EFR32_IADC0),y)
CSRCS += efr32_adc.c
endif

include $(TOPDIR)/boards/Board.mk
