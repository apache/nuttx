############################################################################
# boards/arm/gd32h7/gd32h759i-gui/src/Makefile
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

CSRCS = gd32_boot.c gd32_bringup.c

ifeq ($(CONFIG_BOARDCTL),y)
CSRCS += gd32_appinit.c
endif

ifeq ($(CONFIG_BOARDCTL_RESET),y)
CSRCS += gd32_reset.c
endif

ifeq ($(CONFIG_GD32H7_TLI),y)
CSRCS += gd32_lcd.c
endif

ifeq ($(CONFIG_INPUT_GT9XX),y)
CSRCS += gd32_touchscreen.c
endif

ifeq ($(CONFIG_GD32H7_SDIO0),y)
ifeq ($(CONFIG_MMCSD_SDIO),y)
CSRCS += gd32_sdio.c
endif
endif

ifeq ($(CONFIG_GD32H7_OSPI0),y)
ifeq ($(CONFIG_MTD_GD25X512ME),y)
CSRCS += gd32_ospi.c
endif
endif

ifeq ($(CONFIG_GD32H7_USBHS0),y)
ifeq ($(CONFIG_USBDEV),y)
CSRCS += gd32_usbdev.c
endif
endif

include $(TOPDIR)/boards/Board.mk
