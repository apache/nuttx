############################################################################
# boards/arm/pp502x/apple-ipod-video/src/Makefile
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

CSRCS = pp502x_boot.c

ifeq ($(CONFIG_DEV_GPIO),y)
CSRCS += pp502x_gpio.c
endif

ifeq ($(CONFIG_APPLE_IPOD_VIDEO_LCD),y)
CSRCS += pp502x_lcd.c
endif

ifeq ($(CONFIG_PP502X_PWM),y)
CSRCS += pp502x_pwm.c
endif

ifeq ($(CONFIG_AUDIO_TONE),y)
CSRCS += pp502x_tone.c
endif

ifeq ($(CONFIG_RTC_PCF50605),y)
CSRCS += pp502x_rtc.c
endif

include $(TOPDIR)/boards/Board.mk
