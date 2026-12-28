############################################################################
# arch/arm/src/gd32w51x/Sdk.mk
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

# Locates the GigaDevice GD32W51x Wi-Fi SDK and exposes it under chip/sdk.
#
# By default the part of the SDK that this port uses (gd32w51x_wifi_lib) is
# fetched at "context" time, pinned to a validated commit, so that CI builds
# with nothing preinstalled.  Same model as the GD32VW55x port
# (arch/risc-v/src/gd32vw55x/Sdk.mk).
# CONFIG_GD32W51X_WIFI_SDK_PATH overrides it with a local copy.  A copy with
# another build of the library is reported by the checksum below.
#
# The Wi-Fi MAC firmware is the prebuilt libgd32w51x_wifi.a; the port
# depends on its ABI (struct layout, sys_* facade), so the commit is pinned
# and the checksum of the library is checked.

GDWIFI_SDK_REPO = gd32w51x_wifi_lib

ifndef GDWIFI_SDK_URL
  GDWIFI_SDK_URL = https://github.com/JorgeGzm/gd32w51x_wifi_lib.git
endif

ifndef GDWIFI_SDK_VERSION
  GDWIFI_SDK_VERSION = 5a8d7765d6dbbc12171994344b1542c2992fb06b
endif

# SHA-256 of the validated NSPE/WIFI_IOT/lib/GCC/libgd32w51x_wifi.a

GDWIFI_LIB_SHA256 = 314090d0a9fb5c792a48f541ed220db85d29fd3a2b2b3c0b013fd4db13fef2ea
GDWIFI_LIB_PATH   = NSPE$(DELIM)WIFI_IOT$(DELIM)lib$(DELIM)GCC$(DELIM)libgd32w51x_wifi.a

# arch/arm/src/Makefile includes chip/Make.defs before it defines
# ARCH_SRCDIR: build the chip path from TOPDIR.

GDWIFI_CHIPDIR = $(TOPDIR)$(DELIM)arch$(DELIM)arm$(DELIM)src$(DELIM)gd32w51x

GDWIFI_SDK := $(patsubst "%",%,$(CONFIG_GD32W51X_WIFI_SDK_PATH))

ifeq ($(GDWIFI_SDK),)

GDWIFI_SDK = $(GDWIFI_CHIPDIR)$(DELIM)$(GDWIFI_SDK_REPO)

# The SDK is fetched in a temporary directory, renamed at the end: an
# interrupted or failed fetch leaves no SDK to build from.

chip/$(GDWIFI_SDK_REPO):
	$(Q) echo "Fetching the GigaDevice GD32W51x Wi-Fi SDK ($(GDWIFI_SDK_VERSION))"
	$(Q) rm -rf $@.tmp
	$(Q) git init --quiet $@.tmp
	$(Q) for i in 1 2 3 4 5; do \
		git -C $@.tmp fetch --quiet --depth 1 $(GDWIFI_SDK_URL) \
		  $(GDWIFI_SDK_VERSION) && break; \
		if [ $$i -eq 5 ]; then rm -rf $@.tmp; exit 1; fi; \
		sleep 2; \
	done
	$(Q) git -C $@.tmp checkout --quiet FETCH_HEAD
	$(Q) mv $@.tmp $@

context:: chip/$(GDWIFI_SDK_REPO)

distclean::
	$(call DELDIR, chip/$(GDWIFI_SDK_REPO))
	$(call DELDIR, chip/$(GDWIFI_SDK_REPO).tmp)

endif

# Expose the SDK under chip/sdk so the source paths stay in-tree relative

SDKDIR = chip$(DELIM)sdk
NSPE   = $(SDKDIR)$(DELIM)NSPE

# A different library than the validated one builds, but its ABI is
# unknown: say so instead of failing later in a way that does not point
# at the cause.

context::
	$(Q) ln -sfn $(GDWIFI_SDK) $(GDWIFI_CHIPDIR)$(DELIM)sdk
	$(Q) if command -v sha256sum > /dev/null 2>&1; then \
		sha="sha256sum"; \
	else \
		sha="shasum -a 256"; \
	fi; \
	if [ -f $(GDWIFI_SDK)$(DELIM)$(GDWIFI_LIB_PATH) ] && \
	   ! echo "$(GDWIFI_LIB_SHA256)  $(GDWIFI_SDK)$(DELIM)$(GDWIFI_LIB_PATH)" | \
	     $$sha --check --status; then \
		echo "WARNING: $(GDWIFI_LIB_PATH) is not the validated build" \
		     "(sha256 $(GDWIFI_LIB_SHA256))"; \
	fi

distclean::
	$(call DELFILE, $(GDWIFI_CHIPDIR)$(DELIM)sdk)
