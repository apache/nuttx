############################################################################
# arch/arm/src/gd32w51x/gdwifi/Wireless.mk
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

# Build of the GD32W51x Wi-Fi: the prebuilt MAC library of the GigaDevice
# SDK (located by Sdk.mk), the SDK sources it needs, and the NuttX driver.
#
# Flags of the vendor demo (compile_commands.json of its GCC build):
# PLATFORM_OS_<os> is the only global definition, the rest comes from the
# SDK configuration headers; char is unsigned, which the NuttX ARM
# toolchain flags already give, and enums are int-sized (-fno-short-enums
# below).
#
# The SDK flags and include directories only apply to the SDK side
# sources: per-file <source>_CFLAGS for the COMPILE macro, and
# target-specific CFLAGS for their dependency files (the .ddc rule only
# passes CFLAGS).  The SDK directories go in with -iquote: the SDK has
# headers named like system ones (malloc.h, ...) which must not shadow
# <malloc.h> and friends.  The paths are built from GDWIFI_CHIPDIR (Sdk.mk,
# from TOPDIR) because arch/arm/src/Makefile only defines ARCH_SRCDIR after
# this file.

GDWIFI_DIR = chip$(DELIM)gdwifi
GDWIFI_IOT = $(NSPE)$(DELIM)WIFI_IOT
GDWIFI_FW  = $(NSPE)$(DELIM)Firmware
GDWIFI_TOP = $(GDWIFI_CHIPDIR)$(DELIM)sdk
GDWIFI_INC = $(GDWIFI_TOP)$(DELIM)NSPE$(DELIM)WIFI_IOT
GDWIFI_FWI = $(GDWIFI_TOP)$(DELIM)NSPE$(DELIM)Firmware

GDWIFI_IQUOTE  = $(GDWIFI_CHIPDIR)$(DELIM)gdwifi
GDWIFI_IQUOTE += $(GDWIFI_TOP)$(DELIM)config
GDWIFI_IQUOTE += $(GDWIFI_TOP)$(DELIM)ROM-EXPORT$(DELIM)source
GDWIFI_IQUOTE += $(GDWIFI_TOP)$(DELIM)ROM-EXPORT$(DELIM)platform
GDWIFI_IQUOTE += $(addprefix $(GDWIFI_INC)$(DELIM),app bsp common wifi)
GDWIFI_IQUOTE += $(GDWIFI_FWI)$(DELIM)CMSIS$(DELIM)GD$(DELIM)GD32W51x$(DELIM)Include
GDWIFI_IQUOTE += $(GDWIFI_FWI)$(DELIM)CMSIS$(DELIM)ARM$(DELIM)cmsis
GDWIFI_IQUOTE += $(GDWIFI_FWI)$(DELIM)CMSIS$(DELIM)DSP_Lib_v1.16.2$(DELIM)include
GDWIFI_IQUOTE += $(GDWIFI_FWI)$(DELIM)GD32W51x_standard_peripheral$(DELIM)Include
GDWIFI_IQUOTE += $(GDWIFI_FWI)$(DELIM)GD32W51x_standard_peripheral$(DELIM)Source
GDWIFI_IQUOTE += $(addprefix $(GDWIFI_FWI)$(DELIM)GD32W51x_wifi_driver$(DELIM),osal inc cmn soc)

GDWIFI_CFLAGS  = -DPLATFORM_OS_NUTTX
GDWIFI_CFLAGS += $(foreach d,$(GDWIFI_IQUOTE),-iquote $(d))

# The third-party SDK sources are not NuttX-warning-clean (the driver
# sources are)

GDWIFI_WNOFLAGS  = -Wno-undef -Wno-format -Wno-shadow -Wno-strict-prototypes
GDWIFI_WNOFLAGS += -Wno-unused-function -Wno-unused-variable

# The OS wrapper: NuttX kernel code that implements the SDK facade

GDWIFI_OSSRCS = $(GDWIFI_DIR)$(DELIM)wrapper_nuttx.c

# SDK side: driver half and SDK sources.
#
#  - The MAC library is built with int-sized enums (-fno-short-enums, like
#    the whole vendor demo), while arm-none-eabi-gcc defaults to variable
#    size enums: everything that shares the structures of the library
#    (wifi_scan_info, wifi_ssid_config, ...) must use int-sized enums too.
#    Only plain types cross to the NuttX half (gdwifi_sdk.h).
#  - They include the CMSIS header of the vendor, whose ErrStatus enum
#    declares ERROR like <sys/types.h> does: gdwifi_sdk_prefix.h, included
#    first, renames the vendor one.

GDWIFI_CSRCS  = $(GDWIFI_DIR)$(DELIM)gdwifi_sdk.c
GDWIFI_CSRCS += $(GDWIFI_DIR)$(DELIM)gdwifi_spl.c
GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)common$(DELIM)wrapper_os.c
GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)common$(DELIM)wakelock.c
GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)common$(DELIM)dlist.c

# bsp_wlan.c includes bsp_gd32w51x.c

GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)bsp$(DELIM)bsp_wlan.c
GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)bsp$(DELIM)rf_efuse.c

# CMSIS DSP functions used by the RF calibration of the MAC library

GDWIFI_DSP  = arm_bitreversal arm_bitreversal2 arm_cfft_f32 arm_cfft_radix2_f32
GDWIFI_DSP += arm_cfft_radix4_f32 arm_cfft_radix8_f32 arm_common_tables
GDWIFI_DSP += arm_const_structs arm_cos_f32 arm_sin_cos_f32 arm_sin_f32
GDWIFI_CSRCS += $(foreach f,$(GDWIFI_DSP),$(GDWIFI_FW)$(DELIM)CMSIS$(DELIM)DSP_Lib_v1.16.2$(DELIM)source$(DELIM)$(f).c)

GDWIFI_SDKFLAGS  = $(GDWIFI_CFLAGS) -fno-short-enums
GDWIFI_SDKFLAGS += -include $(GDWIFI_CHIPDIR)$(DELIM)gdwifi$(DELIM)gdwifi_sdk_prefix.h

# WPA3 (SAE): the big number and elliptic curve helpers of the library
# (wpas_sae_crypto_mbedtls.c) on the parts of the SDK mbedTLS they use,
# with the mbedTLS configuration of the SDK.  Its PKCAU acceleration is
# selected at run time (mbedtls_hwpka_flag), off by default: software.
# Without WPA3 the helpers fail (gdwifi_nosae.c).

ifeq ($(CONFIG_GD32W51X_WIFI_WPA3),y)
GDWIFI_MBEDTLS = $(GDWIFI_IOT)$(DELIM)network$(DELIM)mbedtls
GDWIFI_IQUOTE += $(GDWIFI_INC)$(DELIM)network$(DELIM)mbedtls$(DELIM)include
GDWIFI_IQUOTE += $(GDWIFI_INC)$(DELIM)network$(DELIM)mbedtls$(DELIM)library

GDWIFI_MBEDTLS_SRCS  = bignum bignum_core ecp ecp_curves constant_time
GDWIFI_MBEDTLS_SRCS += platform platform_util

GDWIFI_CSRCS += $(GDWIFI_IOT)$(DELIM)wifi$(DELIM)wpas_sae_crypto_mbedtls.c
GDWIFI_CSRCS += $(foreach f,$(GDWIFI_MBEDTLS_SRCS),$(GDWIFI_MBEDTLS)$(DELIM)library$(DELIM)$(f).c)
else
GDWIFI_CSRCS += $(GDWIFI_DIR)$(DELIM)gdwifi_nosae.c
endif

$(foreach f,$(GDWIFI_OSSRCS),$(eval $(f)_CFLAGS += $(GDWIFI_CFLAGS)))
$(GDWIFI_OSSRCS:.c=.ddc): CFLAGS += $(GDWIFI_CFLAGS)
$(foreach f,$(GDWIFI_CSRCS),$(eval $(f)_CFLAGS += $(GDWIFI_SDKFLAGS)))
$(GDWIFI_CSRCS:.c=.ddc): CFLAGS += $(GDWIFI_SDKFLAGS)

GDWIFI_OWNSRCS  = $(GDWIFI_DIR)$(DELIM)gdwifi_sdk.c
GDWIFI_OWNSRCS += $(GDWIFI_DIR)$(DELIM)gdwifi_nosae.c
GDWIFI_3RDSRCS  = $(filter-out $(GDWIFI_OWNSRCS),$(GDWIFI_CSRCS))

$(foreach f,$(GDWIFI_3RDSRCS),$(eval $(f)_CFLAGS += $(GDWIFI_WNOFLAGS)))
$(GDWIFI_3RDSRCS:.c=.ddc): CFLAGS += $(GDWIFI_WNOFLAGS)

CHIP_CSRCS += $(GDWIFI_OSSRCS) $(GDWIFI_CSRCS)

# NuttX side: the wlan0 network device (NuttX headers only)

CHIP_CSRCS += $(GDWIFI_DIR)$(DELIM)gdwifi_netdev.c

# The MAC library.  Its printf() calls run in kernel threads, which have no
# stdio streams: a copy of the library with them renamed to gdwifi_printf()
# (gdwifi_sdk.c, to the NuttX log) is linked instead of the original.

GDWIFI_LIB    = $(GDWIFI_TOP)$(DELIM)NSPE$(DELIM)WIFI_IOT$(DELIM)lib$(DELIM)GCC$(DELIM)libgd32w51x_wifi.a
GDWIFI_NXLIB  = $(GDWIFI_CHIPDIR)$(DELIM)gdwifi$(DELIM)libgdwifi.a

$(GDWIFI_NXLIB): $(GDWIFI_LIB)
	$(Q) $(OBJCOPY) --redefine-sym printf=gdwifi_printf $< $@

context:: $(GDWIFI_NXLIB)

distclean::
	$(call DELFILE, $(GDWIFI_NXLIB))

EXTRA_LIBPATHS += -L $(GDWIFI_CHIPDIR)$(DELIM)gdwifi
EXTRA_LIBS     += -lgdwifi

# The int-sized enums of the SDK side are deliberate (see above), as in the
# link of the vendor demo

LDFLAGS += --no-enum-size-warning
