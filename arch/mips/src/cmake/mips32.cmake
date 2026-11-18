# ##############################################################################
# arch/mips/src/cmake/mips32.cmake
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

# MIPS32 CPU-specific flags.  These mirror ARCHCPUFLAGS in
# arch/mips/src/mips32/Toolchain.defs: a 32-bit long/pointer ABI, embedded data
# addressing and software float, pinned to the configured ISA.  -EL forces
# little-endian output regardless of the toolchain's own default endianness.

set(PLATFORM_FLAGS)

list(APPEND PLATFORM_FLAGS -mlong32 -membedded-data -msoft-float)

# No gp-relative small data, as in Toolchain.defs: an extern object defined in
# assembly is in .data, out of the gp window the compiler would assume, and the
# MIPS ELF loader does not handle R_MIPS_GPREL16 in modules.

list(APPEND PLATFORM_FLAGS -G0)

# The ISA follows the CPU core, as MIPS_MARCH does in Toolchain.defs.

if(CONFIG_ARCH_MIPS_M5150
   OR CONFIG_ARCH_MIPS_MICROAPTIV
   OR CONFIG_ARCH_MIPS_XBURST1
   OR CONFIG_ARCH_MIPS_24K)
  list(APPEND PLATFORM_FLAGS -march=mips32r2)
else()
  list(APPEND PLATFORM_FLAGS -march=m4k)
endif()

if(CONFIG_MIPS_MICROMIPS)
  list(APPEND PLATFORM_FLAGS -mmicromips -minterlink-compressed)
endif()

if(CONFIG_ENDIAN_BIG)
  list(APPEND PLATFORM_FLAGS -EB)
else()
  list(APPEND PLATFORM_FLAGS -EL)
endif()

add_compile_options(${PLATFORM_FLAGS})
