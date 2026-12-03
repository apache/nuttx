#!/usr/bin/env sh
############################################################################
# boards/arm/stm32n6/stm32n6570-dk/scripts/userimage.sh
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

# The boot ROM loads one image of at most 511 KiB.  Put nuttx_user.bin into
# nuttx.bin at offset $1 if it fits.

off=$1
size=$(wc -c < nuttx_user.bin)

if [ $((off + size)) -le 523264 ]; then
  echo "CP: nuttx.bin (kernel and user)"
  dd if=nuttx_user.bin of=nuttx.bin bs=1 conv=notrunc status=none seek="$off"
else
  echo "nuttx_user.bin exceeds the boot ROM payload, run it from SRAM"
fi
