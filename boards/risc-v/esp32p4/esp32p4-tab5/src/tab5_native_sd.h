/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/tab5_native_sd.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_TAB5_NATIVE_SD_H
#define __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_TAB5_NATIVE_SD_H

/* Called once by board bring-up, after LCD and touch initialization. */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

int tab5_native_sd_initialize(void);
#ifdef CONFIG_PXSD_P4_WRITE
int tab5_sdio_writable(void);
#endif

#endif /* __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_TAB5_NATIVE_SD_H */
