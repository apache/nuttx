/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/pxsdmmc_transfer.h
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
 * ESP32-P4 Tab5 SDMMC native-port transfer core, R2.
 * Pure C99, usable by NuttX block adapter. NOT a hardware host driver.
 ****************************************************************************/

#ifndef __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSDMMC_TRANSFER_H
#define __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSDMMC_TRANSFER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PXSD_SECTOR_SIZE 512u
#define PXSD_DMA_ALIGNMENT 64u
#define PXSD_DMA_CHUNK_BYTES 8192u
#define PXSD_DMA_CHUNK_SECTORS (PXSD_DMA_CHUNK_BYTES / PXSD_SECTOR_SIZE)
#define PXSD_TAB5_SLOT 0u
#define PXSD_TAB5_CLK_GPIO 43u
#define PXSD_TAB5_CMD_GPIO 44u
#define PXSD_TAB5_D0_GPIO 39u
#define PXSD_TAB5_D1_GPIO 40u
#define PXSD_TAB5_D2_GPIO 41u
#define PXSD_TAB5_D3_GPIO 42u

/****************************************************************************
 * Public Types
 ****************************************************************************/

enum pxsd_state_e
{
  PXSD_UNINITIALIZED = 0,
  PXSD_ONE_BIT = 1,
  PXSD_FOUR_BIT = 4,
  PXSD_POISONED = -1
};

/* All callbacks return zero on success or a negative errno on failure.
 * The host must supply a DMA-capable ALIGNED buffer, not merely PSRAM.
 * Invalidate *after* a successful device->memory DMA and *before* CPU copy.
 * A mutex must protect the full read operation including the scratch
 * buffer.
 */

struct pxsd_host_ops_s
{
  void *(*dma_alloc)(void *opaque, size_t align, size_t bytes);
  void (*dma_free)(void *opaque, void *buffer);
  bool (*dma_capable)(void *opaque, const void *buffer, size_t bytes);
  int (*invalidate_after_read)(void *opaque, void *buffer, size_t bytes);
  int (*read_sectors_dma)(void *opaque, uint32_t lba, unsigned int sectors,
                          void *buffer);
  int (*set_card_bus_width)(void *opaque, unsigned int width);
  int (*set_host_bus_width)(void *opaque, unsigned int width);
  int (*set_card_clock_khz)(void *opaque, unsigned int khz);
  int (*lock)(void *opaque);
  void (*unlock)(void *opaque);

  /* Optional; synchronous completion before returning, same mutex. */

  int (*write_sectors_dma)(void *opaque, uint32_t lba, unsigned sectors,
                           void *buffer);
  int (*sync_write)(void *opaque);
};

struct pxsd_transport_s
{
  struct pxsd_host_ops_s op;
  void *opaque;
  uint8_t *dma_buffer;
  unsigned int
      dma_chunk_sectors; /* Dynamically fitted to DMA-capable heap */
  uint64_t capacity_sectors;
  enum pxsd_state_e state;
  bool initialized;
  bool owns_dma;
  bool write_enabled; /* Explicit development opt-in, default false. */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

int pxsd_transport_init(struct pxsd_transport_s *p,
                        const struct pxsd_host_ops_s *op, void *opaque,
                        uint64_t capacity_sectors);
void pxsd_transport_deinit(struct pxsd_transport_s *p);
/* Call ONLY after board pins and SD card have been verified to support
 * 4bit. Exactly the R12 ordering: card clock 400kHz -> ACMD6 -> host 4bit
 * -> 20MHz. Any failure after ACMD6 permanently poisons this session to
 * avoid a card/host bus-width mismatch. Reinitialization is required.
 */

int pxsd_transport_switch4(struct pxsd_transport_s *p, bool pins_ok,
                           bool card_supports4);
/* Read-only. Zero-length transfer returns zero. On error do not use the
 * destination bytes; a failed transfer may have partially filled it.
 */

int pxsd_transport_read(struct pxsd_transport_s *p, uint64_t lba,
                        unsigned int sectors, void *dst);
#endif /* __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSDMMC_TRANSFER_H */
