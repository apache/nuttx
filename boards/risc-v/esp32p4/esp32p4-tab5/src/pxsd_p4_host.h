/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/pxsd_p4_host.h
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
 * ESP32-P4 v1.x SDHOST raw-controller backend for NuttX Tab5.
 * Register engine only; clock/pins and DMA-coherent memory are supplied
 * by an OS-specific implementation of pxsd_p4_platform_s.
 * Card writes require a separate, explicit opt-in by the caller.
 ****************************************************************************/

#ifndef __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSD_P4_HOST_H
#define __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSD_P4_HOST_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "pxsdmmc_transfer.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PXSD_P4_SDHOST_BASE 0x50083000u
#define PXSD_P4_CLOCK_PROBE_KHZ 400u
#define PXSD_P4_CLOCK_NORMAL_KHZ 20000u
#define PXSD_P4_DMA_DESCS 2u
#define PXSD_P4_DESC_BYTES 64u

enum reply
{
  NONE,
  R1,
  R1B,
  R2,
  R3,
  R4,
  R5,
  R6,
  R7,
  R1_OCR_APP
};

/* Hardware access and board resources must be provided by NuttX adapter.
 * Multiple independent projects cannot access a single slot simultaneously.
 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct pxsd_p4_platform_s
{
  uint32_t (*reg_read)(void *arg, uintptr_t addr);
  void (*reg_write)(void *arg, uintptr_t addr, uint32_t value);
  uint64_t (*time_us)(void *arg);
  void (*delay_us)(void *arg, unsigned int us);
  /* Physically enable P4 SDMMC clocks, reset and configure IOMUX GPIO39-44
   * in the ESP32-P4 1.x clock/power domain. NEVER take SPI SD at same time.
   * This callback must return error if pins/power/clock are unavailable.
   */

  int (*prepare_p4_slot0)(void *arg); /* power and host clock/reset */
  int (*configure_slot0)(void *arg);  /* pads after controller reset */

  /* PLL160M SDIO-LS root clock; divider=10 for 400k, 8 for 20MHz. */

  int (*set_root_divider)(void *arg, unsigned divider);

  /* SD-mode DAT3 GPIO42 is held high until ACMD6 succeeds. */

  int (*connect_dat3_native)(void *arg);
  void *(*dma_alloc)(void *arg, size_t alignment, size_t bytes);
  void (*dma_free)(void *arg, void *buffer);
  bool (*dma_capable)(void *arg, const void *buffer, size_t bytes);
  int (*dma_sync_for_device)(void *arg, void *ptr, size_t bytes);
  int (*dma_sync_from_device)(void *arg, void *ptr, size_t bytes);
  /* Optional direct CPU alias for the isolated descriptor allocation only.
   * Hardware DBADDR and chaining still use the original DMA bus address.
   */

  volatile void *(*desc_cpu_view)(void *arg, void *ptr, size_t bytes);
  int (*lock)(void *arg);
  void (*unlock)(void *arg);
};

/* One raw hardware descriptor, aligned to the P4 64-byte D-cache line.
 * Compatible with sdmmc_desc_s from ESP-IDF v5.5.4 for P4 HW_VER1.
 */

struct pxsd_p4_desc_s
{
  uint32_t ctrl;
  uint32_t bytes;
  uint32_t buf;
  uint32_t next;
  uint32_t pad[12];
};

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
/* Shared host admission is serialized by the platform mutex. */

enum pxsd_owner_e
{
  PXSD_OWNER_NONE,
  PXSD_OWNER_SD,
  PXSD_OWNER_C6
};

#endif
struct pxsd_p4_host_s
{
  struct pxsd_p4_platform_s ops;
  void *opaque;
  struct pxsd_p4_desc_s *desc;
  uint8_t *scr_dma;
  uint32_t rca;
  uint32_t ocr;
  uint32_t cid[4];
  unsigned max_khz;
  bool memory_write_supported; /* CSD CCC and write protection */
  uint8_t ssr[64];
  uint64_t capacity_sectors;
  uint32_t last_hw_status;
  uint32_t last_dma_status;
  bool is_sdhc;
  bool supports4;
  bool one_bit_ready;
  bool counted;
  bool tail_complete; /* One subsequent status command only */
  bool active;
  bool poisoned;
  bool fault_locked;
  unsigned state;
  unsigned last_cmd;
  unsigned failed_state;
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  enum pxsd_owner_e owner;
  bool shared_live;
  uint32_t shared_profile[7];
#endif
};

/* Initializes real SDHOST controller and SD card in 1bit / 400kHz mode.
 * Only available when the legacy SPI slot has been entirely released.
 * Returns negative errno on any failure; never publishes a block device.
 */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

int pxsd_p4_host_start(struct pxsd_p4_host_s *h,
                       const struct pxsd_p4_platform_s *ops, void *opaque);
void pxsd_p4_host_release(struct pxsd_p4_host_s *h);

/* R2 transport callbacks. pxsd_transport_switch4() owns the ACMD6 order. */

int pxsd_p4_card_width(void *host, unsigned width);
int pxsd_p4_host_width(void *host, unsigned width);
int pxsd_p4_clock(void *host, unsigned khz);
int pxsd_p4_read_dma(void *host, uint32_t lba, unsigned sectors,
                     void *dma_buf);

int pxsd_p4_dma_invalidate(void *host, void *ptr, size_t bytes);
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
int pxsd_p4_claim(struct pxsd_p4_host_s *h, enum pxsd_owner_e owner);
int pxsd_p4_retire(struct pxsd_p4_host_s *h, enum pxsd_owner_e owner);
int pxsd_p4_share_enable(struct pxsd_p4_host_s *h);
int pxsd_p4_share_width(struct pxsd_p4_host_s *h, unsigned width);
#endif
int pxsd_p4_lock(void *host);
void pxsd_p4_unlock(void *host);
void *pxsd_p4_dma_alloc(void *host, size_t align, size_t bytes);
void pxsd_p4_dma_free(void *host, void *ptr);
bool pxsd_p4_dma_capable(void *host, const void *ptr, size_t n);
void pxsd_p4_fill_transfer_ops(struct pxsd_host_ops_s *ops);

int pxsd_continuous_clock(struct pxsd_p4_host_s *h, bool on);
int pxsd_request(struct pxsd_p4_host_s *h, unsigned op, uint32_t arg,
                   enum reply reply, void *buf, unsigned n, unsigned block,
                   uint32_t out[4]);
int pxsd_app(struct pxsd_p4_host_s *h, unsigned cmd, uint32_t arg,
               enum reply type, void *data, unsigned len, uint32_t r[4]);
int pxsd_card_ready(struct pxsd_p4_host_s *h);
int pxsd_card_capacity(struct pxsd_p4_host_s *h, const uint32_t r[4]);
unsigned pxsd_csd_speed_khz(uint32_t csd_hi);
int tab5_sdio_register(struct pxsd_p4_host_s *host,
                       struct pxsd_transport_s *bus);

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
int pxsd_p4_c6_rate(struct pxsd_p4_host_s *h, bool fast);
int pxsd_p4_slot1_prepare_locked(struct pxsd_p4_host_s *h);
int pxsd_p4_slot1_width(struct pxsd_p4_host_s *h, unsigned width);
int pxsd_p4_slot1_command(struct pxsd_p4_host_s *h, unsigned op,
                                 uint32_t arg, unsigned bits, bool crc,
                                 bool write, void *buf, size_t n,
                                 uint32_t *response, unsigned timeout_ms);

#endif
#endif /* __BOARDS_RISCV_ESP32P4_ESP32P4_TAB5_SRC_PXSD_P4_HOST_H */
