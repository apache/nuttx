/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_sdio.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/wdog.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/sdio.h>
#include <nuttx/wqueue.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>
#include <nuttx/mmcsd.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>

#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_sdio.h"
#include "gd32h7_gpio.h"
#include "gd32h7_sdio.h"

#if defined(CONFIG_GD32H7_SDIO0) || defined(CONFIG_GD32H7_SDIO1)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* This driver is derived from the STM32 SDMMC v2 driver
 * (arch/arm/src/common/stm32/stm32_sdmmc_v2.c): the GD32H7 SDIO has the
 * register layout of the STM32H7 SDMMC under other names (GD32H73x_75x
 * User Manual Rev1.8, chapter 36).  Only the IDMA path is kept, so every
 * data transfer goes through the internal DMA, and SD I/O cards are not
 * supported (the SDIO has no SDIOEN/RWSTART bits in DATACTL).
 *
 * The IDMA of both SDIOs reaches the AXI SRAM, only the one of SDIO1
 * reaches SRAM0/1, and none reaches the ITCM and the DTCM (User Manual
 * Table 1-1).  It also reaches the SDRAM, but the driver does not use it
 * there: while the TLI and the CPU load the SDRAM, the IDMA does not empty
 * the RX FIFO in time at 50 MHz.  The hardware flow control then hides the
 * overrun, but some words of the buffer get old FIFO data without any error
 * flag.
 *
 * A buffer that the IDMA cannot use, or one that is not aligned to the data
 * cache lines, goes through a bounce buffer when
 * CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER is set and is refused otherwise.
 *
 * Required system configuration options:
 *
 *   CONFIG_SCHED_WORKQUEUE -- Callback support requires work queue support.
 *
 * Driver-specific configuration options:
 *
 *   CONFIG_SDIO_MUXBUS - Setting this configuration enables some locking
 *     APIs to manage concurrent accesses on the SDIO bus.  This is not
 *     needed for the simple case of a single SD card, for example.
 *   CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER - Enable an IDMA-accessible
 *     buffer for client memory that IDMA cannot reach or that does not meet
 *     data-cache alignment requirements.
 *   CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BLOCKS - Size of each bounce buffer in
 *     512-byte blocks.
 *   CONFIG_GD32H7_SDIOn_WIDTH_D1_ONLY - Force the driver to operate with
 *     only a single data line (the default is to use all 4 SD data lines).
 *   CONFIG_GD32H7_SDIOn_SD_HS_MODE - Report the SD high speed mode.
 *   CONFIG_GD32H7_SDIOn_PULLUP - Enable the internal pull-up resistors of
 *     CMD and D0-D3, for card modules that do not have them.
 *
 * The board.h header file provides:
 *
 *   BOARD_SDIO_CLKSEL         Kernel clock of the SDIOs: 0 PLL0Q, 1 PLL1R
 *   BOARD_SDIO_FREQUENCY      Frequency of that kernel clock (CK_SDIO)
 *   BOARD_SDIO_INIT_CLKDIV    SDIO_CLKCTL_DIV(n) for the 400 kHz init
 *   BOARD_SDIO_MMCXFR_CLKDIV  SDIO_CLKCTL_DIV(n) for MMC transfers
 *   BOARD_SDIO_SDXFR_CLKDIV   SDIO_CLKCTL_DIV(n) for SD transfers
 *   BOARD_SDIO_SDXFR_HS_CLKDIV (with SD_HS_MODE) for SD high speed
 */

/* If there are 2 SDIO enabled, then Slot 0 is SDIO0, and Slot 1 is SDIO1.
 * If there is only 1 SDIO, then Slot 0 is assigned to the defined SDIO,
 * hence, if only SDIO1 is defined it will be slot 0.
 */

#if !defined(CONFIG_GD32H7_SDIO0)
#  define SDIO1_SLOT  0
#else
#  define SDIO1_SLOT  1
#endif

#if !defined(CONFIG_SCHED_WORKQUEUE) || !defined(CONFIG_SCHED_HPWORK)
#  error "Callback support requires CONFIG_SCHED_WORKQUEUE and CONFIG_SCHED_HPWORK"
#endif

#ifdef CONFIG_GD32H7_SDIO0_PULLUP
#  define SDIO0_PULL(g)  (((g) & ~GPIO_CFG_PUPD_MASK) | GPIO_CFG_PUPD_PULLUP)
#else
#  define SDIO0_PULL(g)  (g)
#endif

#ifdef CONFIG_GD32H7_SDIO1_PULLUP
#  define SDIO1_PULL(g)  (((g) & ~GPIO_CFG_PUPD_MASK) | GPIO_CFG_PUPD_PULLUP)
#else
#  define SDIO1_PULL(g)  (g)
#endif

/* Data cache maintenance */

#if defined(CONFIG_ARCH_DCACHE)
#  define SDIO_HAVE_DCACHE 1
#  if defined(CONFIG_ARCH_DCACHE_WRITETHROUGH)
#    define SDIO_DCACHE_WRITETHROUGH 1
#  endif
#endif

#define SDIO_DCACHE_LINESIZE ARCH_DCACHE_LINESIZE

/* Memory that the IDMA uses: the AXI SRAM, with the part of the shared RAM
 * given to it, and SRAM0/1 (SDIO1 only).
 */

#define GD32_SDIO_IDMA_AXI_START   GD32H7_AXISRAM_BASE
#define GD32_SDIO_IDMA_AXI_END     (GD32H7_AXISRAM_BASE + GD32H7_AXISRAM_SIZE)
#define GD32_SDIO_IDMA_SRAM_START  GD32H7_SRAM0_BASE
#define GD32_SDIO_IDMA_SRAM_END    (GD32H7_SRAM1_BASE + GD32H7_SRAM1_SIZE)

/* Kernel clock *************************************************************/

#if !defined(BOARD_SDIO_FREQUENCY) || !defined(BOARD_SDIO_CLKSEL)
#  error "board.h must provide BOARD_SDIO_FREQUENCY and BOARD_SDIO_CLKSEL"
#endif

#define GD32_SDIO_CLK BOARD_SDIO_FREQUENCY

/* SDIO_CLK changes on the rising edge of CK_SDIO unless board.h selects the
 * falling edge with BOARD_SDIO_CLKCTL_EDGE = SDIO_CLKCTL_CLKEDGE.
 */

#ifdef BOARD_SDIO_CLKCTL_EDGE
#  define GD32_SDIO_CLKCTL_EDGE BOARD_SDIO_CLKCTL_EDGE
#else
#  define GD32_SDIO_CLKCTL_EDGE 0
#endif

/* A divider n of board.h gives SDIO_CLK = CK_SDIO / (2 * n), and n = 0
 * gives CK_SDIO.  Stop the build when a divider gives a card clock above
 * 400 kHz for the identification, 20 MHz for MMC, 25 MHz for SD or 50 MHz
 * for SD high speed: a faster CK_SDIO (a GD32H789 at 700 MHz, for example)
 * needs larger dividers.
 */

#define GD32_SDIO_CARDCLK(d) \
  (((d) & SDIO_CLKCTL_DIV_MASK) == 0 ? BOARD_SDIO_FREQUENCY : \
   BOARD_SDIO_FREQUENCY / (2 * ((d) & SDIO_CLKCTL_DIV_MASK)))

#if GD32_SDIO_CARDCLK(BOARD_SDIO_INIT_CLKDIV) > 400000
#  error "BOARD_SDIO_INIT_CLKDIV gives an SDIO clock above 400 kHz"
#endif

#if GD32_SDIO_CARDCLK(BOARD_SDIO_MMCXFR_CLKDIV) > 20000000
#  error "BOARD_SDIO_MMCXFR_CLKDIV gives an SDIO clock above 20 MHz"
#endif

#if GD32_SDIO_CARDCLK(BOARD_SDIO_SDXFR_CLKDIV) > 25000000
#  error "BOARD_SDIO_SDXFR_CLKDIV gives an SDIO clock above 25 MHz"
#endif

#if defined(BOARD_SDIO_SDXFR_HS_CLKDIV) && \
    GD32_SDIO_CARDCLK(BOARD_SDIO_SDXFR_HS_CLKDIV) > 50000000
#  error "BOARD_SDIO_SDXFR_HS_CLKDIV gives an SDIO clock above 50 MHz"
#endif

/* Mode dependent settings, from the clock divisors of board.h */

#define GD32_SDIO_CLKCTL_INIT        (BOARD_SDIO_INIT_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_BUSMODE_1BIT)
#define GD32_SDIO_CLKCTL_MMCXFR      (BOARD_SDIO_MMCXFR_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_CLKPWRSAV | \
                                      SDIO_CLKCTL_BUSMODE_1BIT)
#define GD32_SDIO_CLKCTL_MMCXFR4     (BOARD_SDIO_MMCXFR_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_CLKPWRSAV | \
                                      SDIO_CLKCTL_BUSMODE_4BIT)
#define GD32_SDIO_CLKCTL_SDXFR       (BOARD_SDIO_SDXFR_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_CLKPWRSAV | \
                                      SDIO_CLKCTL_BUSMODE_1BIT)
#define GD32_SDIO_CLKCTL_SDWIDEXFR   (BOARD_SDIO_SDXFR_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_CLKPWRSAV | \
                                      SDIO_CLKCTL_BUSMODE_4BIT)
#define GD32_SDIO_CLKCTL_SDWIDEXFR_HS (BOARD_SDIO_SDXFR_HS_CLKDIV | \
                                      GD32_SDIO_CLKCTL_EDGE | \
                                      SDIO_CLKCTL_CLKPWRSAV | \
                                      SDIO_CLKCTL_BUSMODE_4BIT)

/* Timing */

#define SDIO_CMDTIMEOUT_MS      (10)
#define SDIO_LONGTIMEOUT_MS     (250)

/* DTIMER setting */

#define SDIO_DTIMER_DATATIMEOUT_MS  250

/* Block size for multi-block transfers */

#define SDIO_MAX_BLOCK_SIZE          (512)

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
#  define SDIO_IDMA_BUFFER_SIZE \
    (CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BLOCKS * SDIO_MAX_BLOCK_SIZE)
#else
#  define SDIO_IDMA_BUFFER_SIZE SDIO_MAX_BLOCK_SIZE
#endif

/* Data transfer interrupt mask bits */

/* DMA interrupts */

#define GD32_SDIO_DMARECV_MASK  (SDIO_INTEN_DTCRCERRIE |        \
                                   SDIO_INTEN_DTTMOUTIE |        \
                                   SDIO_INTEN_DTENDIE  |        \
                                   SDIO_INTEN_RXOREIE)

#define GD32_SDIO_DMASEND_MASK  (SDIO_INTEN_DTCRCERRIE |        \
                                   SDIO_INTEN_DTTMOUTIE |        \
                                   SDIO_INTEN_DTENDIE  |        \
                                   SDIO_INTEN_TXUREIE)
#define GD32_SDIO_XFRDONE_MASK  (0)

/* Event waiting interrupt mask bits */

#define GD32_SDIO_CMDDONE_STA   (SDIO_STAT_CMDSEND)

#define GD32_SDIO_RESPDONE_STA  (SDIO_STAT_CMDTMOUT |    \
                                   SDIO_STAT_CCRCERR |    \
                                   SDIO_STAT_CMDRECV)

#define GD32_SDIO_CMDDONE_MASK  (SDIO_INTEN_CMDSENDIE)

#define GD32_SDIO_RESPDONE_MASK (SDIO_INTEN_CCRCERRIE | \
                                   SDIO_INTEN_CMDTMOUTIE | \
                                   SDIO_INTEN_CMDRECVIE)

#define GD32_SDIO_XFRDONE_MASK  (0)

#define GD32_SDIO_CMDDONE_ICR   (SDIO_INTC_CMDSENDC |    \
                                   SDIO_INTC_DTBLKENDC)

#define GD32_SDIO_RESPDONE_ICR  (SDIO_INTC_CMDTMOUTC |   \
                                   SDIO_INTC_CCRCERRC |   \
                                   SDIO_INTC_CMDRECVC  |   \
                                   SDIO_INTC_DTBLKENDC)

#define GD32_SDIO_XFRDONE_ICR   (SDIO_INTC_DTENDC  |   \
                                   SDIO_INTC_DTCRCERRC |   \
                                   SDIO_INTC_DTTMOUTC |   \
                                   SDIO_INTC_RXOREC  |   \
                                   SDIO_INTC_TXUREC |   \
                                   SDIO_INTC_IDMAERRC   |   \
                                   SDIO_INTC_IDMAENDC  |   \
                                   SDIO_INTC_DTBLKENDC)

#define GD32_SDIO_WAITALL_ICR   (GD32_SDIO_CMDDONE_ICR   |   \
                                   GD32_SDIO_RESPDONE_ICR  |   \
                                   GD32_SDIO_XFRDONE_ICR   |   \
                                   SDIO_INTC_DTBLKENDC)

/* Let's wait until we have both SDIO transfer complete and DMA complete. */

#define SDIO_XFRDONE_FLAG  (1)
#define SDIO_DMADONE_FLAG  (2)
#define SDIO_ALLDONE       (3)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure defines the state of the GD32H7 SDIO interface */

struct gd32_dev_s
{
  struct sdio_dev_s  dev;             /* Standard, base SDIO interface */

  /* GD32-specific extensions */

  uint32_t          base;
  int               nirq;
  uint32_t          rstreg;           /* RCU reset register */
  uint32_t          enreg;            /* RCU clock enable register */
  uint32_t          rcubit;           /* Bit in rstreg and enreg */

  /* Event support */

  sem_t              waitsem;         /* Implements event waiting */
  sdio_eventset_t    waitevents;      /* Set of events to be waited for */
  uint32_t           waitmask;        /* Interrupt enables for event waiting */
  volatile sdio_eventset_t wkupevent; /* The event that caused the wakeup */
  struct wdog_s      waitwdog;        /* Watchdog that handles event timeouts */

  /* Callback support */

  sdio_statset_t     cdstatus;        /* Card status */
  sdio_eventset_t    cbevents;        /* Set of events to be cause callbacks */
  worker_t           callback;        /* Registered callback function */
  void              *cbarg;           /* Registered callback argument */
  struct work_s      cbwork;          /* Callback work queue structure */

  /* Interrupt mode data transfer support */

  uint32_t          *buffer;          /* Address of current R/W buffer */
  size_t             remaining;       /* Number of bytes remaining in the transfer */
  uint32_t           xfrmask;         /* Interrupt enables for data transfer */

  /* DMA data transfer support */

  bool               widebus;         /* Required for DMA support */
  bool               onebit;          /* true: Only 1-bit transfers */
  bool               highspeed;       /* true: High-speed mode (CMD6) */

  /* Misc */

  uint32_t           blocksize;       /* Current block size */
  uint32_t           receivecnt;      /* Real count to receive */
  bool               unaligned_rx;    /* Read buffer not line aligned */
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  bool               bounce_rx;       /* Receive uses the bounce buffer */
#endif

  /* IDMA buffer for unaligned and inaccessible transfers */

  uint8_t           *idmabuffer;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Low-level helpers ********************************************************/

static inline void sdio_putreg32(struct gd32_dev_s *priv, uint32_t value,
                                  int offset);
static inline uint32_t sdio_getreg32(struct gd32_dev_s *priv, int offset);
static inline void gd32_setclkcr(struct gd32_dev_s *priv, uint32_t clkcr);
static void gd32_configwaitints(struct gd32_dev_s *priv, uint32_t waitmask,
                                 sdio_eventset_t waitevents,
                                 sdio_eventset_t wkupevents);
static void gd32_configxfrints(struct gd32_dev_s *priv, uint32_t xfrmask);
static void gd32_setpwrctrl(struct gd32_dev_s *priv, uint32_t pwrctrl);

/* Data Transfer Helpers ****************************************************/

static uint8_t gd32_log2(uint16_t value);
static bool gd32_idma_accessible(struct gd32_dev_s *priv,
                                  const uint8_t *buffer, size_t buflen);
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
static bool gd32_idma_bounce_required(struct gd32_dev_s *priv,
                                       const uint8_t *buffer, size_t buflen);
#endif
static void gd32_dataconfig(struct gd32_dev_s *priv, uint32_t timeout,
                             uint32_t dlen, bool receive);
static void gd32_datadisable(struct gd32_dev_s *priv);
static void gd32_datastop(struct gd32_dev_s *priv);
static void gd32_recvdma(struct gd32_dev_s *priv);
static void gd32_eventtimeout(wdparm_t arg);
static void gd32_endwait(struct gd32_dev_s *priv,
                          sdio_eventset_t wkupevent);
static void gd32_endtransfer(struct gd32_dev_s *priv,
                              sdio_eventset_t wkupevent);

/* Interrupt Handling *******************************************************/

static int  gd32_sdio_interrupt(int irq, void *context, void *arg);

/* SDIO interface methods ***************************************************/

/* Mutual exclusion */

#if defined(CONFIG_SDIO_MUXBUS)
static int gd32_lock(struct sdio_dev_s *dev, bool lock);
#endif

/* Initialization/setup */

static void gd32_reset(struct sdio_dev_s *dev);
static sdio_capset_t gd32_capabilities(struct sdio_dev_s *dev);
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
static size_t gd32_maxrequest(struct sdio_dev_s *dev);
#endif
static sdio_statset_t gd32_status(struct sdio_dev_s *dev);
static void gd32_widebus(struct sdio_dev_s *dev, bool enable);
static void gd32_clock(struct sdio_dev_s *dev,
                        enum sdio_clock_e rate);
static int  gd32_attach(struct sdio_dev_s *dev);

/* Command/Status/Data Transfer */

static int  gd32_sendcmd(struct sdio_dev_s *dev, uint32_t cmd,
                          uint32_t arg);
static void gd32_blocksetup(struct sdio_dev_s *dev,
              unsigned int blocksize, unsigned int nblocks);
static int  gd32_cancel(struct sdio_dev_s *dev);

static int  gd32_waitresponse(struct sdio_dev_s *dev, uint32_t cmd);
static int  gd32_recvshortcrc(struct sdio_dev_s *dev, uint32_t cmd,
                               uint32_t *rshort);
static int  gd32_recvlong(struct sdio_dev_s *dev, uint32_t cmd,
                           uint32_t rlong[4]);
static int  gd32_recvshort(struct sdio_dev_s *dev, uint32_t cmd,
                            uint32_t *rshort);

/* EVENT handler */

static void gd32_waitenable(struct sdio_dev_s *dev,
                             sdio_eventset_t eventset, uint32_t timeout);
static sdio_eventset_t gd32_eventwait(struct sdio_dev_s *dev);
static void gd32_callbackenable(struct sdio_dev_s *dev,
                                 sdio_eventset_t eventset);
static int  gd32_registercallback(struct sdio_dev_s *dev,
                                   worker_t callback, void *arg);

/* DMA */

static int  gd32_dmapreflight(struct sdio_dev_s *dev,
                               const uint8_t *buffer, size_t buflen);
static int  gd32_dmarecvsetup(struct sdio_dev_s *dev,
                               uint8_t *buffer, size_t buflen);
static int  gd32_dmasendsetup(struct sdio_dev_s *dev,
                               const uint8_t *buffer, size_t buflen);

/* Initialization/uninitialization/reset ************************************/

static void gd32_callback(void *arg);
static void gd32_default(struct gd32_dev_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO0)
static uint8_t g_sdio0_idmabuffer[SDIO_IDMA_BUFFER_SIZE]
               aligned_data(SDIO_DCACHE_LINESIZE);

static struct gd32_dev_s g_sdio0dev =
{
  .dev =
  {
#if defined(CONFIG_SDIO_MUXBUS)
    .lock             = gd32_lock,
#endif
    .reset            = gd32_reset,
    .capabilities     = gd32_capabilities,
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
    .maxrequest       = gd32_maxrequest,
#endif
    .status           = gd32_status,
    .widebus          = gd32_widebus,
    .clock            = gd32_clock,
    .attach           = gd32_attach,
    .sendcmd          = gd32_sendcmd,
    .blocksetup       = gd32_blocksetup,
    .recvsetup        = gd32_dmarecvsetup,
    .sendsetup        = gd32_dmasendsetup,
    .cancel           = gd32_cancel,
    .waitresponse     = gd32_waitresponse,
    .recv_r1          = gd32_recvshortcrc,
    .recv_r2          = gd32_recvlong,
    .recv_r3          = gd32_recvshort,
    .recv_r4          = gd32_recvshort,
    .recv_r5          = gd32_recvshortcrc,
    .recv_r6          = gd32_recvshortcrc,
    .recv_r7          = gd32_recvshort,
    .waitenable       = gd32_waitenable,
    .eventwait        = gd32_eventwait,
    .callbackenable   = gd32_callbackenable,
    .registercallback = gd32_registercallback,
#  if defined(CONFIG_ARCH_HAVE_SDIO_PREFLIGHT)
    .dmapreflight     = gd32_dmapreflight,
#  endif
    .dmarecvsetup     = gd32_dmarecvsetup,
    .dmasendsetup     = gd32_dmasendsetup,
  },
  .base               = GD32H7_SDIO0_BASE,
  .nirq               = GD32H7_IRQ_SDIO0,
  .rstreg             = GD32H7_RCU_AHB3RST,
  .enreg              = GD32H7_RCU_AHB3EN,
  .rcubit             = RCU_AHB3EN_SDIO0EN,
  .waitsem            = SEM_INITIALIZER(0),
  .idmabuffer         = g_sdio0_idmabuffer,
};
#endif

#if defined(CONFIG_GD32H7_SDIO1)
static uint8_t g_sdio1_idmabuffer[SDIO_IDMA_BUFFER_SIZE]
               aligned_data(SDIO_DCACHE_LINESIZE);

static struct gd32_dev_s g_sdio1dev =
{
  .dev =
  {
#if defined(CONFIG_SDIO_MUXBUS)
    .lock             = gd32_lock,
#endif
    .reset            = gd32_reset,
    .capabilities     = gd32_capabilities,
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
    .maxrequest       = gd32_maxrequest,
#endif
    .status           = gd32_status,
    .widebus          = gd32_widebus,
    .clock            = gd32_clock,
    .attach           = gd32_attach,
    .sendcmd          = gd32_sendcmd,
    .blocksetup       = gd32_blocksetup,
    .recvsetup        = gd32_dmarecvsetup,
    .sendsetup        = gd32_dmasendsetup,
    .cancel           = gd32_cancel,
    .waitresponse     = gd32_waitresponse,
    .recv_r1          = gd32_recvshortcrc,
    .recv_r2          = gd32_recvlong,
    .recv_r3          = gd32_recvshort,
    .recv_r4          = gd32_recvshort,
    .recv_r5          = gd32_recvshortcrc,
    .recv_r6          = gd32_recvshortcrc,
    .recv_r7          = gd32_recvshort,
    .waitenable       = gd32_waitenable,
    .eventwait        = gd32_eventwait,
    .callbackenable   = gd32_callbackenable,
    .registercallback = gd32_registercallback,
#  if defined(CONFIG_ARCH_HAVE_SDIO_PREFLIGHT)
    .dmapreflight     = gd32_dmapreflight,
#  endif
    .dmarecvsetup     = gd32_dmarecvsetup,
    .dmasendsetup     = gd32_dmasendsetup,
  },
  .base               = GD32H7_SDIO1_BASE,
  .nirq               = GD32H7_IRQ_SDIO1,
  .rstreg             = GD32H7_RCU_AHB2RST,
  .enreg              = GD32H7_RCU_AHB2EN,
  .rcubit             = RCU_AHB2EN_SDIO1EN,
  .waitsem            = SEM_INITIALIZER(0),
  .idmabuffer         = g_sdio1_idmabuffer,
};
#endif
/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sdio_putreg32
 ****************************************************************************/

static inline void sdio_putreg32(struct gd32_dev_s *priv, uint32_t value,
                                  int offset)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: sdio_getreg32
 ****************************************************************************/

static inline uint32_t sdio_getreg32(struct gd32_dev_s *priv, int offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: sdio_modifyreg32
 ****************************************************************************/

static inline void sdio_modifyreg32(struct gd32_dev_s *priv, int offset,
                                     uint32_t clearbits, uint32_t setbits)
{
  irqstate_t flags;
  int32_t   regval;

  flags   = enter_critical_section();
  regval  = getreg32(priv->base + offset);
  regval &= ~clearbits;
  regval |= setbits;
  putreg32(regval, priv->base + offset);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_setclkcr
 *
 * Description:
 *   Modify oft-changed bits in the CLKCR register.  Only the following bit-
 *   fields are changed:
 *
 *   CLKDIV, PWRSAV, BYPASS, WIDBUS, NEGEDGE, and HWFC_EN
 *
 * Input Parameters:
 *   priv       - Instance of the SDIO private state structure.
 *   clkcr - A new CLKCR setting for the above mentions bits (other bits
 *           are ignored.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline void gd32_setclkcr(struct gd32_dev_s *priv, uint32_t clkcr)
{
  uint32_t regval = sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET);

  /* Clear CLKDIV, PWRSAV, WIDBUS, NEGEDGE, HWFC_EN bits */

  regval &= ~(SDIO_CLKCTL_DIV_MASK | SDIO_CLKCTL_CLKPWRSAV      |
              SDIO_CLKCTL_BUSMODE_MASK | SDIO_CLKCTL_CLKEDGE     |
              SDIO_CLKCTL_HWEN     | SDIO_CLKCTL_DRSEL         |
              SDIO_CLKCTL_BUSSP   |
              SDIO_CLKCTL_RCLK_MASK);

  /* Replace with user provided settings */

  clkcr  &=  (SDIO_CLKCTL_DIV_MASK | SDIO_CLKCTL_CLKPWRSAV      |
              SDIO_CLKCTL_BUSMODE_MASK | SDIO_CLKCTL_CLKEDGE     |
              SDIO_CLKCTL_HWEN     | SDIO_CLKCTL_DRSEL         |
              SDIO_CLKCTL_BUSSP   |
              SDIO_CLKCTL_RCLK_MASK);

  regval |=  clkcr | SDIO_CLKCTL_HWEN;

  sdio_putreg32(priv, regval, GD32H7_SDIO_CLKCTL_OFFSET);

  mcinfo("CLKCR: %08" PRIx32 " PWR: %08" PRIx32 "\n",
         sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET),
         sdio_getreg32(priv, GD32H7_SDIO_PWRCTL_OFFSET));
}

/****************************************************************************
 * Name: gd32_configwaitints
 *
 * Description:
 *   Enable/disable SDIO interrupts needed to support the wait function
 *
 * Input Parameters:
 *   priv       - Instance of the SDIO private state structure.
 *   waitmask   - The set of bits in the SDIO MASK register to set
 *   waitevents - Waited for events
 *   wkupevent  - Wake-up events
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_configwaitints(struct gd32_dev_s *priv, uint32_t waitmask,
                                 sdio_eventset_t waitevents,
                                 sdio_eventset_t wkupevent)
{
  irqstate_t flags;

  /* Save all of the data and set the new interrupt mask in one, atomic
   * operation.
   */

  flags = enter_critical_section();

  priv->waitevents = waitevents;
  priv->wkupevent  = wkupevent;
  priv->waitmask   = waitmask;

  sdio_putreg32(priv, priv->xfrmask | priv->waitmask,
                 GD32H7_SDIO_INTEN_OFFSET);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_configxfrints
 *
 * Description:
 *   Enable SDIO interrupts needed to support the data transfer event
 *
 * Input Parameters:
 *   priv    - Instance of the SDIO private state structure.
 *   xfrmask - The set of bits in the SDIO MASK register to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_configxfrints(struct gd32_dev_s *priv, uint32_t xfrmask)
{
  irqstate_t flags;

  flags = enter_critical_section();
  priv->xfrmask = xfrmask;

  sdio_putreg32(priv, priv->xfrmask | priv->waitmask,
                 GD32H7_SDIO_INTEN_OFFSET);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_setpwrctrl
 *
 * Description:
 *   Change the PWRCTRL field of the SDIO POWER register to turn the SDIO
 *   ON or OFF
 *
 * Input Parameters:
 *   priv  - Instance of the SDIO private state structure.
 *   clkcr - A new PWRCTRL setting
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_setpwrctrl(struct gd32_dev_s *priv, uint32_t pwrctrl)
{
  uint32_t regval;

  regval  = sdio_getreg32(priv, GD32H7_SDIO_PWRCTL_OFFSET);
  regval &= ~SDIO_PWRCTL_PWRCTL_MASK;
  regval |= pwrctrl;
  sdio_putreg32(priv, regval, GD32H7_SDIO_PWRCTL_OFFSET);
}

/****************************************************************************
 * Name: gd32_log2
 *
 * Description:
 *   Take (approximate) log base 2 of the provided number (Only works if the
 *   provided number is a power of 2).
 *
 ****************************************************************************/

static uint8_t gd32_log2(uint16_t value)
{
  uint8_t log2 = 0;

  /* 0000 0000 0000 0001 -> return 0,
   * 0000 0000 0000 001x -> return 1,
   * 0000 0000 0000 01xx -> return 2,
   * 0000 0000 0000 1xxx -> return 3,
   * ...
   * 1xxx xxxx xxxx xxxx -> return 15,
   */

  DEBUGASSERT(value > 0);
  while (value != 1)
    {
      value >>= 1;
      log2++;
    }

  return log2;
}

/****************************************************************************
 * Name: gd32_dataconfig
 *
 * Description:
 *   Configure the SDIO data path for the next data transfer
 *
 ****************************************************************************/

static void gd32_dataconfig(struct gd32_dev_s *priv, uint32_t timeout,
                             uint32_t dlen, bool receive)
{
  uint32_t clkdiv;
  uint32_t regval;
  uint32_t dctrl;
  uint32_t sdio_clk = GD32_SDIO_CLK;

  DEBUGASSERT((sdio_getreg32(priv, GD32H7_SDIO_IDMACTL_OFFSET) &
               SDIO_IDMACTL_IDMAEN) == 0);
  DEBUGASSERT((sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET) &
               SDIO_STAT_DATSTA) == 0);

  /* Configure DCTRL DTDIR, DTMODE, and DBLOCKSIZE fields.
   * Note: the DTEN is not used, DPSM, and CPSM are used.
   */

  dctrl  =  sdio_getreg32(priv, GD32H7_SDIO_DATACTL_OFFSET);
  dctrl  &= ~(SDIO_DATACTL_DATADIR | SDIO_DATACTL_TRANSMOD_MASK |
              SDIO_DATACTL_BLKSZ_MASK | SDIO_DATACTL_DATAEN |
              SDIO_DATACTL_ACKEN);

  dctrl  &= (SDIO_DATACTL_DATADIR | SDIO_DATACTL_TRANSMOD_MASK |
             SDIO_DATACTL_BLKSZ_MASK);

  /* Configure the data direction */

  if (receive)
    {
      dctrl |= SDIO_DATACTL_DATADIR;
    }

  dctrl |= SDIO_DATACTL_TRANSMOD_BLOCK;

  /* if dlen > priv->blocksize we assume that this is a multi-block transfer
   * and that the len is multiple of priv->blocksize.
   */

  if (dlen > priv->blocksize)
    {
      DEBUGASSERT((dlen % priv->blocksize) == 0);

      /* If this is an unaligned receive, then receive one block at a
       * time to the internal buffer
       */

      if (priv->unaligned_rx)
        {
          DEBUGASSERT(priv->blocksize <= SDIO_IDMA_BUFFER_SIZE);
          dlen = priv->blocksize;
        }
    }

  dctrl |= gd32_log2(priv->blocksize) << SDIO_DATACTL_BLKSZ_SHIFT;

  /* Enable data path */

  /* Set DTIMER
   *
   * Enable data path using a timeout scaled to the SD_CLOCK (the card
   * clock).
   */

  regval = sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET);
  clkdiv = (regval & SDIO_CLKCTL_DIV_MASK) >>
            SDIO_CLKCTL_DIV_SHIFT;

  /* CLKDIV_ of 0x000: is Bypass */

  if (clkdiv != 0)
    {
      sdio_clk = sdio_clk / (2 * clkdiv);
    }

  /*  Convert Timeout in Ms to SD_CLK counts */

  timeout  = timeout * (sdio_clk / 1000);

  sdio_putreg32(priv, timeout, GD32H7_SDIO_DATATO_OFFSET);

  /* Set DLEN */

  sdio_putreg32(priv, dlen, GD32H7_SDIO_DATALEN_OFFSET);

  /* Set DCTRL */

  sdio_putreg32(priv, dctrl, GD32H7_SDIO_DATACTL_OFFSET);
}

/****************************************************************************
 * Name: gd32_datadisable
 *
 * Description:
 *   Disable the SDIO data path setup by gd32_dataconfig() and
 *   disable DMA.
 *
 ****************************************************************************/

static void gd32_datadisable(struct gd32_dev_s *priv)
{
  uint32_t regval;

  /* Disable the IDMA */

  sdio_putreg32(priv, 0, GD32H7_SDIO_IDMACTL_OFFSET);

  /* Disable the data path */

  /* Reset DTIMER */

  sdio_putreg32(priv, UINT32_MAX, GD32H7_SDIO_DATATO_OFFSET);

  /* Reset DLEN */

  sdio_putreg32(priv,  0, GD32H7_SDIO_DATALEN_OFFSET);

  /* Reset DCTRL DTEN, DTDIR, DTMODE, and DBLOCKSIZE fields */

  regval  = sdio_getreg32(priv, GD32H7_SDIO_DATACTL_OFFSET);
  regval &= ~(SDIO_DATACTL_DATAEN  | SDIO_DATACTL_BLKSZ_MASK |
              SDIO_DATACTL_DATADIR | SDIO_DATACTL_TRANSMOD_MASK);
  sdio_putreg32(priv, regval, GD32H7_SDIO_DATACTL_OFFSET);
}

/****************************************************************************
 * Name: gd32_datastop
 *
 * Description:
 *   Stop data access before releasing a buffer.  IDMAEN is writable only
 *   while DATSTA is clear.  Reset the host if an aborted transfer
 *   is still active; preserve the bus settings so the MMC/SD layer can send
 *   STOP_TRANSMISSION or reinitialize the card.  The caller excludes IRQs.
 *
 ****************************************************************************/

static void gd32_datastop(struct gd32_dev_s *priv)
{
  if ((sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET) &
       SDIO_STAT_DATSTA) != 0)
    {
      uint32_t clkcr = sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET);
      uint32_t power = sdio_getreg32(priv, GD32H7_SDIO_PWRCTL_OFFSET);
      uint32_t mask = sdio_getreg32(priv, GD32H7_SDIO_INTEN_OFFSET);

      modifyreg32(priv->rstreg, 0, priv->rcubit);
      up_udelay(2);
      modifyreg32(priv->rstreg, priv->rcubit, 0);

      sdio_putreg32(priv, power, GD32H7_SDIO_PWRCTL_OFFSET);
      sdio_putreg32(priv, clkcr, GD32H7_SDIO_CLKCTL_OFFSET);
      sdio_putreg32(priv, mask, GD32H7_SDIO_INTEN_OFFSET);
    }

  gd32_datadisable(priv);
}

/****************************************************************************
 * Name: gd32_recvdma
 *
 * Description:
 *   Receive SDIO data in dma mode
 *
 * Input Parameters:
 *   priv  - Instance of the SDIO private state structure.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_recvdma(struct gd32_dev_s *priv)
{
  uint32_t dctrl;

  if (priv->unaligned_rx)
    {
      /* If we are receiving multiple blocks to an unaligned buffers,
       * we receive them one-by-one
       */

      /* Copy the received data to client buffer */

      memcpy(priv->buffer, priv->idmabuffer, priv->blocksize);

      /* Invalidate the cache before receiving next block */

      up_invalidate_dcache((uintptr_t)priv->idmabuffer,
                           (uintptr_t)priv->idmabuffer +
                           priv->blocksize);

      /* Update how much there is left to receive */

      priv->remaining -= priv->blocksize;
    }
  else
    {
      /* In an aligned case, we have always received all blocks.
       *
       * The destination buffer was invalidated before the DMA in
       * gd32_dmarecvsetup(), but on the Cortex-M7 the cache can
       * speculatively prefetch into this (cacheable) buffer between that
       * point and DMA completion, leaving stale lines that shadow the
       * data just written by the IDMA.  Invalidate again now that the
       * transfer is complete, before the buffer is consumed, so the CPU
       * reads the freshly received data instead of a previously cached
       * sector.  The buffer and length are cache-line aligned here (that
       * is why this aligned path was taken), so no adjacent memory is
       * affected.
       */

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
      if (!priv->bounce_rx)
#endif
        {
          up_invalidate_dcache((uintptr_t)priv->buffer,
                               (uintptr_t)priv->buffer + priv->receivecnt);
        }

      /* Bounced RX invalidates the aligned IDMA buffer in eventwait.
       * Its client buffer may share cache lines with unrelated data.
       */

      priv->remaining = 0;
    }

  if (priv->remaining == 0)
    {
      /* no data remaining, end the transfer */

      gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE);
    }
  else
    {
      /* We end up here only in unaligned rx-buffers case, and are receiving
       * the data one block at a time
       */

      /* Update where to receive the following block */

      priv->buffer = (uint32_t *)((uintptr_t)priv->buffer + priv->blocksize);

      /* Clear pending interrupt status */

      sdio_putreg32(priv, GD32_SDIO_XFRDONE_ICR, GD32H7_SDIO_INTC_OFFSET);

      /* Re-enable datapath and wait for next block */

      dctrl = sdio_getreg32(priv, GD32H7_SDIO_DATACTL_OFFSET);
      dctrl |= SDIO_DATACTL_DATAEN;
      sdio_putreg32(priv, dctrl, GD32H7_SDIO_DATACTL_OFFSET);
    }
}

/****************************************************************************
 * Name: gd32_eventtimeout
 *
 * Description:
 *   The watchdog timeout setup when the event wait start has expired without
 *   any other waited-for event occurring.
 *
 * Input Parameters:
 *   arg    - The argument
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Always called from the interrupt level with interrupts disabled.
 *
 ****************************************************************************/

static void gd32_eventtimeout(wdparm_t arg)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)arg;

  /* There is always race conditions with timer expirations. */

  DEBUGASSERT((priv->waitevents & SDIOWAIT_TIMEOUT) != 0 ||
              priv->wkupevent != 0);

  mcinfo("sta: %08" PRIx32 " enabled irq: %08" PRIx32 "\n",
         sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET),
         sdio_getreg32(priv, GD32H7_SDIO_INTEN_OFFSET));

  /* Is a data transfer complete event expected? */

  if ((priv->waitevents & SDIOWAIT_TIMEOUT) != 0)
    {
      /* Yes.. wake up any waiting threads */

      if ((priv->waitevents & SDIOWAIT_TRANSFERDONE) != 0)
        {
          gd32_endtransfer(priv, SDIOWAIT_TIMEOUT);
        }
      else
        {
          gd32_endwait(priv, SDIOWAIT_TIMEOUT);
        }

      mcerr("Timeout: remaining: %zu\n", priv->remaining);
    }
}

/****************************************************************************
 * Name: gd32_endwait
 *
 * Description:
 *   Wake up a waiting thread if the waited-for event has occurred.
 *
 * Input Parameters:
 *   priv  - Instance of the SDIO private state structure.
 *   wkupevent - The event that caused the wait to end
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Always called from the interrupt level with interrupts disabled.
 *
 ****************************************************************************/

static void gd32_endwait(struct gd32_dev_s *priv,
                          sdio_eventset_t wkupevent)
{
  /* Cancel the watchdog timeout */

  wd_cancel(&priv->waitwdog);

  /* Disable event-related interrupts */

  gd32_configwaitints(priv, 0, 0, wkupevent);

  /* Wake up the waiting thread */

  nxsem_post(&priv->waitsem);
}

/****************************************************************************
 * Name: gd32_endtransfer
 *
 * Description:
 *   Terminate a transfer with the provided status.  This function is called
 *   only from the SDIO interrupt handler when end-of-transfer conditions
 *   are detected.
 *
 * Input Parameters:
 *   priv  - Instance of the SDIO private state structure.
 *   wkupevent - The event that caused the transfer to end
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Always called from the interrupt level with interrupts disabled.
 *
 ****************************************************************************/

static void gd32_endtransfer(struct gd32_dev_s *priv,
                              sdio_eventset_t wkupevent)
{
  /* Disable all transfer related interrupts */

  gd32_configxfrints(priv, 0);

  /* If there were errors, send a stop command to DPSM */

  if ((wkupevent & (~SDIOWAIT_TRANSFERDONE)) != 0)
    {
      sdio_putreg32(priv, SDIO_CMDCTL_TRSTOP,
                     GD32H7_SDIO_CMDCTL_OFFSET);
    }
  else
    {
      sdio_modifyreg32(priv, GD32H7_SDIO_CMDCTL_OFFSET,
                        SDIO_CMDCTL_CSMEN, 0);
    }

  /* Clearing pending interrupt status on all transfer related interrupts */

  sdio_putreg32(priv, GD32_SDIO_XFRDONE_ICR, GD32H7_SDIO_INTC_OFFSET);

  /* Release IDMA ownership before waking the thread that consumes the
   * receive buffer.  DATAEND includes completion of the IDMA transfer.
   */

  gd32_datastop(priv);

  /* DMA debug instrumentation */

  /* Mark the transfer finished */

  priv->remaining = 0;

  /* Is a thread wait for these data transfer complete events? */

  if ((priv->waitevents & wkupevent) != 0)
    {
      /* Yes.. wake up any waiting threads */

      gd32_endwait(priv, wkupevent);
    }
}

/****************************************************************************
 * Name: gd32_sdio_interrupt
 *
 * Description:
 *   SDIO interrupt handler
 *
 * Input Parameters:
 *   priv  - Instance of the SDIO private state structure.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static int gd32_sdio_interrupt(int irq, void *context, void *arg)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)arg;
  uint32_t enabled;
  uint32_t pending;

  DEBUGASSERT(priv != NULL);

  /* Loop while there are pending interrupts.  Check the SDIO status
   * register.  Mask out all bits that don't correspond to enabled
   * interrupts.  (This depends on the fact that bits are ordered
   * the same in both the STA and MASK register).  If there are non-zero
   * bits remaining, then we have work to do here.
   */

  while ((enabled = sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET) &
          sdio_getreg32(priv, GD32H7_SDIO_INTEN_OFFSET)) != 0)
    {
      /* Handle in progress, interrupt driven data transfers ****************/

      pending  = enabled & priv->xfrmask;
      if (pending != 0)
        {
          /* Handle data end events */

          if ((sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET) &
               SDIO_STAT_IDMAERR) != 0)
            {
              gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE |
                                      SDIOWAIT_ERROR);
            }
          else if ((pending & SDIO_STAT_DTEND) != 0 &&
              (pending & (SDIO_STAT_DTCRCERR |
                          SDIO_STAT_DTTMOUT |
                          SDIO_STAT_RXORE |
                          SDIO_STAT_TXURE)) == 0)
            {
              /* Handle any data remaining the RX FIFO.  If the RX FIFO is
               * less than half full at the end of the transfer, then no
               * half-full interrupt will be received.
               */

              if (priv->receivecnt)
                {
                  /* Invalidate dcache, and copy the received data into
                   * client buffers in unaligned case
                   */

                  gd32_recvdma(priv);
                }
              else
                {
                  /* Then terminate the transfer.
                   * Sets SDIO_INTC_DTENDC
                   */

                  gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE);
                }
            }

          /* Handle data block send/receive CRC failure */

          else if ((pending & SDIO_STAT_DTCRCERR) != 0)
            {
              /* Terminate the transfer with an error.
               *  Sets SDIO_INTC_DTCRCERRC
               */

              mcerr("ERROR: Data block CRC failure, remaining: %u\n",
                    priv->remaining);

              gd32_endtransfer(priv,
                                SDIOWAIT_TRANSFERDONE | SDIOWAIT_ERROR);
            }

          /* Handle data timeout error */

          else if ((pending & SDIO_STAT_DTTMOUT) != 0)
            {
              /* Terminate the transfer with an error
               *  Sets SDIO_INTC_DTTMOUTC
               */

              mcerr("ERROR: Data timeout, remaining: %u\n",
                    priv->remaining);

              gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE |
                                      SDIOWAIT_TIMEOUT);
            }

          /* Handle RX FIFO overrun error */

          else if ((pending & SDIO_STAT_RXORE) != 0)
            {
              /* Terminate the transfer with an error
               * Sets SDIO_INTC_RXOREC
               */

              mcerr("ERROR: RX FIFO overrun, remaining: %u\n",
                    priv->remaining);

              gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE |
                                      SDIOWAIT_ERROR);
            }

          /* Handle TX FIFO underrun error */

          else if ((pending & SDIO_STAT_TXURE) != 0)
            {
              /* Terminate the transfer with an error
               * Sets SDIO_INTC_TXUREC
               */

              mcerr("ERROR: TX FIFO underrun, remaining: %u\n",
                    priv->remaining);

              gd32_endtransfer(priv, SDIOWAIT_TRANSFERDONE |
                                      SDIOWAIT_ERROR);
            }
        }

      /* Handle wait events *************************************************/

      pending  = enabled & priv->waitmask;
      if (pending != 0)
        {
          /* Is this a response completion event? */

          if ((pending & GD32_SDIO_RESPDONE_STA) != 0)
            {
              sdio_putreg32(priv, GD32_SDIO_RESPDONE_STA,
                             GD32H7_SDIO_INTC_OFFSET);

              /* Yes.. Is there a thread waiting for response done? */

              if ((priv->waitevents & SDIOWAIT_RESPONSEDONE) != 0)
                {
                  /* Yes.. wake the thread up */

                  gd32_endwait(priv, SDIOWAIT_RESPONSEDONE);
                }
            }

          /* Is this a command completion event? */

          if ((pending & GD32_SDIO_CMDDONE_STA) != 0)
            {
              sdio_putreg32(priv, GD32_SDIO_CMDDONE_STA,
                             GD32H7_SDIO_INTC_OFFSET);

              /* Yes.. Is there a thread waiting for command done? */

              if ((priv->waitevents & SDIOWAIT_RESPONSEDONE) != 0)
                {
                  /* Yes.. wake the thread up */

                  gd32_endwait(priv, SDIOWAIT_CMDDONE);
                }
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_lock
 *
 * Description:
 *   Locks the bus. Function calls low-level multiplexed bus routines to
 *   resolve bus requests and acknowledgment issues.
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *   lock   - TRUE to lock, FALSE to unlock.
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 ****************************************************************************/

#if defined(CONFIG_SDIO_MUXBUS)
static int gd32_lock(struct sdio_dev_s *dev, bool lock)
{
  /* The multiplex bus is part of board support package. */

  /* FIXME: Implement the below function to support bus share:
   *
   * gd32_muxbus_sdio_lock(dev, lock);
   */

  return OK;
}
#endif

/****************************************************************************
 * Name: gd32_reset
 *
 * Description:
 *   Reset the SDIO controller.  Undo all setup and initialization.
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_reset(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  irqstate_t flags;
  uint32_t regval;

  /* Disable clocking */

  flags = enter_critical_section();

  regval = getreg32(priv->rstreg);
  putreg32(regval | priv->rcubit, priv->rstreg);
  nxsched_usleep(2);
  putreg32(regval, priv->rstreg);

  gd32_setpwrctrl(priv, SDIO_PWRCTL_PWRCTL_CYCLE);
  nxsched_usleep(1000);

  /* Put SDIO registers in their default, reset state */

  gd32_default(priv);

  /* Reset data */

  priv->waitevents = 0;      /* Set of events to be waited for */
  priv->waitmask   = 0;      /* Interrupt enables for event waiting */
  priv->wkupevent  = 0;      /* The event that caused the wakeup */

  wd_cancel(&priv->waitwdog); /* Cancel any timeouts */

  /* Interrupt mode data transfer support */

  priv->buffer     = 0;      /* Address of current R/W buffer */
  priv->remaining  = 0;      /* Number of bytes remaining in the transfer */
  priv->xfrmask    = 0;      /* Interrupt enables for data transfer */
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  priv->bounce_rx  = false;  /* No pending receive copy */
#endif

  priv->widebus    = false;

  /* Configure the SDIO peripheral */

  gd32_setpwrctrl(priv, SDIO_PWRCTL_PWRCTL_OFF);
  nxsched_usleep(1000);
  gd32_setpwrctrl(priv, SDIO_PWRCTL_PWRCTL_ON);

  gd32_setclkcr(priv, GD32_SDIO_CLKCTL_INIT);

  leave_critical_section(flags);

  mcinfo("CLCKR: %08" PRIx32 " POWER: %08" PRIx32 "\n",
         sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET),
         sdio_getreg32(priv, GD32H7_SDIO_PWRCTL_OFFSET));
}

/****************************************************************************
 * Name: gd32_capabilities
 *
 * Description:
 *   Get capabilities (and limitations) of the SDIO driver (optional)
 *
 * Input Parameters:
 *   dev   - Device-specific state data
 *
 * Returned Value:
 *   Returns a bitset of status values (see SDIO_CAPS_* defines)
 *
 ****************************************************************************/

static sdio_capset_t gd32_capabilities(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  sdio_capset_t caps = 0;

  if (priv->onebit)
    {
      caps |= SDIO_CAPS_1BIT_ONLY;
    }
  else
    {
      caps |= SDIO_CAPS_4BIT;
    }

  if (priv->highspeed)
    {
      caps |= SDIO_CAPS_SD_HS_MODE;
    }

  caps |= SDIO_CAPS_DMABEFOREWRITE;

  caps |= SDIO_CAPS_DMASUPPORTED;

  return caps;
}

/****************************************************************************
 * Name: gd32_maxrequest
 *
 * Description:
 *   Return the largest request that can always be handled, including when
 *   the client buffer requires the IDMA bounce buffer.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
static size_t gd32_maxrequest(struct sdio_dev_s *dev)
{
  DEBUGASSERT(dev != NULL);
  UNUSED(dev);
  return SDIO_IDMA_BUFFER_SIZE;
}
#endif

/****************************************************************************
 * Name: gd32_status
 *
 * Description:
 *   Get SDIO status.
 *
 * Input Parameters:
 *   dev   - Device-specific state data
 *
 * Returned Value:
 *   Returns a bitset of status values (see gd32_status_* defines)
 *
 ****************************************************************************/

static sdio_statset_t gd32_status(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;

  return priv->cdstatus;
}

/****************************************************************************
 * Name: gd32_widebus
 *
 * Description:
 *   Called after change in Bus width has been selected (via ACMD6).  Most
 *   controllers will need to perform some special operations to work
 *   correctly in the new bus mode.
 *
 * Input Parameters:
 *   dev  - An instance of the SDIO device interface
 *   wide - true: wide bus (4-bit) bus mode enabled
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_widebus(struct sdio_dev_s *dev, bool wide)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t regval;

  priv->widebus = wide;

  regval  = sdio_getreg32(priv, GD32H7_SDIO_CLKCTL_OFFSET);
  regval &= ~SDIO_CLKCTL_BUSMODE_MASK;

  if (wide)
    {
      regval |= SDIO_CLKCTL_BUSMODE_4BIT;
      regval &= ~SDIO_CLKCTL_CLKPWRSAV;
    }
  else
    {
      regval |= SDIO_CLKCTL_BUSMODE_1BIT;
    }

  sdio_putreg32(priv, regval, GD32H7_SDIO_CLKCTL_OFFSET);
}

/****************************************************************************
 * Name: gd32_clock
 *
 * Description:
 *   Enable/disable SDIO clocking
 *
 * Input Parameters:
 *   dev  - An instance of the SDIO device interface
 *   rate - Specifies the clocking to use (see enum sdio_clock_e)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_clock(struct sdio_dev_s *dev, enum sdio_clock_e rate)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t clckr;

  switch (rate)
    {
      /* Disable clocking (with default ID mode divisor) */

      default:
      case CLOCK_SDIO_DISABLED:
        clckr = GD32_SDIO_CLKCTL_INIT;
        break;

      /* Enable in initial ID mode clocking (<400KHz) */

      case CLOCK_IDMODE:
        clckr = GD32_SDIO_CLKCTL_INIT;
        break;

      /* Enable in MMC normal operation clocking */

      case CLOCK_MMC_TRANSFER:
        clckr = GD32_SDIO_CLKCTL_MMCXFR;
        break;

      /* Enable in MMC wide (4-bit) operation clocking */

      case CLOCK_MMC_TRANSFER_4BIT:
        clckr = GD32_SDIO_CLKCTL_MMCXFR4;
        break;

      /* SD normal operation clocking (wide 4-bit mode) */

      case CLOCK_SD_TRANSFER_4BIT:
        if (!priv->onebit)
          {
            clckr = GD32_SDIO_CLKCTL_SDWIDEXFR;
            break;
          }

      /* SD normal operation clocking (narrow 1-bit mode) */

      case CLOCK_SD_TRANSFER_1BIT:
        clckr = GD32_SDIO_CLKCTL_SDXFR;
        break;

      /* SD high speed */

      case CLOCK_SD_TRANSFER_4BIT_HS:
#if defined(CONFIG_GD32H7_SDIO0_SD_HS_MODE) || defined(CONFIG_GD32H7_SDIO1_SD_HS_MODE)
        clckr = GD32_SDIO_CLKCTL_SDWIDEXFR_HS;
#else
        clckr = GD32_SDIO_CLKCTL_SDXFR;
#endif
        break;
    }

  /* Set the new clock frequency along with the clock enable/disable bit */

  gd32_setclkcr(priv, clckr);
}

/****************************************************************************
 * Name: gd32_attach
 *
 * Description:
 *   Attach and prepare interrupts
 *
 * Input Parameters:
 *   dev - An instance of the SDIO device interface
 *
 * Returned Value:
 *   OK on success; A negated errno on failure.
 *
 ****************************************************************************/

static int gd32_attach(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  int ret;

  /* Attach the SDIO interrupt handler */

  ret = irq_attach(priv->nirq, gd32_sdio_interrupt, priv);
  if (ret == OK)
    {
      /* Disable all interrupts at the SDIO controller and clear
       * interrupt flags
       */

      sdio_putreg32(priv, 0, GD32H7_SDIO_INTEN_OFFSET);
      sdio_putreg32(priv, SDIO_INTC_ALLFLAGS, GD32H7_SDIO_INTC_OFFSET);

      /* Enable SDIO interrupts at the NVIC.  They can now be enabled at
       * the SDIO controller as needed.
       */

      up_enable_irq(priv->nirq);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_sendcmd
 *
 * Description:
 *   Send the SDIO command
 *
 * Input Parameters:
 *   dev  - An instance of the SDIO device interface
 *   cmd  - The command to send (32-bits, encoded)
 *   arg  - 32-bit argument required with some commands
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static int gd32_sendcmd(struct sdio_dev_s *dev, uint32_t cmd,
                         uint32_t arg)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t regval;
  uint32_t cmdidx;

  /* Clear CMDINDEX, CMDTRANS, WAITRESP, WAITINT, WAITPEND, and CPSMEN bits */

  regval = sdio_getreg32(priv, GD32H7_SDIO_CMDCTL_OFFSET);

  /* Make sure the register is clear */

  if (regval & SDIO_CMDCTL_CSMEN)
    {
      sdio_putreg32(priv, 0, GD32H7_SDIO_CMDCTL_OFFSET);
    }

  /* Set the SDIO Argument value */

  sdio_putreg32(priv, arg, GD32H7_SDIO_CMDAGMT_OFFSET);

  /* Clear CMDINDEX, WAITRESP, WAITINT, WAITPEND, and CPSMEN bits */

  regval &= ~(SDIO_CMDCTL_CMDIDX_MASK | SDIO_CMDCTL_CMDRESP_MASK |
              SDIO_CMDCTL_TREN      |  SDIO_CMDCTL_TRSTOP      |
              SDIO_CMDCTL_CMDRESP_MASK | SDIO_CMDCTL_INTWAIT       |
              SDIO_CMDCTL_WAITDEND      | SDIO_CMDCTL_CSMEN        |
              SDIO_CMDCTL_HOLD        | SDIO_CMDCTL_BOOTMOD      |
              SDIO_CMDCTL_BOOTMODEN        | SDIO_CMDCTL_CMDSR);

  /* Set WAITRESP bits */

  switch (cmd & MMCSD_RESPONSE_MASK)
    {
      case MMCSD_NO_RESPONSE:
        regval |= SDIO_CMDCTL_CMDRESP_NONE;
        break;

      case MMCSD_R1_RESPONSE:
      case MMCSD_R1B_RESPONSE:
      case MMCSD_R3_RESPONSE:
      case MMCSD_R4_RESPONSE:
      case MMCSD_R5_RESPONSE:
      case MMCSD_R6_RESPONSE:
      case MMCSD_R7_RESPONSE:
        regval |= SDIO_CMDCTL_CMDRESP_SHORT;
        break;

      case MMCSD_R2_RESPONSE:
        regval |= SDIO_CMDCTL_CMDRESP_LONG;
        break;
    }

  /* Set CPSMEN and the command index */

  cmdidx  = (cmd & MMCSD_CMDIDX_MASK) >> MMCSD_CMDIDX_SHIFT;
  regval |= cmdidx | SDIO_CMDCTL_CSMEN;

  switch (cmd & MMCSD_DATAXFR_MASK)
    {
      case MMCSD_RDDATAXFR: /* Read block transfer */
      case MMCSD_WRDATAXFR: /* Write block transfer */
      case MMCSD_RDSTREAM:  /* MMC Read stream */
      case MMCSD_WRSTREAM:  /* MMC Write stream */
        regval |= SDIO_CMDCTL_TREN;
        break;

      case MMCSD_NODATAXFR:
      default:
        if ((cmd & MMCSD_STOPXFR) != 0)
          {
            regval |= SDIO_CMDCTL_TRSTOP;
          }
        break;
    }

  /* Clear interrupts */

  sdio_putreg32(priv, GD32_SDIO_CMDDONE_ICR | GD32_SDIO_RESPDONE_ICR,
                 GD32H7_SDIO_INTC_OFFSET);

  mcinfo("cmd: %08" PRIx32 " arg: %08" PRIx32 " regval: %08" PRIx32
         " enabled irq: %08" PRIx32 "\n",
         cmd, arg, regval, sdio_getreg32(priv, GD32H7_SDIO_INTEN_OFFSET));

  /* Write the SDIO CMD */

  sdio_putreg32(priv, regval, GD32H7_SDIO_CMDCTL_OFFSET);
  return OK;
}

/****************************************************************************
 * Name: gd32_blocksetup
 *
 * Description:
 *   Configure block size and the number of blocks for next transfer.
 *
 * Input Parameters:
 *   dev       - An instance of the SDIO device interface.
 *   blocksize - The selected block size.
 *   nblocks   - The number of blocks to transfer.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_blocksetup(struct sdio_dev_s *dev,
                             unsigned int blocksize, unsigned int nblocks)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;

  priv->blocksize = blocksize;
}

/****************************************************************************
 * Name: gd32_cancel
 *
 * Description:
 *   Cancel the data transfer setup of SDIO_RECVSETUP, SDIO_SENDSETUP,
 *   SDIO_DMARECVSETUP or SDIO_DMASENDSETUP.  This must be called to cancel
 *   the data transfer setup if, for some reason, you cannot perform the
 *   transfer.
 *
 * Input Parameters:
 *   dev  - An instance of the SDIO device interface
 *
 * Returned Value:
 *   OK is success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_cancel(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  irqstate_t flags = enter_critical_section();

  /* Disable all transfer- and event- related interrupts */

  gd32_configxfrints(priv, 0);
  gd32_configwaitints(priv, 0, 0, 0);

  /* Send a stop command to DPSM */

  sdio_putreg32(priv, SDIO_CMDCTL_TRSTOP,
                 GD32H7_SDIO_CMDCTL_OFFSET);

  /* Clearing pending interrupt status on all transfer- and event- related
   * interrupts
   */

  sdio_putreg32(priv, GD32_SDIO_WAITALL_ICR, GD32H7_SDIO_INTC_OFFSET);

  /* Stop IDMA after acknowledging the transfer status. */

  gd32_datastop(priv);

  /* Cancel any watchdog timeout */

  wd_cancel(&priv->waitwdog);

  /* Mark no transfer in progress */

  priv->remaining = 0;
  priv->receivecnt = 0;
  priv->unaligned_rx = false;
  nxsem_reset(&priv->waitsem, 0);
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  priv->bounce_rx = false;
#endif
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gd32_waitresponse
 *
 * Description:
 *   Poll-wait for the response to the last command to be ready.
 *
 * Input Parameters:
 *   dev  - An instance of the SDIO device interface
 *   cmd  - The command that was sent.  See 32-bit command definitions above.
 *
 * Returned Value:
 *   OK is success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_waitresponse(struct sdio_dev_s *dev, uint32_t cmd)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  clock_t timeout;
  clock_t start;
  uint32_t events;

  switch (cmd & MMCSD_RESPONSE_MASK)
    {
      case MMCSD_NO_RESPONSE:
        events  = GD32_SDIO_CMDDONE_STA;
        timeout = MSEC2TICK(SDIO_CMDTIMEOUT_MS);
        break;

      case MMCSD_R1_RESPONSE:
      case MMCSD_R1B_RESPONSE:
      case MMCSD_R2_RESPONSE:
      case MMCSD_R4_RESPONSE:
      case MMCSD_R5_RESPONSE:
      case MMCSD_R6_RESPONSE:
        events  = GD32_SDIO_RESPDONE_STA;
        timeout = MSEC2TICK(SDIO_LONGTIMEOUT_MS);
        break;

      case MMCSD_R3_RESPONSE:
      case MMCSD_R7_RESPONSE:
        events  = GD32_SDIO_RESPDONE_STA;
        timeout = MSEC2TICK(SDIO_CMDTIMEOUT_MS);
        break;

      default:
        return -EINVAL;
    }

  /* Then wait for the response (or timeout) */

  start = clock_systime_ticks();

  while ((sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET) & events) == 0)
    {
      if (clock_systime_ticks() - start > timeout)
        {
          mcerr("ERROR: Timeout cmd: %08" PRIx32 " events: %08" PRIx32
                " STA: %08" PRIx32 "\n",
                cmd, events, sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET));

          return -ETIMEDOUT;
        }
    }

  sdio_putreg32(priv, events, GD32H7_SDIO_INTC_OFFSET);
  return OK;
}

/****************************************************************************
 * Name: gd32_recv*
 *
 * Description:
 *   Receive response to SDIO command.  Only the critical payload is
 *   returned -- that is 32 bits for 48 bit status and 128 bits for 136 bit
 *   status.  The driver implementation should verify the correctness of
 *   the remaining, non-returned bits (CRCs, CMD index, etc.).
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *   Rx - Buffer in which to receive the response
 *
 * Returned Value:
 *   Number of bytes sent on success; a negated errno on failure.  Here a
 *   failure means only a failure to obtain the requested response (due to
 *   transport problem -- timeout, CRC, etc.).  The implementation only
 *   assures that the response is returned intact and does not check errors
 *   within the response itself.
 *
 ****************************************************************************/

static int gd32_recvshortcrc(struct sdio_dev_s *dev, uint32_t cmd,
                              uint32_t *rshort)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
#if defined(CONFIG_DEBUG_FEATURES)
  uint32_t respcmd;
#endif
  uint32_t regval;
  int ret = OK;

  /* R1  Command response (48-bit)
   *     47        0               Start bit
   *     46        0               Transmission bit (0=from card)
   *     45:40     bit5   - bit0   Command index (0-63)
   *     39:8      bit31  - bit0   32-bit card status
   *     7:1       bit6   - bit0   CRC7
   *     0         1               End bit
   *
   * R1b Identical to R1 with the additional busy signaling via the data
   *     line.
   *
   * R6  Published RCA Response (48-bit, SD card only)
   *     47        0               Start bit
   *     46        0               Transmission bit (0=from card)
   *     45:40     bit5   - bit0   Command index (0-63)
   *     39:8      bit31  - bit0   32-bit Argument Field, consisting of:
   *                               [31:16] New published RCA of card
   *                               [15:0]  Card status bits {23,22,19,12:0}
   *     7:1       bit6   - bit0   CRC7
   *     0         1               End bit
   */

#if defined(CONFIG_DEBUG_FEATURES)
  if (!rshort)
    {
      mcerr("ERROR: rshort=NULL\n");
      ret = -EINVAL;
    }

  /* Check that this is the correct response to this command */

  else if ((cmd & MMCSD_RESPONSE_MASK) != MMCSD_R1_RESPONSE &&
           (cmd & MMCSD_RESPONSE_MASK) != MMCSD_R1B_RESPONSE &&
           (cmd & MMCSD_RESPONSE_MASK) != MMCSD_R5_RESPONSE &&
           (cmd & MMCSD_RESPONSE_MASK) != MMCSD_R6_RESPONSE)
    {
      mcerr("ERROR: Wrong response CMD=%08" PRIx32 "\n", cmd);
      ret = -EINVAL;
    }
  else
#endif
    {
      /* Check if a timeout or CRC error occurred */

      regval = sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET);
      if ((regval & SDIO_STAT_CMDTMOUT) != 0)
        {
          mcerr("ERROR: Command timeout: %08" PRIx32 "\n", regval);
          ret = -ETIMEDOUT;
        }
      else if ((regval & SDIO_STAT_CCRCERR) != 0)
        {
          mcerr("ERROR: CRC failure: %08" PRIx32 "\n", regval);
          ret = -EIO;
        }
#if defined(CONFIG_DEBUG_FEATURES)
      else
        {
          /* Check response received is of desired command */

          respcmd = sdio_getreg32(priv, GD32H7_SDIO_RSPCMDIDX_OFFSET);
          if ((uint8_t)(respcmd & SDIO_RSPCMDIDX_MASK) !=
              (cmd & MMCSD_CMDIDX_MASK))
            {
              mcerr("ERROR: RESCMD=%02" PRIx32 " CMD=%08" PRIx32
                    "\n", respcmd, cmd);
              ret = -EINVAL;
            }
        }
#endif
    }

  /* Clear all pending message completion events and return the R1/R6
   * response.
   */

  sdio_putreg32(priv, GD32_SDIO_RESPDONE_ICR | GD32_SDIO_CMDDONE_ICR,
                 GD32H7_SDIO_INTC_OFFSET);
  *rshort = sdio_getreg32(priv, GD32H7_SDIO_RESP0_OFFSET);
  return ret;
}

static int gd32_recvlong(struct sdio_dev_s *dev, uint32_t cmd,
                          uint32_t rlong[4])
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t regval;
  int ret = OK;

  /* R2  CID, CSD register (136-bit)
   *     135       0               Start bit
   *     134       0               Transmission bit (0=from card)
   *     133:128   bit5   - bit0   Reserved
   *     127:1     bit127 - bit1   127-bit CID or CSD register
   *                               (including internal CRC)
   *     0         1               End bit
   */

#if defined(CONFIG_DEBUG_FEATURES)
  /* Check that R1 is the correct response to this command */

  if ((cmd & MMCSD_RESPONSE_MASK) != MMCSD_R2_RESPONSE)
    {
      mcerr("ERROR: Wrong response CMD=%08" PRIx32 "\n", cmd);
      ret = -EINVAL;
    }
  else
#endif
    {
      /* Check if a timeout or CRC error occurred */

      regval = sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET);
      if (regval & SDIO_STAT_CMDTMOUT)
        {
          mcerr("ERROR: Timeout STA: %08" PRIx32 "\n", regval);
          ret = -ETIMEDOUT;
        }
      else if (regval & SDIO_STAT_CCRCERR)
        {
          mcerr("ERROR: CRC fail STA: %08" PRIx32 "\n", regval);
          ret = -EIO;
        }
    }

  /* Return the long response */

  sdio_putreg32(priv, GD32_SDIO_RESPDONE_ICR | GD32_SDIO_CMDDONE_ICR,
                 GD32H7_SDIO_INTC_OFFSET);
  if (rlong)
    {
      rlong[0] = sdio_getreg32(priv, GD32H7_SDIO_RESP0_OFFSET);
      rlong[1] = sdio_getreg32(priv, GD32H7_SDIO_RESP1_OFFSET);
      rlong[2] = sdio_getreg32(priv, GD32H7_SDIO_RESP2_OFFSET);
      rlong[3] = sdio_getreg32(priv, GD32H7_SDIO_RESP3_OFFSET);
    }

  return ret;
}

static int gd32_recvshort(struct sdio_dev_s *dev, uint32_t cmd,
                           uint32_t *rshort)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t regval;
  int ret = OK;

  /* R3  OCR (48-bit)
   *     47        0               Start bit
   *     46        0               Transmission bit (0=from card)
   *     45:40     bit5   - bit0   Reserved
   *     39:8      bit31  - bit0   32-bit OCR register
   *     7:1       bit6   - bit0   Reserved
   *     0         1               End bit
   */

  /* Check that this is the correct response to this command */

#if defined(CONFIG_DEBUG_FEATURES)
  if ((cmd & MMCSD_RESPONSE_MASK) != MMCSD_R3_RESPONSE &&
      (cmd & MMCSD_RESPONSE_MASK) != MMCSD_R4_RESPONSE &&
      (cmd & MMCSD_RESPONSE_MASK) != MMCSD_R7_RESPONSE)
    {
      mcerr("ERROR: Wrong response CMD=%08" PRIx32 "\n", cmd);
      ret = -EINVAL;
    }
  else
#endif
    {
      /* Check if a timeout occurred (Apparently a CRC error can terminate
       * a good response)
       */

      regval = sdio_getreg32(priv, GD32H7_SDIO_STAT_OFFSET);
      if (regval & SDIO_STAT_CMDTMOUT)
        {
          mcerr("ERROR: Timeout STA: %08" PRIx32 "\n", regval);
          ret = -ETIMEDOUT;
        }
    }

  sdio_putreg32(priv, GD32_SDIO_RESPDONE_ICR | GD32_SDIO_CMDDONE_ICR,
                 GD32H7_SDIO_INTC_OFFSET);
  if (rshort)
    {
      *rshort = sdio_getreg32(priv, GD32H7_SDIO_RESP0_OFFSET);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_waitenable
 *
 * Description:
 *   Enable/disable of a set of SDIO wait events.  This is part of the
 *   the SDIO_WAITEVENT sequence.  The set of to-be-waited-for events is
 *   configured before calling gd32_eventwait.  This is done in this way
 *   to help the driver to eliminate race conditions between the command
 *   setup and the subsequent events.
 *
 *   The enabled events persist until either (1) SDIO_WAITENABLE is called
 *   again specifying a different set of wait events, or (2) SDIO_EVENTWAIT
 *   returns.
 *
 * Input Parameters:
 *   dev      - An instance of the SDIO device interface
 *   eventset - A bitset of events to enable or disable (see SDIOWAIT_*
 *              definitions). 0=disable; 1=enable.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_waitenable(struct sdio_dev_s *dev,
                             sdio_eventset_t eventset, uint32_t timeout)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  uint32_t waitmask = 0;
  irqstate_t flags;

  DEBUGASSERT(priv != NULL);
  flags = enter_critical_section();

  /* Disable event-related interrupts */

  gd32_configwaitints(priv, 0, 0, 0);

  /* Select the interrupt mask that will give us the appropriate wakeup
   * interrupts.
   */

  if ((eventset & SDIOWAIT_CMDDONE) != 0)
    {
      waitmask |= GD32_SDIO_CMDDONE_MASK;
    }

  if ((eventset & SDIOWAIT_RESPONSEDONE) != 0)
    {
      waitmask |= GD32_SDIO_RESPDONE_MASK;
    }

  if ((eventset & SDIOWAIT_TRANSFERDONE) != 0)
    {
      waitmask |= GD32_SDIO_XFRDONE_MASK;
    }

  /* Enable event-related interrupts */

  sdio_putreg32(priv, GD32_SDIO_WAITALL_ICR, GD32H7_SDIO_INTC_OFFSET);

  gd32_configwaitints(priv, waitmask, eventset, 0);

  /* Check if the timeout event is specified in the event set */

  if ((priv->waitevents & SDIOWAIT_TIMEOUT) != 0)
    {
      int delay;
      int ret;

      /* Yes.. Handle a cornercase: The user request a timeout event but
       * with timeout == 0?
       */

      if (!timeout)
        {
          gd32_endwait(priv, SDIOWAIT_TIMEOUT);
          leave_critical_section(flags);
          return;
        }

      /* Start the watchdog timer */

      delay = MSEC2TICK(timeout);
      ret   = wd_start(&priv->waitwdog, delay,
                       gd32_eventtimeout, (wdparm_t)priv);
      if (ret < OK)
        {
          mcerr("ERROR: wd_start failed: %d\n", ret);
          gd32_endwait(priv, SDIOWAIT_ERROR);
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_eventwait
 *
 * Description:
 *   Wait for one of the enabled events to occur (or a timeout).  Note that
 *   all events enabled by SDIO_WAITEVENTS are disabled when gd32_eventwait
 *   returns.  SDIO_WAITEVENTS must be called again before gd32_eventwait
 *   can be used again.
 *
 * Input Parameters:
 *   dev     - An instance of the SDIO device interface
 *   timeout - Maximum time in milliseconds to wait.  Zero means immediate
 *             timeout with no wait.  The timeout value is ignored if
 *             SDIOWAIT_TIMEOUT is not included in the waited-for eventset.
 *
 * Returned Value:
 *   Event set containing the event(s) that ended the wait.  Should always
 *   be non-zero.  All events are disabled after the wait concludes.
 *
 ****************************************************************************/

static sdio_eventset_t gd32_eventwait(struct sdio_dev_s *dev)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  sdio_eventset_t wkupevent = 0;
  irqstate_t flags;
  int ret;

  /* There is a race condition here... the event may have completed before
   * we get here.  In this case waitevents will be zero, but wkupevents will
   * be non-zero (and, hopefully, the semaphore count will also be non-zero.
   */

  flags = enter_critical_section();

  DEBUGASSERT(priv->waitevents != 0 || priv->wkupevent != 0);

  /* Loop until the event (or the timeout occurs). Race conditions are
   * avoided by calling gd32_waitenable prior to triggering the logic that
   * will cause the wait to terminate.  Under certain race conditions, the
   * waited-for may have already occurred before this function was called!
   */

  for (; ; )
    {
      /* Wait for an event in event set to occur.  If this the event has
       * already occurred, then the semaphore will already have been
       * incremented and there will be no wait.
       */

      ret = nxsem_wait_uninterruptible(&priv->waitsem);
      if (ret < 0)
        {
          /* Task canceled.  Cancel the wdog (assuming it was started) and
           * return an SDIO error.
           */

          wd_cancel(&priv->waitwdog);
          wkupevent = SDIOWAIT_ERROR;
          goto errout_with_waitints;
        }

      wkupevent = priv->wkupevent;

      /* Check if the event has occurred.  When the event has occurred, then
       * evenset will be set to 0 and wkupevent will be set to a nonzero
       * value.
       */

      if (wkupevent != 0)
        {
          /* Yes... break out of the loop with wkupevent non-zero */

          break;
        }
    }

  /* Disable event-related interrupts */

errout_with_waitints:
  if ((wkupevent & (SDIOWAIT_TIMEOUT | SDIOWAIT_ERROR)) != 0)
    {
      gd32_cancel(dev);
    }
  else
    {
      gd32_configwaitints(priv, 0, 0, 0);
    }

  leave_critical_section(flags);

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  if (priv->bounce_rx)
    {
      /* gd32_endtransfer disabled IDMA before releasing this thread.
       * Complete a successful bounced receive here rather than copying a
       * multi-block transfer in interrupt context.
       */

      if ((wkupevent & SDIOWAIT_TRANSFERDONE) != 0 &&
          (wkupevent & ~SDIOWAIT_TRANSFERDONE) == 0)
        {
          DEBUGASSERT(priv->receivecnt <= SDIO_IDMA_BUFFER_SIZE);

#  if defined(SDIO_HAVE_DCACHE)
          up_invalidate_dcache((uintptr_t)priv->idmabuffer,
                               (uintptr_t)priv->idmabuffer +
                               priv->receivecnt);
#  endif
          memcpy(priv->buffer, priv->idmabuffer, priv->receivecnt);
        }

      priv->bounce_rx = false;
    }
#endif

  return wkupevent;
}

/****************************************************************************
 * Name: gd32_callbackenable
 *
 * Description:
 *   Enable/disable of a set of SDIO callback events.  This is part of the
 *   the SDIO callback sequence.  The set of events is configured to enabled
 *   callbacks to the function provided in gd32_registercallback.
 *
 *   Events are automatically disabled once the callback is performed and no
 *   further callback events will occur until they are again enabled by
 *   calling this method.
 *
 * Input Parameters:
 *   dev      - An instance of the SDIO device interface
 *   eventset - A bitset of events to enable or disable (see SDIOMEDIA_*
 *              definitions). 0=disable; 1=enable.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_callbackenable(struct sdio_dev_s *dev,
                                 sdio_eventset_t eventset)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;

  mcinfo("eventset: %02" PRIx8 "\n", eventset);
  DEBUGASSERT(priv != NULL);

  priv->cbevents = eventset;
  gd32_callback(priv);
}

/****************************************************************************
 * Name: gd32_registercallback
 *
 * Description:
 *   Register a callback that that will be invoked on any media status
 *   change.  Callbacks should not be made from interrupt handlers, rather
 *   interrupt level events should be handled by calling back on the work
 *   thread.
 *
 *   When this method is called, all callbacks should be disabled until they
 *   are enabled via a call to SDIO_CALLBACKENABLE
 *
 * Input Parameters:
 *   dev -      Device-specific state data
 *   callback - The function to call on the media change
 *   arg -      A caller provided value to return with the callback
 *
 * Returned Value:
 *   0 on success; negated errno on failure.
 *
 ****************************************************************************/

static int gd32_registercallback(struct sdio_dev_s *dev,
                                  worker_t callback, void *arg)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;

  /* Disable callbacks and register this callback and is argument */

  mcinfo("Register %p(%p)\n", callback, arg);
  DEBUGASSERT(priv != NULL);

  priv->cbevents = 0;
  priv->cbarg    = arg;
  priv->callback = callback;
  return OK;
}

/****************************************************************************
 * Name: gd32_idma_accessible
 *
 * Description:
 *   Return true only when the complete client buffer is in RAM that the
 *   SDIO can access directly through IDMA.  Keep this as
 *   a positive allow-list: addresses not explicitly covered must bounce or
 *   be rejected.
 ****************************************************************************/

static bool gd32_idma_accessible(struct gd32_dev_s *priv,
                                  const uint8_t *buffer, size_t buflen)
{
  uintptr_t start = (uintptr_t)buffer;
  uintptr_t end   = start + buflen;

  if (buflen == 0 || end < start)
    {
      return false;
    }

  if (start >= GD32_SDIO_IDMA_AXI_START && end <= GD32_SDIO_IDMA_AXI_END)
    {
      return true;
    }

#ifdef CONFIG_GD32H7_SDIO1
  if (priv->base == GD32H7_SDIO1_BASE &&
      start >= GD32_SDIO_IDMA_SRAM_START && end <= GD32_SDIO_IDMA_SRAM_END)
    {
      return true;
    }
#endif

  return false;
}

/****************************************************************************
 * Name: gd32_idma_bounce_required
 *
 * Description:
 *   Return true when IDMA cannot safely access a client buffer directly.
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
static bool gd32_idma_bounce_required(struct gd32_dev_s *priv,
                                       const uint8_t *buffer, size_t buflen)
{
  uintptr_t start = (uintptr_t)buffer;

  if (!gd32_idma_accessible(priv, buffer, buflen))
    {
      return true;
    }

#if defined(SDIO_HAVE_DCACHE)
  return (start & (SDIO_DCACHE_LINESIZE - 1)) != 0 ||
         (buflen & (SDIO_DCACHE_LINESIZE - 1)) != 0;
#else
  return (start & 3) != 0;
#endif
}
#endif

/****************************************************************************
 * Name: gd32_dmapreflight
 *
 * Description:
 *   Preflight an SDIO DMA operation.  If the buffer is not well-formed for
 *   SDIO DMA transfer (alignment, size, etc.) returns an error.
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *   buffer - The memory to DMA to/from
 *   buflen - The size of the DMA transfer in bytes
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 ****************************************************************************/

static int gd32_dmapreflight(struct sdio_dev_s *dev,
                              const uint8_t *buffer, size_t buflen)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;

  DEBUGASSERT(priv != NULL);

  if (buffer == NULL || buflen == 0 ||
      buflen > UINTPTR_MAX - (uintptr_t)buffer)
    {
      return -EINVAL;
    }

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  if (buflen > SDIO_IDMA_BUFFER_SIZE)
    {
      return -E2BIG;
    }

  if (gd32_idma_bounce_required(priv, buffer, buflen))
    {
      return OK;
    }
#endif

  /* IDMA must be able to access the complete buffer directly. */

  if (!gd32_idma_accessible(priv, buffer, buflen))
    {
      mcerr("invalid IDMA address "
            "buffer:0x%08" PRIxPTR " end:0x%08" PRIxPTR "\n",
            (uintptr_t)buffer, (uintptr_t)(buffer + buflen - 1));
      return -EFAULT;
    }

#if defined(SDIO_HAVE_DCACHE) && !defined(SDIO_DCACHE_WRITETHROUGH)
  /* buffer alignment is required for DMA transfers with dcache in buffered
   * mode (not write-through) because a) arch_invalidate_dcache could lose
   * buffered writes and b) arch_flush_dcache could corrupt adjacent memory
   * if the maddr and the mend+1, the next next address are not on
   * SDIO_DCACHE_LINESIZE boundaries.
   */

  if (((uintptr_t)buffer & (SDIO_DCACHE_LINESIZE - 1)) != 0 ||
      ((uintptr_t)(buffer + buflen) & (SDIO_DCACHE_LINESIZE - 1)) != 0)
    {
      mcerr("dcache unaligned "
            "buffer:%p end:%p\n",
            buffer, buffer + buflen - 1);
      return -EFAULT;
    }
#endif

  return 0;
}

/****************************************************************************
 * Name: gd32_dmarecvsetup
 *
 * Description:
 *   Setup to perform a read DMA.  If the processor supports a data cache,
 *   then this method will also make sure that the contents of the DMA memory
 *   and the data cache are coherent.  For read transfers this may mean
 *   invalidating the data cache.
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *   buffer - The memory to DMA from
 *   buflen - The size of the DMA transfer in bytes
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_dmarecvsetup(struct sdio_dev_s *dev,
                              uint8_t *buffer, size_t buflen)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  int ret;

  ret = gd32_dmapreflight(dev, buffer, buflen);
  if (ret < 0)
    {
      return ret;
    }

  /* Stop the previous data path before touching receive buffers. */

  gd32_datadisable(priv);

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  priv->bounce_rx = gd32_idma_bounce_required(priv, buffer, buflen);
  priv->unaligned_rx = false;

#  if defined(SDIO_HAVE_DCACHE)
  if (priv->bounce_rx)
    {
      up_invalidate_dcache((uintptr_t)priv->idmabuffer,
                           (uintptr_t)priv->idmabuffer + buflen);
    }
  else
    {
      up_invalidate_dcache((uintptr_t)buffer, (uintptr_t)buffer + buflen);
    }
#  endif
#else
#  if defined(SDIO_HAVE_DCACHE)
  if (((uintptr_t)buffer & (SDIO_DCACHE_LINESIZE - 1)) != 0 ||
      (buflen & (SDIO_DCACHE_LINESIZE - 1)) != 0)
    {
      /* Preserve the legacy single-block bounce path when the new
       * multi-block bounce buffer is disabled.
       */

      up_invalidate_dcache((uintptr_t)priv->idmabuffer,
                           (uintptr_t)priv->idmabuffer +
                           priv->blocksize);
      priv->unaligned_rx = true;
    }
  else
    {
      up_invalidate_dcache((uintptr_t)buffer, (uintptr_t)buffer + buflen);
      priv->unaligned_rx = false;
    }
#  else
  priv->unaligned_rx = ((uintptr_t)buffer & 3) != 0;
#  endif
#endif

  /* Initialize register sampling */

  /* Save the destination buffer information for use by the interrupt
   * handler.
   */

  priv->buffer      = (uint32_t *)buffer;
  priv->remaining  = buflen;
  priv->receivecnt = buflen;

  /* Then set up the SDIO data path */

  gd32_dataconfig(priv, SDIO_DTIMER_DATATIMEOUT_MS, buflen, true);

  /* Configure the RX DMA */

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  if (priv->bounce_rx)
    {
      sdio_putreg32(priv, (uintptr_t)priv->idmabuffer,
                     GD32H7_SDIO_IDMAADDR0_OFFSET);
    }
  else
#endif
  if (priv->unaligned_rx)
    {
      sdio_putreg32(priv, (uintptr_t)priv->idmabuffer,
                     GD32H7_SDIO_IDMAADDR0_OFFSET);
    }
  else
    {
      sdio_putreg32(priv, (uintptr_t)priv->buffer,
                     GD32H7_SDIO_IDMAADDR0_OFFSET);
    }

  sdio_putreg32(priv, SDIO_IDMACTL_IDMAEN,
                 GD32H7_SDIO_IDMACTL_OFFSET);

  /* And enable interrupts */

  gd32_configxfrints(priv, GD32_SDIO_DMARECV_MASK);

  return OK;
}

/****************************************************************************
 * Name: gd32_dmasendsetup
 *
 * Description:
 *   Setup to perform a write DMA.  If the processor supports a data cache,
 *   then this method will also make sure that the contents of the DMA memory
 *   and the data cache are coherent.  For write transfers, this may mean
 *   flushing the data cache.
 *
 * Input Parameters:
 *   dev    - An instance of the SDIO device interface
 *   buffer - The memory to DMA into
 *   buflen - The size of the DMA transfer in bytes
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_dmasendsetup(struct sdio_dev_s *dev,
                              const uint8_t *buffer, size_t buflen)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  const uint8_t *dma_buffer = buffer;
  int ret;

  ret = gd32_dmapreflight(dev, buffer, buflen);
  if (ret < 0)
    {
      return ret;
    }

  priv->unaligned_rx = false;
#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  priv->bounce_rx = false;
#endif

  /* Reset the DPSM configuration */

  gd32_datadisable(priv);

  /* Initialize register sampling */

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  if (gd32_idma_bounce_required(priv, buffer, buflen))
    {
      memcpy(priv->idmabuffer, buffer, buflen);
      dma_buffer = priv->idmabuffer;
    }
#endif

  /* Flush cache to physical memory when not in DTCM memory */

#if defined(SDIO_HAVE_DCACHE) && \
      !defined(SDIO_DCACHE_WRITETHROUGH)
#  if defined(DTCM_START)
  if ((uintptr_t)dma_buffer < DTCM_START ||
      (uintptr_t)dma_buffer + buflen > DTCM_END)
#  endif
    {
      up_clean_dcache((uintptr_t)dma_buffer,
                      (uintptr_t)dma_buffer + buflen);
    }
#endif

  /* Save the source buffer information for use by the interrupt handler */

  priv->buffer     = (uint32_t *)dma_buffer;
  priv->remaining  = buflen;
  priv->receivecnt = 0;

  /* Then set up the SDIO data path */

  gd32_dataconfig(priv, SDIO_DTIMER_DATATIMEOUT_MS, buflen, false);

  /* Configure the TX DMA */

  sdio_putreg32(priv, (uintptr_t)priv->buffer,
                 GD32H7_SDIO_IDMAADDR0_OFFSET);

  sdio_putreg32(priv, SDIO_IDMACTL_IDMAEN,
                 GD32H7_SDIO_IDMACTL_OFFSET);

  /* Enable TX interrupts */

  gd32_configxfrints(priv, GD32_SDIO_DMASEND_MASK);
  return OK;
}

/****************************************************************************
 * Name: gd32_callback
 *
 * Description:
 *   Perform callback.
 *
 * Assumptions:
 *   This function does not execute in the context of an interrupt handler.
 *   It may be invoked on any user thread or scheduled on the work thread
 *   from an interrupt handler.
 *
 ****************************************************************************/

static void gd32_callback(void *arg)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)arg;

  /* Is a callback registered? */

  DEBUGASSERT(priv != NULL);
  mcinfo("Callback %p(%p) cbevents: %02" PRIx8 " cdstatus: %02" PRIx8 "\n",
         priv->callback, priv->cbarg, priv->cbevents, priv->cdstatus);

  if (priv->callback)
    {
      /* Yes.. Check for enabled callback events */

      if ((priv->cdstatus & SDIO_STATUS_PRESENT) != 0)
        {
          /* Media is present.  Is the media inserted event enabled? */

          if ((priv->cbevents & SDIOMEDIA_INSERTED) == 0)
            {
              /* No... return without performing the callback */

              return;
            }
        }
      else
        {
          /* Media is not present.  Is the media eject event enabled? */

          if ((priv->cbevents & SDIOMEDIA_EJECTED) == 0)
            {
              /* No... return without performing the callback */

              return;
            }
        }

      /* Perform the callback, disabling further callbacks.  Of course, the
       * the callback can (and probably should) re-enable callbacks.
       */

      priv->cbevents = 0;

      /* Callbacks cannot be performed in the context of an interrupt
       * handler.  If we are in an interrupt handler, then queue the
       * callback to be performed later on the work thread.
       */

      if (up_interrupt_context())
        {
          /* Yes.. queue it */

          mcinfo("Queuing callback to %p(%p)\n",
                 priv->callback, priv->cbarg);

          work_queue(HPWORK, &priv->cbwork, priv->callback,
                     priv->cbarg, 0);
        }
      else
        {
          /* No.. then just call the callback here */

          mcinfo("Callback to %p(%p)\n", priv->callback, priv->cbarg);
          priv->callback(priv->cbarg);
        }
    }
}

/****************************************************************************
 * Name: gd32_default
 *
 * Description:
 *   Restore SDIO registers to their default, reset values
 *
 ****************************************************************************/

static void gd32_default(struct gd32_dev_s *priv)
{
  sdio_putreg32(priv, 0, GD32H7_SDIO_PWRCTL_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_CLKCTL_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_CMDAGMT_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_CMDCTL_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_DATATO_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_DATALEN_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_DATACTL_OFFSET);
  sdio_putreg32(priv, SDIO_INTC_ALLFLAGS, GD32H7_SDIO_INTC_OFFSET);
  sdio_putreg32(priv, 0, GD32H7_SDIO_INTEN_OFFSET);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sdio_initialize
 *
 * Description:
 *   Initialize SDIO for operation.
 *
 * Input Parameters:
 *   slotno - Not used.
 *
 * Returned Values:
 *   A reference to an SDIO interface structure.  NULL is returned on
 *   failures.
 *
 ****************************************************************************/

struct sdio_dev_s *sdio_initialize(int slotno)
{
  struct gd32_dev_s *priv = NULL;

#if defined(CONFIG_GD32H7_SDIO0)
  if (slotno == 0)
    {
      /* Select SDIO0 */

      priv = &g_sdio0dev;

      /* Kernel clock, then the bus clock of the SDIO */

      modifyreg32(GD32H7_RCU_CFG4, RCU_CFG4_SDIO0SEL,
                  BOARD_SDIO_CLKSEL ? RCU_CFG4_SDIO0SEL : 0);

#  if defined(CONFIG_GD32H7_SDIO0_WIDTH_D1_ONLY)
      priv->onebit = true;
#  else
      priv->onebit = false;
#  endif

#  if defined(CONFIG_GD32H7_SDIO0_SD_HS_MODE)
      priv->highspeed = true;
#  else
      priv->highspeed = false;
#  endif

      /* Configure GPIOs for 4-bit, wide-bus operation (the chip is capable
       * of 8-bit wide bus operation but D4-D7 are not configured).
       *
       * If bus is multiplexed then there is a custom bus configuration
       * utility in the scope of the board support package.
       */

#  ifndef CONFIG_SDIO_MUXBUS
      gd32_gpio_config(SDIO0_PULL(GPIO_SDIO0_D0));
#    ifndef CONFIG_GD32H7_SDIO0_WIDTH_D1_ONLY
      gd32_gpio_config(SDIO0_PULL(GPIO_SDIO0_D1));
      gd32_gpio_config(SDIO0_PULL(GPIO_SDIO0_D2));
      gd32_gpio_config(SDIO0_PULL(GPIO_SDIO0_D3));
#    endif
      gd32_gpio_config(GPIO_SDIO0_CK);
      gd32_gpio_config(SDIO0_PULL(GPIO_SDIO0_CMD));
#  endif
    }
  else
#endif
#if defined(CONFIG_GD32H7_SDIO1)
  if (slotno == SDIO1_SLOT)
    {
      /* Select SDIO1 */

      priv = &g_sdio1dev;

      /* Kernel clock, then the bus clock of the SDIO */

      modifyreg32(GD32H7_RCU_CFG3, RCU_CFG3_SDIO1SEL,
                  BOARD_SDIO_CLKSEL ? RCU_CFG3_SDIO1SEL : 0);

#  if defined(CONFIG_GD32H7_SDIO1_WIDTH_D1_ONLY)
      priv->onebit = true;
#  else
      priv->onebit = false;
#  endif

#  if defined(CONFIG_GD32H7_SDIO1_SD_HS_MODE)
      priv->highspeed = true;
#  else
      priv->highspeed = false;
#  endif

      /* Configure GPIOs for 4-bit, wide-bus operation (the chip is capable
       * of 8-bit wide bus operation but D4-D7 are not configured).
       *
       * If bus is multiplexed then there is a custom bus configuration
       * utility in the scope of the board support package.
       */

#  ifndef CONFIG_SDIO_MUXBUS
      gd32_gpio_config(SDIO1_PULL(GPIO_SDIO1_D0));
#    ifndef CONFIG_GD32H7_SDIO1_WIDTH_D1_ONLY
      gd32_gpio_config(SDIO1_PULL(GPIO_SDIO1_D1));
      gd32_gpio_config(SDIO1_PULL(GPIO_SDIO1_D2));
      gd32_gpio_config(SDIO1_PULL(GPIO_SDIO1_D3));
#    endif
      gd32_gpio_config(GPIO_SDIO1_CK);
      gd32_gpio_config(SDIO1_PULL(GPIO_SDIO1_CMD));
#  endif
    }
  else
#endif
    {
      mcerr("ERROR: Unsupported SDIO slot: %d\n", slotno);
      return NULL;
    }

  modifyreg32(priv->enreg, 0, priv->rcubit);

#if defined(CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BUFFER)
  if (gd32_idma_bounce_required(priv, priv->idmabuffer,
                                 SDIO_IDMA_BUFFER_SIZE))
    {
      mcerr("ERROR: SDIO IDMA bounce buffer is not DMA accessible\n");
      return NULL;
    }
#endif

  /* Reset the card and assure that it is in the initial, unconfigured
   * state.
   */

  gd32_reset(&priv->dev);
  return &priv->dev;
}

/****************************************************************************
 * Name: sdio_mediachange
 *
 * Description:
 *   Called by board-specific logic -- possible from an interrupt handler --
 *   in order to signal to the driver that a card has been inserted or
 *   removed from the slot
 *
 * Input Parameters:
 *   dev        - An instance of the SDIO driver device state structure.
 *   cardinslot - true is a card has been detected in the slot; false if a
 *                card has been removed from the slot.  Only transitions
 *                (inserted->removed or removed->inserted should be reported)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void sdio_mediachange(struct sdio_dev_s *dev, bool cardinslot)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  sdio_statset_t cdstatus;
  irqstate_t flags;

  /* Update card status */

  flags = enter_critical_section();
  cdstatus = priv->cdstatus;
  if (cardinslot)
    {
      priv->cdstatus |= SDIO_STATUS_PRESENT;
    }
  else
    {
      priv->cdstatus &= ~SDIO_STATUS_PRESENT;
    }

  leave_critical_section(flags);

  mcinfo("cdstatus OLD: %02" PRIx8 " NEW: %02" PRIx8 "\n",
         cdstatus, priv->cdstatus);

  /* Perform any requested callback if the status has changed */

  if (cdstatus != priv->cdstatus)
    {
      gd32_callback(priv);
    }
}

/****************************************************************************
 * Name: sdio_wrprotect
 *
 * Description:
 *   Called by board-specific logic to report if the card in the slot is
 *   mechanically write protected.
 *
 * Input Parameters:
 *   dev       - An instance of the SDIO driver device state structure.
 *   wrprotect - true is a card is writeprotected.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void sdio_wrprotect(struct sdio_dev_s *dev, bool wrprotect)
{
  struct gd32_dev_s *priv = (struct gd32_dev_s *)dev;
  irqstate_t flags;

  /* Update card status */

  flags = enter_critical_section();
  if (wrprotect)
    {
      priv->cdstatus |= SDIO_STATUS_WRPROTECTED;
    }
  else
    {
      priv->cdstatus &= ~SDIO_STATUS_WRPROTECTED;
    }

  mcinfo("cdstatus: %02" PRIx8 "\n", priv->cdstatus);
  leave_critical_section(flags);
}

#endif /* CONFIG_GD32H7_SDIO0 || CONFIG_GD32H7_SDIO1 */
