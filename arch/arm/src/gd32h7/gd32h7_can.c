/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_can.c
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

/* SocketCAN driver for the CAN controllers of the GD32H73x/75x.  The
 * controller is a FlexCAN under other names (see hardware/gd32h7_can.h),
 * so this driver follows the structure of the i.MX RT FlexCAN driver
 * (arch/arm/src/imxrt/imxrt_flexcan.c): Rx and Tx mailboxes, reception on
 * the high priority work queue, transmission completions and deadline
 * aborts on the low priority work queue.
 *
 * Mailbox use: mailboxes 0 .. RXMBCOUNT - 1 receive (Rx mailbox queue
 * enabled, private filters all "don't care" or set by the hardware filter
 * ioctls), the next TXMBCOUNT mailboxes transmit.  With CONFIG_NET_CAN_CANFD
 * the controller runs in CAN FD mode with 64-byte mailboxes (7 at most); it
 * receives and sends both classical and FD frames.
 *
 * With CONFIG_GD32H7_CAN_RXFIFO_DMA (classical CAN only) the Rx FIFO and
 * its ID filter table take mailboxes 0 .. 7 and a DMA channel moves each
 * received frame from the FIFO output to a ring in memory.  The Rx FIFO
 * cannot be enabled together with CAN FD (user manual, Rx FIFO reception).
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <errno.h>
#include <debug.h>

#include <sys/time.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/wdog.h>
#include <nuttx/wqueue.h>
#include <nuttx/spinlock.h>
#include <nuttx/can.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/can.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_can.h"
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
#  include "gd32h7_dma.h"
#  include "hardware/gd32h7_dma.h"
#endif
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_CAN

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Work queues: transmission and errors on the low priority queue,
 * reception on the high priority queue.
 */

#define CANWORK                LPWORK
#define CANRCVWORK             HPWORK

#ifdef CONFIG_NET_CAN_RAW_TX_DEADLINE
#  if !defined(CONFIG_SCHED_WORKQUEUE)
#    error Work queue support is required
#  endif
#  define TX_TIMEOUT_WQ
#endif

#define MASKSTDID              0x000007ff
#define MASKEXTID              0x1fffffff
#define FLAGEFF                (1u << 31) /* Extended frame format */
#define FLAGRTR                (1u << 30) /* Remote transmission request */

/* Mailboxes.  TXMBFIRST is the first Tx mailbox: after the Rx mailboxes,
 * or after the Rx FIFO and its 8 ID filter table elements, which take the
 * place of mailboxes 0 .. 7 (CAN_CTL2 RFFN = 0, user manual table "Rx FIFO
 * filter element number").
 */

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
#  if defined(CONFIG_NET_CAN_CANFD)
#    error The Rx FIFO does not work in CAN FD mode
#  endif
#  define RXMBCOUNT            0
#  define TXMBFIRST            8
#  define RXFIFO_NFILTERS      8          /* ID filter table, RFFN = 0 */
#  define RXFIFO_FILTER_OFFSET 0x60       /* FDES4, from the mailbox RAM */
#  define RXDMA_FRAMES         CONFIG_GD32H7_CAN_RXDMA_FRAMES
#  define RXDMA_SLOTWORDS      8          /* 4 FIFO words, padded to one
                                           * 32-byte data cache line */
#else
#  define RXMBCOUNT            CONFIG_GD32H7_CAN_RXMB
#  define TXMBFIRST            RXMBCOUNT
#endif

#define TXMBCOUNT              CONFIG_GD32H7_CAN_TXMB
#define TOTALMBCOUNT           (TXMBFIRST + TXMBCOUNT)

/* Hardware filters (SIOCACANSTDFILTER / SIOCACANEXTFILTER), each one taking
 * a share of the Rx mailboxes or of the Rx FIFO ID filter table elements.
 */

#define NFILTERS               8

#if defined(CONFIG_NET_CAN_CANFD) && !defined(CONFIG_GD32H7_HAVE_CANFD)
#  error This chip has no CAN FD: disable CONFIG_NET_CAN_CANFD
#endif

#ifdef CONFIG_NET_CAN_CANFD
#  define MB_PAYLOAD           64         /* CAN_FDCTL.MDSZ = 64 bytes */
#  define MB_MAX               7
#else
#  define MB_PAYLOAD           8
#  define MB_MAX               32
#endif

#define MB_SIZE                (MB_PAYLOAD + CAN_MDES_DATA_OFFSET)

/* CAN_CTL0.MSZ counts 4-word units (one 8-byte mailbox each) */

#define MB_UNITS               ((TOTALMBCOUNT * MB_SIZE + 15) / 16)

#if TOTALMBCOUNT > MB_MAX
#  ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
#    error CONFIG_GD32H7_CAN_TXMB > 24 (8 mailboxes taken by the Rx FIFO)
#  elif defined(CONFIG_NET_CAN_CANFD)
#    error CONFIG_GD32H7_CAN_RXMB + CONFIG_GD32H7_CAN_TXMB > 7 (CAN FD)
#  else
#    error CONFIG_GD32H7_CAN_RXMB + CONFIG_GD32H7_CAN_TXMB > 32
#  endif
#endif

#define IFLAG_ALL              (0xffffffffu >> (32 - TOTALMBCOUNT))
#define IFLAG_RX               ((1u << RXMBCOUNT) - 1)
#define IFLAG_TX               (IFLAG_ALL & ~((1u << TXMBFIRST) - 1))

/* Filter data bits of CAN_RFIFOMPFx and of the Rx FIFO ID filter table
 * elements (format A): RTR, IDE, then the identifier as in MDES1.
 */

#define FILTER_RTR             (1u << 31)
#define FILTER_IDE             (1u << 30)

/* Space after the frame in the Tx buffer for the deadline (struct timeval)
 * that the socket layer appends to it.
 */

#define MSG_DATA               sizeof(struct timeval)

#ifdef CONFIG_NET_CAN_CANFD
#  define POOL_SIZE            (sizeof(struct canfd_frame) + MSG_DATA)
#else
#  define POOL_SIZE            (sizeof(struct can_frame) + MSG_DATA)
#endif

#define POOL_WORDS             ((POOL_SIZE + 3) / 4)

/* Clock of the protocol controller (CANCLK), RCU_CFG1.CANxSEL */

#ifdef CONFIG_GD32H7_CAN_CLKSRC_HXTAL
#  define CAN_CLKSEL           0          /* CK_HXTAL */
#  define CAN_CLK_FREQ         BOARD_HXTAL_FREQUENCY
#elif defined(CONFIG_GD32H7_CAN_CLKSRC_APB2DIV2)
#  define CAN_CLKSEL           2          /* CK_APB2 / 2 */
#  define CAN_CLK_FREQ         (BOARD_PCLK2_FREQUENCY / 2)
#else
#  define CAN_CLKSEL           1          /* CK_APB2 */
#  define CAN_CLK_FREQ         BOARD_PCLK2_FREQUENCY
#endif

/* Bit timing limits, in time quanta (CAN_BT and CAN_FDBT).  The nominal
 * phase buffer segment 2 is at least 2 tq (user manual, bit time); the
 * data one too (GigaDevice library, can_fd_config()).
 */

#define PRESDIV_MAX            1024

#define NOM_PROP_MIN           1
#define NOM_PROP_MAX           64
#define NOM_PBS1_MAX           32
#define NOM_PBS2_MIN           2
#define NOM_PBS2_MAX           32
#define NOM_SJW_MAX            32
#define NOM_NUMTQ_MIN          8
#define NOM_NUMTQ_MAX          (1 + NOM_PROP_MAX + NOM_PBS1_MAX + NOM_PBS2_MAX)

#define DATA_PROP_MIN          0
#define DATA_PROP_MAX          CAN_FDBT_DPTS_MAX
#define DATA_PBS1_MAX          CAN_FDBT_DPBS_MAX
#define DATA_PBS2_MIN          2
#define DATA_PBS2_MAX          CAN_FDBT_DPBS_MAX
#define DATA_SJW_MAX           CAN_FDBT_DSJW_MAX
#define DATA_NUMTQ_MIN         5
#define DATA_NUMTQ_MAX         (1 + DATA_PROP_MAX + DATA_PBS1_MAX + \
                                DATA_PBS2_MAX)

/* Timeout of the mode changes, in units of 10 us */

#define MODE_TIMEOUT           1000

/* Polls of an Rx mailbox that a shift-in is updating (CODE bit 0) */

#define RXBUSY_POLLS           100

/* CAN_ERR1 error flags.  Each one is set by the protocol controller on
 * the matching bus error and cleared when CAN_ERR1 is read, so a read
 * reports the error types seen since the previous read.
 */

#define ERR1_ERRFLAGS          (CAN_ERR1_STFERR | CAN_ERR1_FMERR | \
                                CAN_ERR1_CRCERR | CAN_ERR1_ACKERR | \
                                CAN_ERR1_BDERR | CAN_ERR1_BRERR | \
                                CAN_ERR1_STFFERR | CAN_ERR1_FMFERR | \
                                CAN_ERR1_CRCFERR | CAN_ERR1_BDFERR | \
                                CAN_ERR1_BRFERR)

/* CAN_ERR1 event flags, cleared by writing one */

#define ERR1_W1CFLAGS          (CAN_ERR1_ERRSF | CAN_ERR1_BOF | \
                                CAN_ERR1_RWERRIF | CAN_ERR1_TWERRIF | \
                                CAN_ERR1_BORF | CAN_ERR1_ERRFSF | \
                                CAN_ERR1_ERROVR)

#ifdef CONFIG_NET_CAN_ERRORS

/* Error interrupts.  The state change ones (bus off, bus off recovery and
 * the error warnings) are re-enabled as soon as they have been reported.
 * The error summary ones fire once per error frame, at bus rate on a bus
 * without another node: they stay off for ERR_HOLDOFF after a report.
 */

#  define CTL1_STATEINT        (CAN_CTL1_BOIE | CAN_CTL1_TWERRIE | \
                                CAN_CTL1_RWERRIE)
#  define CTL2_STATEINT        (CAN_CTL2_BORIE)
#  define CTL1_ERRINT          (CAN_CTL1_ERRSIE)
#  ifdef CONFIG_NET_CAN_CANFD
#    define CTL2_ERRINT        (CAN_CTL2_ERRFSIE)
#  else
#    define CTL2_ERRINT        0
#  endif

#  define ERR_HOLDOFF          MSEC2TICK(10)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_NET_CAN_RAW_TX_DEADLINE
struct txmbstats
{
  struct timeval deadline;      /* Zero when the mailbox holds no frame */
};
#endif

/* Bit timing, in time quanta (not in the register encoding) */

struct gd32_timeseg_s
{
  uint32_t bitrate;             /* Bit rate, bit/s */
  int32_t  samplep;             /* Sample point, percent */
  uint16_t presdiv;             /* Prescaler, 1 .. 1024 */
  uint8_t  propseg;             /* Propagation segment */
  uint8_t  pseg1;               /* Phase buffer segment 1 */
  uint8_t  pseg2;               /* Phase buffer segment 2 */
  uint8_t  sjw;                 /* Resynchronization jump width */
};

/* Field ranges of CAN_BT (nominal) or CAN_FDBT (data) */

struct gd32_seglimits_s
{
  uint8_t prop_min;
  uint8_t prop_max;
  uint8_t pbs1_max;
  uint8_t pbs2_min;
  uint8_t pbs2_max;
  uint8_t sjw_max;
  uint8_t numtq_min;
  uint8_t numtq_max;
};

/* One hardware filter: frames whose identifier matches id under mask */

struct gd32_filter_s
{
  uint32_t id;                  /* 11- or 29-bit identifier */
  uint32_t mask;                /* Identifier bits that must match */
  bool     ext;                 /* Extended (29-bit) identifiers */
};

/* Fixed configuration of one controller */

struct gd32_can_config_s
{
  uint32_t base;                /* Register base address */
  uint32_t tx_pin;              /* GPIO configuration of CANx_TX */
  uint32_t rx_pin;              /* GPIO configuration of CANx_RX */
  uint32_t rcu_en;              /* RCU_ADDAPB2EN bit */
  uint32_t rcu_rst;             /* RCU_ADDAPB2RST bit */
  uint32_t clksel_shift;        /* RCU_CFG1.CANxSEL position */
  uint32_t clksel_mask;         /* RCU_CFG1.CANxSEL mask */
  uint32_t bitrate;             /* Default nominal bit rate */
  int32_t  samplep;             /* Default nominal sample point */
#ifdef CONFIG_NET_CAN_CANFD
  uint32_t data_bitrate;        /* Default data bit rate */
  int32_t  data_samplep;        /* Default data sample point */
#endif
  int      mb_irq;              /* Mailbox interrupt */
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  uint8_t  dmareq;              /* DMAMUX request of the Rx FIFO */
#endif
#ifdef CONFIG_NET_CAN_ERRORS
  int      boff_irq;            /* Bus off / bus off recovery */
  int      err_irq;             /* Error summary */
  int      ferr_irq;            /* Error summary, FD data phase */
  int      tec_irq;             /* Tx error warning */
  int      rec_irq;             /* Rx error warning */
#endif
};

/* The gd32_driver_s encapsulates all state information for a single
 * controller.
 */

struct gd32_driver_s
{
  const struct gd32_can_config_s *config;
  uint32_t base;                /* Register base address */
  bool bifup;                   /* true:ifup false:ifdown */
  spinlock_t lock;
#ifdef TX_TIMEOUT_WQ
  struct wdog_s txtimeout[TXMBCOUNT]; /* TX deadline timers */
#endif
  struct work_s rcvwork;        /* Reception work */
  struct work_s irqwork;        /* Tx completion and deadline work */
  struct work_s pollwork;       /* For deferring poll work to the wq */
#ifdef CONFIG_NET_CAN_ERRORS
  struct work_s errwork;        /* Error report work */
#endif

  uint32_t txbuf[POOL_WORDS];   /* Frame being transmitted (d_buf) */
  uint32_t rxbuf[POOL_WORDS];   /* Frame being received */

  /* This holds the information visible to the NuttX network */

  struct net_driver_s dev;      /* Interface understood by the network */

  struct gd32_timeseg_s arbi_timing; /* Timing of the arbitration phase */
#ifdef CONFIG_NET_CAN_CANFD
  struct gd32_timeseg_s data_timing; /* Timing of the data phase */
#endif

#ifdef CONFIG_NET_CAN_RAW_TX_DEADLINE
  struct txmbstats txmb[TXMBCOUNT];
#endif

  uint32_t bus_errors;          /* CAN_ERR1 error flags seen, monotonic */
  uint32_t rx_overruns;         /* Rx mailbox CODE=OVERRUN count, or Rx
                                 * DMA ring full count */

  /* Hardware filters, applied at ifup and when they change */

  struct gd32_filter_s filters[NFILTERS];
  uint8_t nfilters;

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  /* Rx DMA ring.  rxhead counts the frames the DMA has completed, rxtail
   * the frames the reception work has read; slot rxhead % RXDMA_FRAMES is
   * the one being filled when rxarmed is true.
   */

  DMA_HANDLE rxdma;
  uint32_t rxhead;
  uint32_t rxtail;
  bool rxarmed;
  uint32_t rxring[RXDMA_FRAMES][RXDMA_SLOTWORDS]
    aligned_data(RXDMA_SLOTWORDS * 4);
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Bit timing */

static bool gd32_timeseg_try(struct gd32_timeseg_s *timeseg,
                             const struct gd32_seglimits_s *lim,
                             uint32_t presdiv, int32_t sp_tolerance);
static int  gd32_settimings(struct gd32_driver_s *priv,
                            const struct gd32_timeseg_s *arbi,
                            const struct gd32_timeseg_s *data,
                            int32_t sp_tolerance);

/* Helpers */

static uint32_t gd32_mb_addr(struct gd32_driver_s *priv, uint32_t mbi);
static uint32_t gd32_sample_errors(struct gd32_driver_s *priv);
static bool gd32_waitctl0(uint32_t base, uint32_t mask, uint32_t value);
static int  gd32_freeze(struct gd32_driver_s *priv, bool freeze);
static void gd32_setfilters(struct gd32_driver_s *priv);

/* Common TX logic */

static uint32_t gd32_txmb_next(struct gd32_driver_s *priv);
static bool gd32_txringfull(struct gd32_driver_s *priv);
static int  gd32_transmit(struct gd32_driver_s *priv);
static int  gd32_txpoll(struct net_driver_s *dev);

/* Interrupt handling */

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
static void gd32_rxdma_arm(struct gd32_driver_s *priv);
static void gd32_rxdma_callback(DMA_HANDLE handle, uint8_t status,
                                void *arg);
static void gd32_rxfifo_receive(struct gd32_driver_s *priv);
#else
static void gd32_receive(struct gd32_driver_s *priv, uint32_t flags);
#endif
static void gd32_txdone(struct gd32_driver_s *priv);
static void gd32_tx_work(void *arg);
static void gd32_rx_work(void *arg);
static int  gd32_can_interrupt(int irq, void *context, void *arg);
#ifdef CONFIG_NET_CAN_ERRORS
static void gd32_err_work(void *arg);
static int  gd32_err_interrupt(int irq, void *context, void *arg);
#endif

/* Watchdog timer expirations */

#ifdef TX_TIMEOUT_WQ
static void gd32_txtimeout_abort(struct gd32_driver_s *priv);
static void gd32_txtimeout_expiry(wdparm_t arg);
#endif

/* NuttX callback functions */

static int  gd32_ifup(struct net_driver_s *dev);
static int  gd32_ifdown(struct net_driver_s *dev);
static void gd32_txavail_work(void *arg);
static int  gd32_txavail(struct net_driver_s *dev);
#ifdef CONFIG_NETDEV_CAN_IOCTL
static int  gd32_filter_parse(bool ext, const struct can_ioctl_filter_s *req,
                              struct gd32_filter_s *f);
static int  gd32_filter_apply(struct gd32_driver_s *priv);
static int  gd32_filter_add(struct gd32_driver_s *priv, bool ext,
                            const struct can_ioctl_filter_s *req);
static int  gd32_filter_del(struct gd32_driver_s *priv, bool ext,
                            const struct can_ioctl_filter_s *req);
static int  gd32_txflush(struct gd32_driver_s *priv);
static int  gd32_recovery(struct gd32_driver_s *priv);
#endif
#ifdef CONFIG_NETDEV_IOCTL
static int  gd32_ioctl(struct net_driver_s *dev, int cmd,
                       unsigned long arg);
#endif

/* Initialization */

static int  gd32_reset(struct gd32_driver_s *priv);
static int  gd32_initialize(struct gd32_driver_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct gd32_seglimits_s g_nom_limits =
{
  .prop_min  = NOM_PROP_MIN,
  .prop_max  = NOM_PROP_MAX,
  .pbs1_max  = NOM_PBS1_MAX,
  .pbs2_min  = NOM_PBS2_MIN,
  .pbs2_max  = NOM_PBS2_MAX,
  .sjw_max   = NOM_SJW_MAX,
  .numtq_min = NOM_NUMTQ_MIN,
  .numtq_max = NOM_NUMTQ_MAX,
};

#ifdef CONFIG_NET_CAN_CANFD
static const struct gd32_seglimits_s g_data_limits =
{
  .prop_min  = DATA_PROP_MIN,
  .prop_max  = DATA_PROP_MAX,
  .pbs1_max  = DATA_PBS1_MAX,
  .pbs2_min  = DATA_PBS2_MIN,
  .pbs2_max  = DATA_PBS2_MAX,
  .sjw_max   = DATA_SJW_MAX,
  .numtq_min = DATA_NUMTQ_MIN,
  .numtq_max = DATA_NUMTQ_MAX,
};
#endif

#ifdef CONFIG_GD32H7_CAN0
static const struct gd32_can_config_s g_can0_config =
{
  .base         = GD32H7_CAN0_BASE,
  .tx_pin       = GPIO_CAN0_TX,
  .rx_pin       = GPIO_CAN0_RX,
  .rcu_en       = RCU_ADDAPB2EN_CAN0EN,
  .rcu_rst      = RCU_ADDAPB2RST_CAN0RST,
  .clksel_shift = RCU_CFG1_CAN0SEL_SHIFT,
  .clksel_mask  = RCU_CFG1_CAN0SEL_MASK,
  .bitrate      = CONFIG_GD32H7_CAN0_BITRATE,
  .samplep      = CONFIG_GD32H7_CAN0_SAMPLEP,
#ifdef CONFIG_NET_CAN_CANFD
  .data_bitrate = CONFIG_GD32H7_CAN0_DATA_BITRATE,
  .data_samplep = CONFIG_GD32H7_CAN0_DATA_SAMPLEP,
#endif
  .mb_irq       = GD32H7_IRQ_CAN0_MESSAGE,
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  .dmareq       = DMAMUX_REQ_CAN0,
#endif
#ifdef CONFIG_NET_CAN_ERRORS
  .boff_irq     = GD32H7_IRQ_CAN0_BUSOFF,
  .err_irq      = GD32H7_IRQ_CAN0_ERROR,
  .ferr_irq     = GD32H7_IRQ_CAN0_FASTERROR,
  .tec_irq      = GD32H7_IRQ_CAN0_TEC,
  .rec_irq      = GD32H7_IRQ_CAN0_REC,
#endif
};

static struct gd32_driver_s g_can0;
#endif

#ifdef CONFIG_GD32H7_CAN1
static const struct gd32_can_config_s g_can1_config =
{
  .base         = GD32H7_CAN1_BASE,
  .tx_pin       = GPIO_CAN1_TX,
  .rx_pin       = GPIO_CAN1_RX,
  .rcu_en       = RCU_ADDAPB2EN_CAN1EN,
  .rcu_rst      = RCU_ADDAPB2RST_CAN1RST,
  .clksel_shift = RCU_CFG1_CAN1SEL_SHIFT,
  .clksel_mask  = RCU_CFG1_CAN1SEL_MASK,
  .bitrate      = CONFIG_GD32H7_CAN1_BITRATE,
  .samplep      = CONFIG_GD32H7_CAN1_SAMPLEP,
#ifdef CONFIG_NET_CAN_CANFD
  .data_bitrate = CONFIG_GD32H7_CAN1_DATA_BITRATE,
  .data_samplep = CONFIG_GD32H7_CAN1_DATA_SAMPLEP,
#endif
  .mb_irq       = GD32H7_IRQ_CAN1_MESSAGE,
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  .dmareq       = DMAMUX_REQ_CAN1,
#endif
#ifdef CONFIG_NET_CAN_ERRORS
  .boff_irq     = GD32H7_IRQ_CAN1_BUSOFF,
  .err_irq      = GD32H7_IRQ_CAN1_ERROR,
  .ferr_irq     = GD32H7_IRQ_CAN1_FASTERROR,
  .tec_irq      = GD32H7_IRQ_CAN1_TEC,
  .rec_irq      = GD32H7_IRQ_CAN1_REC,
#endif
};

static struct gd32_driver_s g_can1;
#endif

#ifdef CONFIG_GD32H7_CAN2
static const struct gd32_can_config_s g_can2_config =
{
  .base         = GD32H7_CAN2_BASE,
  .tx_pin       = GPIO_CAN2_TX,
  .rx_pin       = GPIO_CAN2_RX,
  .rcu_en       = RCU_ADDAPB2EN_CAN2EN,
  .rcu_rst      = RCU_ADDAPB2RST_CAN2RST,
  .clksel_shift = RCU_CFG1_CAN2SEL_SHIFT,
  .clksel_mask  = RCU_CFG1_CAN2SEL_MASK,
  .bitrate      = CONFIG_GD32H7_CAN2_BITRATE,
  .samplep      = CONFIG_GD32H7_CAN2_SAMPLEP,
#ifdef CONFIG_NET_CAN_CANFD
  .data_bitrate = CONFIG_GD32H7_CAN2_DATA_BITRATE,
  .data_samplep = CONFIG_GD32H7_CAN2_DATA_SAMPLEP,
#endif
  .mb_irq       = GD32H7_IRQ_CAN2_MESSAGE,
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  .dmareq       = DMAMUX_REQ_CAN2,
#endif
#ifdef CONFIG_NET_CAN_ERRORS
  .boff_irq     = GD32H7_IRQ_CAN2_BUSOFF,
  .err_irq      = GD32H7_IRQ_CAN2_ERROR,
  .ferr_irq     = GD32H7_IRQ_CAN2_FASTERROR,
  .tec_irq      = GD32H7_IRQ_CAN2_TEC,
  .rec_irq      = GD32H7_IRQ_CAN2_REC,
#endif
};

static struct gd32_driver_s g_can2;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_timeseg_try
 *
 * Description:
 *   Compute the time segments of a bit rate and sample point for one
 *   prescaler value.
 *
 * Input Parameters:
 *   timeseg      - Bit rate and sample point in, time segments out.  It is
 *                  only written on success; samplep then holds the sample
 *                  point reached.
 *   lim          - Field ranges of the bit timing register
 *   presdiv      - Prescaler to try, 1 .. 1024
 *   sp_tolerance - Allowed difference in sample point, percent
 *
 * Returned Value:
 *   true on success, false if the prescaler does not fit.
 *
 ****************************************************************************/

static bool gd32_timeseg_try(struct gd32_timeseg_s *timeseg,
                             const struct gd32_seglimits_s *lim,
                             uint32_t presdiv, int32_t sp_tolerance)
{
  uint32_t numtq;
  int32_t tseg1;
  int32_t tseg2;
  int32_t pseg1;
  int32_t prop;
  int32_t sample;

  if (timeseg->bitrate == 0)
    {
      return false;
    }

  /* The bit has to be a whole number of time quanta */

  numtq = CAN_CLK_FREQ / (presdiv * timeseg->bitrate);
  if (numtq < lim->numtq_min || numtq > lim->numtq_max ||
      numtq * presdiv * timeseg->bitrate != CAN_CLK_FREQ)
    {
      return false;
    }

  /* tseg1 = PTS + PBS1, the quanta before the sample point without the
   * synchronization segment; tseg2 = PBS2.
   */

  tseg1 = ((int32_t)numtq * timeseg->samplep + 50) / 100 - 1;
  tseg2 = (int32_t)numtq - 1 - tseg1;

  if (tseg2 < lim->pbs2_min)
    {
      tseg2 = lim->pbs2_min;
    }
  else if (tseg2 > lim->pbs2_max)
    {
      tseg2 = lim->pbs2_max;
    }

  tseg1 = (int32_t)numtq - 1 - tseg2;

  /* Phase buffer segment 1 as long as segment 2 when possible, the rest
   * in the propagation segment.
   */

  pseg1 = tseg2 < lim->pbs1_max ? tseg2 : lim->pbs1_max;
  prop  = tseg1 - pseg1;

  if (prop < lim->prop_min)
    {
      prop  = lim->prop_min;
      pseg1 = tseg1 - prop;
    }
  else if (prop > lim->prop_max)
    {
      prop  = lim->prop_max;
      pseg1 = tseg1 - prop;
    }

  if (pseg1 < 1 || pseg1 > lim->pbs1_max)
    {
      return false;
    }

  sample = ((1 + tseg1) * 100) / (int32_t)numtq;
  if (abs(sample - timeseg->samplep) > sp_tolerance)
    {
      return false;
    }

  timeseg->presdiv = presdiv;
  timeseg->propseg = prop;
  timeseg->pseg1   = pseg1;
  timeseg->pseg2   = tseg2;
  timeseg->sjw     = pseg1 < tseg2 ? pseg1 : tseg2;
  if (timeseg->sjw > lim->sjw_max)
    {
      timeseg->sjw = lim->sjw_max;
    }

  timeseg->samplep = sample;
  return true;
}

/****************************************************************************
 * Name: gd32_bitratetotimeseg
 *
 * Description:
 *   Convert a bit rate and sample point to time segments, with the
 *   smallest prescaler (the most time quanta) that fits.
 *
 * Returned Value:
 *   true on success, false on failure.
 *
 ****************************************************************************/

static bool gd32_bitratetotimeseg(struct gd32_timeseg_s *timeseg,
                                  const struct gd32_seglimits_s *lim,
                                  int32_t sp_tolerance)
{
  uint32_t presdiv;

  for (presdiv = 1; presdiv <= PRESDIV_MAX; presdiv++)
    {
      if (gd32_timeseg_try(timeseg, lim, presdiv, sp_tolerance))
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: gd32_settimings
 *
 * Description:
 *   Compute the bit timing of both phases and store it in the driver
 *   state.  In CAN FD mode the two phases get the same prescaler when one
 *   fits both, as the user manual recommends the same time quantum for the
 *   whole frame.
 *
 * Input Parameters:
 *   priv         - Reference to the driver state structure
 *   arbi         - Nominal bit rate and sample point
 *   data         - Data bit rate and sample point (CAN FD only)
 *   sp_tolerance - Allowed difference in sample point, percent
 *
 * Returned Value:
 *   OK on success; -EINVAL if no timing fits.
 *
 ****************************************************************************/

static int gd32_settimings(struct gd32_driver_s *priv,
                           const struct gd32_timeseg_s *arbi,
                           const struct gd32_timeseg_s *data,
                           int32_t sp_tolerance)
{
  struct gd32_timeseg_s arbi_timing = *arbi;
#ifdef CONFIG_NET_CAN_CANFD
  struct gd32_timeseg_s data_timing = *data;
  uint32_t presdiv;

  /* First look for a prescaler that suits both phases */

  for (presdiv = 1; presdiv <= PRESDIV_MAX; presdiv++)
    {
      arbi_timing = *arbi;
      data_timing = *data;

      if (gd32_timeseg_try(&arbi_timing, &g_nom_limits, presdiv,
                           sp_tolerance) &&
          gd32_timeseg_try(&data_timing, &g_data_limits, presdiv,
                           sp_tolerance))
        {
          priv->arbi_timing = arbi_timing;
          priv->data_timing = data_timing;
          return OK;
        }
    }

  /* Then compute each phase on its own */

  arbi_timing = *arbi;
  data_timing = *data;

  if (!gd32_bitratetotimeseg(&arbi_timing, &g_nom_limits, sp_tolerance) ||
      !gd32_bitratetotimeseg(&data_timing, &g_data_limits, sp_tolerance))
    {
      return -EINVAL;
    }

  priv->data_timing = data_timing;
#else
  UNUSED(data);

  if (!gd32_bitratetotimeseg(&arbi_timing, &g_nom_limits, sp_tolerance))
    {
      return -EINVAL;
    }
#endif

  priv->arbi_timing = arbi_timing;
  return OK;
}

/****************************************************************************
 * Name: gd32_mb_addr
 *
 * Description:
 *   Return the address of the descriptor of mailbox mbi.
 *
 ****************************************************************************/

static uint32_t gd32_mb_addr(struct gd32_driver_s *priv, uint32_t mbi)
{
  return GD32H7_CAN_MB(priv->base) + mbi * MB_SIZE;
}

/****************************************************************************
 * Name: gd32_sample_errors
 *
 * Description:
 *   Read CAN_ERR1, clearing its error flags, and add the number of set
 *   flags to the bus error count.  Sampling them at every driver entry
 *   gives an error count without the error interrupt, which fires once
 *   per error frame and storms at bus rate on a dead bus.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   The CAN_ERR1 value that was read.
 *
 ****************************************************************************/

static uint32_t gd32_sample_errors(struct gd32_driver_s *priv)
{
  irqstate_t flags;
  uint32_t err1;
  uint32_t errs;

  flags = spin_lock_irqsave(&priv->lock);

  err1 = getreg32(GD32H7_CAN_ERR1(priv->base));

  for (errs = err1 & ERR1_ERRFLAGS; errs != 0; errs &= errs - 1)
    {
      priv->bus_errors++;
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  return err1;
}

/****************************************************************************
 * Name: gd32_waitctl0
 *
 * Description:
 *   Wait until the bits of CAN_CTL0 selected by mask have the given value.
 *
 * Returned Value:
 *   true if they do before the timeout, false otherwise.
 *
 ****************************************************************************/

static bool gd32_waitctl0(uint32_t base, uint32_t mask, uint32_t value)
{
  uint32_t i;

  for (i = 0; i < MODE_TIMEOUT; i++)
    {
      if ((getreg32(GD32H7_CAN_CTL0(base)) & mask) == value)
        {
          return true;
        }

      up_udelay(10);
    }

  return false;
}

/****************************************************************************
 * Name: gd32_freeze
 *
 * Description:
 *   Enter or leave Inactive mode on a running controller, to change the
 *   registers that are written in that mode only.  The pending Tx frames
 *   wait in their mailboxes.
 *
 * Returned Value:
 *   OK on success; -ETIMEDOUT if the controller does not respond.
 *
 ****************************************************************************/

static int gd32_freeze(struct gd32_driver_s *priv, bool freeze)
{
  uint32_t base = priv->base;

  if (freeze)
    {
      modifyreg32(GD32H7_CAN_CTL0(base), 0, CAN_CTL0_INAMOD | CAN_CTL0_HALT);
      return gd32_waitctl0(base, CAN_CTL0_INAS, CAN_CTL0_INAS) ?
             OK : -ETIMEDOUT;
    }

  modifyreg32(GD32H7_CAN_CTL0(base), CAN_CTL0_INAMOD | CAN_CTL0_HALT, 0);
  return gd32_waitctl0(base, CAN_CTL0_INAS, 0) ? OK : -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_setfilters
 *
 * Description:
 *   Program the hardware filters into the Rx mailboxes (identifier and
 *   private filter of each one, the filters sharing the mailboxes in turn)
 *   or into the Rx FIFO ID filter table (format A, one element per filter,
 *   the filters repeated over the 8 elements).  Without a filter every
 *   frame is received.  IDE is always checked when a filter is set; RTR
 *   never is.  The controller must be in Inactive mode; the frames still
 *   unread in the Rx mailboxes are dropped.
 *
 * Input Parameters:
 *   priv - Reference to the driver state structure
 *
 ****************************************************************************/

static void gd32_setfilters(struct gd32_driver_s *priv)
{
  const struct gd32_filter_s *f;
  uint32_t base = priv->base;
  uint32_t id;
  uint32_t mask;
  uint32_t i;
#ifndef CONFIG_GD32H7_CAN_RXFIFO_DMA
  uint32_t mb;
#endif

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  for (i = 0; i < RXFIFO_NFILTERS; i++)
#else
  for (i = 0; i < RXMBCOUNT; i++)
#endif
    {
      id   = 0;
      mask = 0;

      if (priv->nfilters > 0)
        {
          f = &priv->filters[i % priv->nfilters];
          if (f->ext)
            {
              id   = FILTER_IDE | (f->id & MASKEXTID);
              mask = FILTER_IDE | (f->mask & MASKEXTID);
            }
          else
            {
              id   = (f->id & MASKSTDID) << CAN_MDES1_ID_STD_SHIFT;
              mask = FILTER_IDE |
                     ((f->mask & MASKSTDID) << CAN_MDES1_ID_STD_SHIFT);
            }
        }

      putreg32(mask, GD32H7_CAN_RFIFOMPF(base, i));

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
      putreg32(id, GD32H7_CAN_MB(base) + RXFIFO_FILTER_OFFSET + 4 * i);
#else
      /* The identifier in MDES1, IDE in MDES0 */

      mb = gd32_mb_addr(priv, i);
      putreg32(CAN_MDES0_CODE(CAN_MB_RX_INACTIVE), mb);
      putreg32(id & ~(FILTER_RTR | FILTER_IDE), mb + 4);
      putreg32(CAN_MDES0_CODE(CAN_MB_RX_EMPTY) |
               ((id & FILTER_IDE) ? CAN_MDES0_IDE : 0), mb);
#endif
    }

  /* Clear the flags of the Rx mailboxes emptied above */

  putreg32(IFLAG_RX, GD32H7_CAN_STAT(base));
}

/****************************************************************************
 * Function: gd32_txmb_next
 *
 * Description:
 *   Pick the mailbox to load the next frame into.
 *
 *   Every frame of a multi-frame transport transfer carries the same CAN
 *   ID, and the controller breaks an arbitration tie between mailboxes
 *   holding equal IDs by taking the lowest mailbox number.  Handing out the
 *   lowest *free* mailbox therefore lets a frame loaded into a just-drained
 *   low mailbox win arbitration against older frames still pending in
 *   higher ones, and the receiver sees the transfer out of order.
 *
 *   Only ever hand out a mailbox above every pending one, and wrap back to
 *   the bottom once the ring has drained.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   The mailbox index to use, or TOTALMBCOUNT if none is available.
 *
 ****************************************************************************/

static uint32_t gd32_txmb_next(struct gd32_driver_s *priv)
{
  uint32_t mbi  = TXMBFIRST;
  uint32_t next = TXMBFIRST;

  while (mbi < TOTALMBCOUNT)
    {
      uint32_t cs = getreg32(gd32_mb_addr(priv, mbi));

      if ((cs & CAN_MDES0_CODE_MASK) == CAN_MDES0_CODE(CAN_MB_TX_DATA))
        {
          next = mbi + 1;
        }

      mbi++;
    }

  return next;
}

/****************************************************************************
 * Function: gd32_txringfull
 *
 * Description:
 *   Check if all of the TX mailboxes are in use.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   true if the TX ring is full; false if a mailbox is free.
 *
 ****************************************************************************/

static bool gd32_txringfull(struct gd32_driver_s *priv)
{
  return gd32_txmb_next(priv) >= TOTALMBCOUNT;
}

/****************************************************************************
 * Function: gd32_transmit
 *
 * Description:
 *   Start hardware transmission.  Called from gd32_txpoll() with the
 *   device locked.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_transmit(struct gd32_driver_s *priv)
{
  uint32_t mbi;
  uint32_t mb;
  uint32_t mb_bit;
  uint32_t cs;
  uint32_t id;
  uint32_t i;
#ifdef CONFIG_NET_CAN_RAW_TX_DEADLINE
  struct timespec ts;
  int64_t remaining;
  clock_t timeout;
  long usec;
  uint32_t txmb;
#endif

  mbi = gd32_txmb_next(priv);

  if (mbi >= TOTALMBCOUNT)
    {
      nwarn("No TX MB available mbi %" PRIu32 "\n", mbi);
      NETDEV_TXERRORS(&priv->dev);
      return 0;       /* No transmission for you! */
    }

  /* Clear the flag of the mailbox: until it is cleared after a
   * transmission, MDES0 cannot be written.
   */

  mb_bit = CAN_STAT_MS(mbi);
  putreg32(mb_bit, GD32H7_CAN_STAT(priv->base));

#ifdef CONFIG_NET_CAN_RAW_TX_DEADLINE
  txmb = mbi - TXMBFIRST;

  clock_systime_timespec(&ts);

  if (priv->dev.d_sndlen > priv->dev.d_len)
    {
      struct timeval *tv =
             (struct timeval *)(priv->dev.d_buf + priv->dev.d_len);

      remaining = (int64_t)(tv->tv_sec - ts.tv_sec) * USEC_PER_SEC +
                  tv->tv_usec - ts.tv_nsec / NSEC_PER_USEC;
      if (remaining < 0)
        {
          return 0;       /* No transmission for you! */
        }

      /* Only now that the frame is going out, so a deadline is never left
       * behind on a mailbox holding nothing.
       */

      priv->txmb[txmb].deadline = *tv;
    }
  else if (CONFIG_NET_CAN_RAW_DEFAULT_TX_DEADLINE > 0)
    {
      /* Default TX deadline defined in NET_CAN_RAW_DEFAULT_TX_DEADLINE */

      remaining = CONFIG_NET_CAN_RAW_DEFAULT_TX_DEADLINE;
      usec      = ts.tv_nsec / NSEC_PER_USEC + remaining % USEC_PER_SEC;

      priv->txmb[txmb].deadline.tv_sec  = ts.tv_sec +
                                          remaining / USEC_PER_SEC +
                                          usec / USEC_PER_SEC;
      priv->txmb[txmb].deadline.tv_usec = usec % USEC_PER_SEC;
    }
  else
    {
      priv->txmb[txmb].deadline.tv_sec  = 0;
      priv->txmb[txmb].deadline.tv_usec = 0;
      remaining = -1;
    }

  /* Watchdog delay: the time left rounded up to whole ticks, plus one
   * tick, so the watchdog never fires before the deadline has passed.
   * Rounded down, a deadline under one tick (the 500 us default with a
   * 10 ms tick) gave no watchdog at all and the frame was never aborted.
   */

  timeout = remaining < 0 ? -1 :
            (clock_t)((remaining + USEC_PER_TICK - 1) / USEC_PER_TICK) + 1;
#endif

  mb = gd32_mb_addr(priv, mbi);

  /* The mailbox is free (INACTIVE or ABORT): keep it out of the
   * arbitration while it is written.
   */

  putreg32(CAN_MDES0_CODE(CAN_MB_TX_INACTIVE), mb);

  cs = CAN_MDES0_CODE(CAN_MB_TX_DATA);

  if (priv->dev.d_len == sizeof(struct can_frame))
    {
      struct can_frame *frame = (struct can_frame *)priv->dev.d_buf;
      uint8_t dlc = frame->can_dlc;

      if (dlc > CAN_MAX_DLEN)
        {
          dlc = CAN_MAX_DLEN;
        }

      if (frame->can_id & FLAGEFF)
        {
          cs |= CAN_MDES0_IDE | CAN_MDES0_SRR;
          id  = frame->can_id & MASKEXTID;
        }
      else
        {
          id  = (frame->can_id & MASKSTDID) << CAN_MDES1_ID_STD_SHIFT;
        }

      if (frame->can_id & FLAGRTR)
        {
          cs |= CAN_MDES0_RTR;
        }

      cs |= CAN_MDES0_DLC(dlc);

      putreg32(id, mb + 4);
      putreg32(__builtin_bswap32(*(uint32_t *)&frame->data[0]),
               mb + CAN_MDES_DATA_OFFSET);
      putreg32(__builtin_bswap32(*(uint32_t *)&frame->data[4]),
               mb + CAN_MDES_DATA_OFFSET + 4);
    }
#ifdef CONFIG_NET_CAN_CANFD
  else /* CAN FD frame */
    {
      struct canfd_frame *frame = (struct canfd_frame *)priv->dev.d_buf;
      uint8_t len = frame->len;
      uint8_t dlc;
      uint8_t nbytes;

      if (len > CANFD_MAX_DLEN)
        {
          len = CANFD_MAX_DLEN;
        }

      /* The DLC may round the length up: pad with zeros up to it */

      dlc    = g_len_to_can_dlc[len];
      nbytes = g_can_dlc_to_len[dlc];
      if (nbytes > len)
        {
          memset(&frame->data[len], 0, nbytes - len);
        }

      cs |= CAN_MDES0_FDF;  /* CAN FD frame, never a remote frame */

      if (frame->can_id & FLAGEFF)
        {
          cs |= CAN_MDES0_IDE | CAN_MDES0_SRR;
          id  = frame->can_id & MASKEXTID;
        }
      else
        {
          id  = (frame->can_id & MASKSTDID) << CAN_MDES1_ID_STD_SHIFT;
        }

      if (frame->flags & CANFD_BRS)
        {
          cs |= CAN_MDES0_BRS;
        }

      cs |= CAN_MDES0_DLC(dlc);

      putreg32(id, mb + 4);
      for (i = 0; i < (nbytes + 3u) / 4; i++)
        {
          putreg32(__builtin_bswap32(*(uint32_t *)&frame->data[4 * i]),
                   mb + CAN_MDES_DATA_OFFSET + 4 * i);
        }
    }
#endif

  UNUSED(i);

  putreg32(cs, mb); /* Go. */

  modifyreg32(GD32H7_CAN_INTEN(priv->base), 0, mb_bit);

  /* Increment statistics */

  NETDEV_TXPACKETS(&priv->dev);

#ifdef TX_TIMEOUT_WQ
  /* Setup the TX timeout watchdog (perhaps restarting the timer) */

  if (timeout > 0)
    {
      wd_start(&priv->txtimeout[txmb], timeout,
               gd32_txtimeout_expiry, (wdparm_t)priv);
    }
#endif

  return OK;
}

/****************************************************************************
 * Function: gd32_txpoll
 *
 * Description:
 *   The transmitter is available, check if the network has any outgoing
 *   packets ready to send.  This is a callback from devif_poll().
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 * Assumptions:
 *   The device is locked (netdev_lock()).
 *
 ****************************************************************************/

static int gd32_txpoll(struct net_driver_s *dev)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)dev->d_private;

  /* If the polling resulted in data that should be sent out on the
   * network, the field d_len is set to a value > 0.
   */

  if (priv->dev.d_len > 0)
    {
      gd32_txdone(priv);

      /* Send the packet */

      gd32_transmit(priv);

      /* Check if there is room in the device to hold another packet.  If
       * not, return a non-zero value to terminate the poll.
       */

      if (gd32_txringfull(priv))
        {
          return -EBUSY;
        }
    }

  /* If zero is returned, the polling will continue until all connections
   * have been examined.
   */

  return 0;
}

#ifndef CONFIG_GD32H7_CAN_RXFIFO_DMA

/****************************************************************************
 * Function: gd32_receive
 *
 * Description:
 *   Read the frames of the Rx mailboxes whose flags are set, oldest first,
 *   and pass them to the network.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *   flags - CAN_STAT Rx mailbox flags
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The device is locked (netdev_lock()).
 *
 ****************************************************************************/

static void gd32_receive(struct gd32_driver_s *priv, uint32_t flags)
{
  uint32_t mbi;
  uint32_t mbj;
  uint32_t mb;
  uint32_t cs;
  uint32_t id;
  uint32_t f;
  uint32_t i;
  uint16_t t;

  while ((f = flags) != 0)
    {
      /* Find the oldest frame among the flagged mailboxes */

      mbj = mbi = __builtin_ctz(f);
      t   = getreg32(gd32_mb_addr(priv, mbi)) & CAN_MDES0_TIMESTAMP_MASK;

      while ((f &= ~(1u << mbj)) != 0)
        {
          uint16_t t_next;

          mbj    = __builtin_ctz(f);
          t_next = getreg32(gd32_mb_addr(priv, mbj)) &
                   CAN_MDES0_TIMESTAMP_MASK;

          if ((int16_t)(t - t_next) > 0)
            {
              t   = t_next;
              mbi = mbj;
            }
        }

      /* Reading MDES0 locks the mailbox against a new frame.  Wait for the
       * end of a shift-in still updating it (CODE bit 0).
       */

      mb = gd32_mb_addr(priv, mbi);
      for (i = 0; i < RXBUSY_POLLS; i++)
        {
          cs = getreg32(mb);
          if ((cs & CAN_MDES0_CODE(CAN_MB_RX_BUSY)) == 0)
            {
              break;
            }
        }

      if ((cs & CAN_MDES0_CODE_MASK) == CAN_MDES0_CODE(CAN_MB_RX_OVERRUN))
        {
          priv->rx_overruns++;
        }

      id = getreg32(mb + 4);

      /* Read the frame contents */

#ifdef CONFIG_NET_CAN_CANFD
      if (cs & CAN_MDES0_FDF)
        {
          /* CAN FD frame */

          struct canfd_frame *frame = (struct canfd_frame *)priv->rxbuf;

          if (cs & CAN_MDES0_IDE)
            {
              frame->can_id = (id & MASKEXTID) | FLAGEFF;
            }
          else
            {
              frame->can_id = (id & CAN_MDES1_ID_STD_MASK) >>
                              CAN_MDES1_ID_STD_SHIFT;
            }

          frame->len   = g_can_dlc_to_len[(cs & CAN_MDES0_DLC_MASK) >>
                                          CAN_MDES0_DLC_SHIFT];
          frame->flags = ((cs & CAN_MDES0_BRS) ? CANFD_BRS : 0) |
                         ((cs & CAN_MDES0_ESI) ? CANFD_ESI : 0);

          for (i = 0; i < (frame->len + 3u) / 4; i++)
            {
              *(uint32_t *)&frame->data[4 * i] =
                __builtin_bswap32(getreg32(mb + CAN_MDES_DATA_OFFSET +
                                           4 * i));
            }

          priv->dev.d_len = sizeof(struct canfd_frame);
        }
      else
#endif
        {
          /* Classical frame */

          struct can_frame *frame = (struct can_frame *)priv->rxbuf;
          uint8_t dlc;

          if (cs & CAN_MDES0_IDE)
            {
              frame->can_id = (id & MASKEXTID) | FLAGEFF;
            }
          else
            {
              frame->can_id = (id & CAN_MDES1_ID_STD_MASK) >>
                              CAN_MDES1_ID_STD_SHIFT;
            }

          if (cs & CAN_MDES0_RTR)
            {
              frame->can_id |= FLAGRTR;
            }

          dlc = (cs & CAN_MDES0_DLC_MASK) >> CAN_MDES0_DLC_SHIFT;
          frame->can_dlc = dlc > CAN_MAX_DLEN ? CAN_MAX_DLEN : dlc;

          *(uint32_t *)&frame->data[0] =
            __builtin_bswap32(getreg32(mb + CAN_MDES_DATA_OFFSET));
          *(uint32_t *)&frame->data[4] =
            __builtin_bswap32(getreg32(mb + CAN_MDES_DATA_OFFSET + 4));

          priv->dev.d_len = sizeof(struct can_frame);
        }

      /* Clear the mailbox flag, then read CAN_TIMER to unlock the mailbox
       * (user manual, Rx mailbox service).
       */

      putreg32(CAN_STAT_MS(mbi), GD32H7_CAN_STAT(priv->base));
      getreg32(GD32H7_CAN_TIMER(priv->base));

      /* Send to socket interface */

      priv->dev.d_buf = (uint8_t *)priv->rxbuf;

      NETDEV_RXPACKETS(&priv->dev);

      can_input(&priv->dev);

      /* Point the packet buffer back to the Tx buffer that will be used
       * during the next write.
       */

      priv->dev.d_buf = (uint8_t *)priv->txbuf;

      flags &= ~(1u << mbi);

      /* Reread interrupt flags and process them in this loop */

      if (flags == 0)
        {
          flags  = getreg32(GD32H7_CAN_STAT(priv->base));
          flags &= IFLAG_RX;
        }
    }
}

#else /* CONFIG_GD32H7_CAN_RXFIFO_DMA */

/****************************************************************************
 * Function: gd32_rxdma_arm
 *
 * Description:
 *   Start the DMA transfer of the next received frame (FDES0 .. FDES3)
 *   into the ring slot rxhead.  In DMA mode the controller hands out the
 *   four words of the frame in turn on successive reads and pops the frame
 *   with the fourth one; the offset of a read adds to that position, so
 *   all four reads must be of FDES0: the peripheral address is fixed.  The
 *   transfer is single data, one word per request: the request stays on
 *   until the frame is read.  Each frame is a transfer of its own, re-armed
 *   from the DMA interrupt; the FIFO keeps up to 6 frames meanwhile.
 *
 * Input Parameters:
 *   priv - Reference to the driver state structure
 *
 * Assumptions:
 *   The slot is free (rxhead - rxtail < RXDMA_FRAMES); called with the
 *   driver lock held or from the DMA interrupt.
 *
 ****************************************************************************/

static void gd32_rxdma_arm(struct gd32_driver_s *priv)
{
  struct gd32_dma_config_s cfg;

  cfg.paddr = GD32H7_CAN_MB(priv->base);
  cfg.maddr = (uint32_t)(uintptr_t)
              priv->rxring[priv->rxhead % RXDMA_FRAMES];
  cfg.ndata = 4;
  cfg.ctl   = DMA_CHCTL_TM_P2M | DMA_CHCTL_MNAGA |
              DMA_CHCTL_PWIDTH_32BIT | DMA_CHCTL_MWIDTH_32BIT |
              DMA_CHCTL_PRIO_HIGH;
  cfg.fctl  = 0;

  if (gd32_dma_setup(priv->rxdma, &cfg) < 0)
    {
      priv->rxarmed = false;
      return;
    }

  priv->rxarmed = true;
  gd32_dma_start(priv->rxdma, gd32_rxdma_callback, priv, false);
}

/****************************************************************************
 * Function: gd32_rxdma_callback
 *
 * Description:
 *   End of the DMA transfer of one frame: count it, move the DMA to the
 *   next slot if the ring has room and hand the frames to the reception
 *   work.
 *
 ****************************************************************************/

static void gd32_rxdma_callback(DMA_HANDLE handle, uint8_t status,
                                void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->lock);

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      /* The slot holds nothing valid: transfer the frame again */

      NETDEV_RXERRORS(&priv->dev);
      gd32_rxdma_arm(priv);
    }
  else if ((status & DMA_STATUS_FULL) != 0)
    {
      priv->rxhead++;
      if (priv->rxhead - priv->rxtail < RXDMA_FRAMES)
        {
          gd32_rxdma_arm(priv);
        }
      else
        {
          /* Ring full: the frames wait in the Rx FIFO until the work
           * frees a slot.
           */

          priv->rxarmed = false;
          priv->rx_overruns++;
        }
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  if (work_available(&priv->rcvwork))
    {
      work_queue(CANRCVWORK, &priv->rcvwork, gd32_rx_work, priv, 0);
    }
}

/****************************************************************************
 * Function: gd32_rxfifo_receive
 *
 * Description:
 *   Pass the frames that the DMA has stored in the ring to the network, in
 *   arrival order, and restart the DMA if the ring was full.
 *
 * Input Parameters:
 *   priv - Reference to the driver state structure
 *
 * Assumptions:
 *   The device is locked (netdev_lock()).
 *
 ****************************************************************************/

static void gd32_rxfifo_receive(struct gd32_driver_s *priv)
{
  struct can_frame *frame = (struct can_frame *)priv->rxbuf;
  irqstate_t flags;
  uint32_t *slot;
  uint32_t cs;
  uint32_t id;
  uint8_t dlc;

  while (priv->rxtail != priv->rxhead)
    {
      slot = priv->rxring[priv->rxtail % RXDMA_FRAMES];
      up_invalidate_dcache((uintptr_t)slot,
                           (uintptr_t)slot + RXDMA_SLOTWORDS * 4);

      /* FDES0 has the layout of MDES0 without CODE; FDES1 of MDES1 */

      cs = slot[0];
      id = slot[1];

      if (cs & CAN_MDES0_IDE)
        {
          frame->can_id = (id & MASKEXTID) | FLAGEFF;
        }
      else
        {
          frame->can_id = (id & CAN_MDES1_ID_STD_MASK) >>
                          CAN_MDES1_ID_STD_SHIFT;
        }

      if (cs & CAN_MDES0_RTR)
        {
          frame->can_id |= FLAGRTR;
        }

      dlc = (cs & CAN_MDES0_DLC_MASK) >> CAN_MDES0_DLC_SHIFT;
      frame->can_dlc = dlc > CAN_MAX_DLEN ? CAN_MAX_DLEN : dlc;

      *(uint32_t *)&frame->data[0] = __builtin_bswap32(slot[2]);
      *(uint32_t *)&frame->data[4] = __builtin_bswap32(slot[3]);

      /* Give the slot back, and the DMA too if it stopped on a full
       * ring.
       */

      flags = spin_lock_irqsave(&priv->lock);
      priv->rxtail++;
      if (!priv->rxarmed && priv->bifup)
        {
          gd32_rxdma_arm(priv);
        }

      spin_unlock_irqrestore(&priv->lock, flags);

      priv->dev.d_len = sizeof(struct can_frame);
      priv->dev.d_buf = (uint8_t *)priv->rxbuf;

      NETDEV_RXPACKETS(&priv->dev);

      can_input(&priv->dev);

      priv->dev.d_buf = (uint8_t *)priv->txbuf;
    }
}

#endif /* CONFIG_GD32H7_CAN_RXFIFO_DMA */

/****************************************************************************
 * Function: gd32_txdone
 *
 * Description:
 *   Retire the Tx mailboxes whose flags are set: transmitted or aborted.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

static void gd32_txdone(struct gd32_driver_s *priv)
{
  uint32_t flags;
  uint32_t mbi;
  uint32_t mb_bit;
  uint32_t mb;
  uint32_t cs;

  flags  = getreg32(GD32H7_CAN_STAT(priv->base));
  flags &= IFLAG_TX;

  for (mbi = TXMBFIRST; mbi < TOTALMBCOUNT; mbi++)
    {
      mb_bit = CAN_STAT_MS(mbi);
      if ((flags & mb_bit) == 0)
        {
          continue;
        }

      mb = gd32_mb_addr(priv, mbi);
      cs = getreg32(mb);

      /* Clearing the flag gives back the write access to MDES0 */

      putreg32(mb_bit, GD32H7_CAN_STAT(priv->base));

      if ((cs & CAN_MDES0_CODE_MASK) != CAN_MDES0_CODE(CAN_MB_TX_ABORT))
        {
          NETDEV_TXDONE(&priv->dev);
        }

#ifdef TX_TIMEOUT_WQ
      /* The frame is out (or aborted): cancel its watchdog and retire its
       * deadline.  Left behind, the deadline sits in the past forever and
       * the next expiry of another mailbox's watchdog would abort whatever
       * frame has since been loaded here.
       */

      wd_cancel(&priv->txtimeout[mbi - TXMBFIRST]);

      priv->txmb[mbi - TXMBFIRST].deadline.tv_sec  = 0;
      priv->txmb[mbi - TXMBFIRST].deadline.tv_usec = 0;
#endif

      putreg32(CAN_MDES0_CODE(CAN_MB_TX_INACTIVE), mb);
    }
}

/****************************************************************************
 * Function: gd32_tx_work
 *
 * Description:
 *   Process TX completions and deadline aborts on the worker thread, then
 *   poll for more data.  TX-complete IRQs and the deadline watchdog both
 *   queue this function on the same work_s, so neither can cancel the
 *   other.
 *
 * Input Parameters:
 *   arg  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_tx_work(void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;

  gd32_sample_errors(priv);

  netdev_lock(&priv->dev);

  gd32_txdone(priv);

#ifdef TX_TIMEOUT_WQ
  gd32_txtimeout_abort(priv);
#endif

  /* The TX IRQ masked every TX mailbox to stop the interrupt storm.
   * Restore the mask so abort completions and later transmits can
   * interrupt.  gd32_txdone() already cleared the completion flags.
   */

  if (priv->bifup)
    {
      modifyreg32(GD32H7_CAN_INTEN(priv->base), 0, IFLAG_TX);

      /* Poll only if a frame can be loaded.  The mailboxes are used in
       * order, so the ring is still full while the last one is pending,
       * and a frame taken from the network then would be lost.
       */

      if (!gd32_txringfull(priv))
        {
          devif_poll(&priv->dev, gd32_txpoll);
        }
    }

  netdev_unlock(&priv->dev);
}

/****************************************************************************
 * Function: gd32_rx_work
 *
 * Description:
 *   Process the received frames on the worker thread.
 *
 * Input Parameters:
 *   arg  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_rx_work(void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;
  uint32_t flags;

  gd32_sample_errors(priv);

  netdev_lock(&priv->dev);

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  UNUSED(flags);
  gd32_rxfifo_receive(priv);
#else
  flags  = getreg32(GD32H7_CAN_STAT(priv->base));
  flags &= IFLAG_RX;

  gd32_receive(priv, flags);

  /* Unmask the Rx mailboxes again */

  if (priv->bifup)
    {
      modifyreg32(GD32H7_CAN_INTEN(priv->base), 0, IFLAG_RX);
    }
#endif

  netdev_unlock(&priv->dev);
}

/****************************************************************************
 * Function: gd32_can_interrupt
 *
 * Description:
 *   Mailbox interrupt (CANx message buffer): defer the Rx and Tx mailbox
 *   events to the work queues.
 *
 * Input Parameters:
 *   irq     - Number of the IRQ that generated the interrupt
 *   context - Interrupt register state save info (architecture-specific)
 *   arg     - Reference to the driver state structure
 *
 * Returned Value:
 *   OK on success
 *
 ****************************************************************************/

static int gd32_can_interrupt(int irq, void *context, void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;
  uint32_t flags;

  flags = getreg32(GD32H7_CAN_STAT(priv->base));

#ifndef CONFIG_GD32H7_CAN_RXFIFO_DMA
  if (flags & IFLAG_RX)
    {
      modifyreg32(GD32H7_CAN_INTEN(priv->base), IFLAG_RX, 0);
      work_queue(CANRCVWORK, &priv->rcvwork, gd32_rx_work, priv, 0);
    }
#endif

  if (flags & IFLAG_TX)
    {
      /* Disable further TX MB CAN interrupts until the work has run */

      modifyreg32(GD32H7_CAN_INTEN(priv->base), IFLAG_TX, 0);
      work_queue(CANWORK, &priv->irqwork, gd32_tx_work, priv, 0);
    }

  return OK;
}

#ifdef CONFIG_NET_CAN_ERRORS

/****************************************************************************
 * Function: gd32_err_work
 *
 * Description:
 *   Report the controller state changes and the bus errors as a CAN error
 *   frame, then enable the error interrupts again.
 *
 * Input Parameters:
 *   arg  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_err_work(void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;
  struct can_frame *frame = (struct can_frame *)priv->rxbuf;
  uint8_t data[CAN_ERR_DLC];
  uint32_t errbits = 0;
  uint32_t err0;
  uint32_t err1;
  uint8_t tec;
  uint8_t rec;
  bool proterr;

  memset(data, 0, sizeof(data));

  err1 = gd32_sample_errors(priv);
  err0 = getreg32(GD32H7_CAN_ERR0(priv->base));

  /* Clear the event flags that were seen */

  putreg32(err1 & ERR1_W1CFLAGS, GD32H7_CAN_ERR1(priv->base));

  tec = (err0 & CAN_ERR0_TECNT_MASK) >> CAN_ERR0_TECNT_SHIFT;
  rec = (err0 & CAN_ERR0_RECNT_MASK) >> CAN_ERR0_RECNT_SHIFT;

  if (err1 & CAN_ERR1_BOF)
    {
      errbits |= CAN_ERR_BUSOFF;
    }

  if (err1 & CAN_ERR1_BORF)
    {
      errbits |= CAN_ERR_RESTARTED;
    }

  if ((err1 & CAN_ERR1_ERRSI_MASK) == CAN_ERR1_ERRSI_PASSIVE)
    {
      errbits |= CAN_ERR_CRTL;
      data[1] |= tec > 127 ? CAN_ERR_CRTL_TX_PASSIVE : 0;
      data[1] |= rec > 127 ? CAN_ERR_CRTL_RX_PASSIVE : 0;
    }

  if (err1 & (CAN_ERR1_TWERRIF | CAN_ERR1_RWERRIF))
    {
      errbits |= CAN_ERR_CRTL;
      data[1] |= (err1 & CAN_ERR1_TWERRIF) ? CAN_ERR_CRTL_TX_WARNING : 0;
      data[1] |= (err1 & CAN_ERR1_RWERRIF) ? CAN_ERR_CRTL_RX_WARNING : 0;
    }

  /* Protocol errors, in either phase */

  proterr = (err1 & (ERR1_ERRFLAGS | CAN_ERR1_ERRSF |
                     CAN_ERR1_ERRFSF)) != 0;

  if (err1 & CAN_ERR1_ACKERR)
    {
      errbits |= CAN_ERR_ACK;
    }

  if (err1 & (CAN_ERR1_STFERR | CAN_ERR1_STFFERR))
    {
      errbits |= CAN_ERR_PROT;
      data[2] |= CAN_ERR_PROT_STUFF;
    }

  if (err1 & (CAN_ERR1_FMERR | CAN_ERR1_FMFERR))
    {
      errbits |= CAN_ERR_PROT;
      data[2] |= CAN_ERR_PROT_FORM;
    }

  if (err1 & (CAN_ERR1_BDERR | CAN_ERR1_BDFERR))
    {
      errbits |= CAN_ERR_PROT;
      data[2] |= CAN_ERR_PROT_BIT0;
    }

  if (err1 & (CAN_ERR1_BRERR | CAN_ERR1_BRFERR))
    {
      errbits |= CAN_ERR_PROT;
      data[2] |= CAN_ERR_PROT_BIT1;
    }

  if (err1 & (CAN_ERR1_CRCERR | CAN_ERR1_CRCFERR))
    {
      errbits |= CAN_ERR_PROT;
      data[3] = CAN_ERR_PROT_LOC_CRC_SEQ;
    }

  if (proterr && (errbits & (CAN_ERR_PROT | CAN_ERR_ACK)) == 0)
    {
      /* Summary flag without a type: read by another path */

      errbits |= CAN_ERR_PROT;
    }

  if (errbits != 0)
    {
      errbits |= CAN_ERR_CNT;
      data[6] = tec;
      data[7] = rec;

      netdev_lock(&priv->dev);

      frame->can_id  = CAN_ERR_FLAG | errbits;
      frame->can_dlc = CAN_ERR_DLC;
      memcpy(frame->data, data, CAN_ERR_DLC);

      priv->dev.d_len = sizeof(struct can_frame);
      priv->dev.d_buf = (uint8_t *)priv->rxbuf;

      NETDEV_ERRORS(&priv->dev);

      can_input(&priv->dev);

      priv->dev.d_buf = (uint8_t *)priv->txbuf;

      netdev_unlock(&priv->dev);
    }

  if (!priv->bifup)
    {
      return;
    }

  /* The state change interrupts come back at once.  After a protocol error
   * the error summary interrupts wait for ERR_HOLDOFF, when this work runs
   * again to report what accumulated meanwhile.
   */

  modifyreg32(GD32H7_CAN_CTL1(priv->base), 0, CTL1_STATEINT);
  modifyreg32(GD32H7_CAN_CTL2(priv->base), 0, CTL2_STATEINT);

  if (proterr)
    {
      work_queue(CANWORK, &priv->errwork, gd32_err_work, priv,
                 ERR_HOLDOFF);
    }
  else
    {
      modifyreg32(GD32H7_CAN_CTL1(priv->base), 0, CTL1_ERRINT);
      modifyreg32(GD32H7_CAN_CTL2(priv->base), 0, CTL2_ERRINT);
    }
}

/****************************************************************************
 * Function: gd32_err_interrupt
 *
 * Description:
 *   Bus off, error and error warning interrupts: mask them and defer the
 *   report to the work queue.
 *
 ****************************************************************************/

static int gd32_err_interrupt(int irq, void *context, void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;

  modifyreg32(GD32H7_CAN_CTL1(priv->base),
              CTL1_STATEINT | CTL1_ERRINT, 0);
  modifyreg32(GD32H7_CAN_CTL2(priv->base),
              CTL2_STATEINT | CTL2_ERRINT, 0);

  work_queue(CANWORK, &priv->errwork, gd32_err_work, priv, 0);

  return OK;
}
#endif /* CONFIG_NET_CAN_ERRORS */

#ifdef TX_TIMEOUT_WQ

/****************************************************************************
 * Function: gd32_txtimeout_abort
 *
 * Description:
 *   Abort TX mailboxes whose deadline has passed.  Called from
 *   gd32_tx_work() after completions have been retired so a just-finished
 *   mailbox is not aborted on a stale deadline.
 *
 * Input Parameters:
 *   priv - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_txtimeout_abort(struct gd32_driver_s *priv)
{
  struct timespec ts;
  struct timeval now;
  uint32_t txmb;

  clock_systime_timespec(&ts);
  now.tv_sec  = ts.tv_sec;
  now.tv_usec = ts.tv_nsec / 1000;

  for (txmb = 0; txmb < TXMBCOUNT; txmb++)
    {
      struct timeval *deadline = &priv->txmb[txmb].deadline;

      /* gd32_txdone() zeroes the deadline of a mailbox it has retired, so
       * a non-zero deadline here means the mailbox still holds a frame.
       */

      if (deadline->tv_sec == 0 && deadline->tv_usec == 0)
        {
          continue;
        }

      if (now.tv_sec < deadline->tv_sec
          || (now.tv_sec == deadline->tv_sec
              && now.tv_usec <= deadline->tv_usec))
        {
          continue;
        }

      NETDEV_TXTIMEOUTS(&priv->dev);

      /* Write ABORT (CAN_CTL0.MST is set).  If the frame is already being
       * sent the write is held until it ends; either way the mailbox flag
       * is set and gd32_txdone() retires the mailbox.
       */

      putreg32(CAN_MDES0_CODE(CAN_MB_TX_ABORT),
               gd32_mb_addr(priv, TXMBFIRST + txmb));
    }
}

/****************************************************************************
 * Function: gd32_txtimeout_expiry
 *
 * Description:
 *   A TX deadline watchdog expired.  Called from the timer interrupt
 *   handler.  Queue the same TX worker as the completion IRQ so the two
 *   cannot cancel each other.
 *
 * Input Parameters:
 *   arg  - The argument
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_txtimeout_expiry(wdparm_t arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;

  work_queue(CANWORK, &priv->irqwork, gd32_tx_work, priv, 0);
}

#endif /* TX_TIMEOUT_WQ */

/****************************************************************************
 * Function: gd32_ifup
 *
 * Description:
 *   NuttX Callback: Bring up the CAN interface
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int gd32_ifup(struct net_driver_s *dev)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)dev->d_private;
  int ret;

  priv->bus_errors  = 0;
  priv->rx_overruns = 0;
  priv->dev.d_buf   = (uint8_t *)priv->txbuf;
  priv->bifup       = true;

  ret = gd32_initialize(priv);
  if (ret < 0)
    {
      nerr("ERROR: CAN initialization failed: %d\n", ret);
      priv->bifup = false;
      return ret;
    }

  up_enable_irq(priv->config->mb_irq);

#ifdef CONFIG_NET_CAN_ERRORS
  up_enable_irq(priv->config->boff_irq);
  up_enable_irq(priv->config->err_irq);
#  ifdef CONFIG_NET_CAN_CANFD
  up_enable_irq(priv->config->ferr_irq);
#  endif
  up_enable_irq(priv->config->tec_irq);
  up_enable_irq(priv->config->rec_irq);
#endif

  netdev_carrier_on(dev);

  return OK;
}

/****************************************************************************
 * Function: gd32_ifdown
 *
 * Description:
 *   NuttX Callback: Stop the interface.
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int gd32_ifdown(struct net_driver_s *dev)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)dev->d_private;
#ifdef TX_TIMEOUT_WQ
  int i;
#endif

  priv->bifup = false;

  up_disable_irq(priv->config->mb_irq);

#ifdef CONFIG_NET_CAN_ERRORS
  up_disable_irq(priv->config->boff_irq);
  up_disable_irq(priv->config->err_irq);
  up_disable_irq(priv->config->ferr_irq);
  up_disable_irq(priv->config->tec_irq);
  up_disable_irq(priv->config->rec_irq);
  work_cancel(CANWORK, &priv->errwork);
#endif

#ifdef TX_TIMEOUT_WQ
  for (i = 0; i < TXMBCOUNT; i++)
    {
      wd_cancel(&priv->txtimeout[i]);
      priv->txmb[i].deadline.tv_sec  = 0;
      priv->txmb[i].deadline.tv_usec = 0;
    }
#endif

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  /* No more Rx DMA completion to queue the reception work */

  if (priv->rxdma != NULL)
    {
      gd32_dma_stop(priv->rxdma);
    }
#endif

  work_cancel(CANWORK, &priv->irqwork);
  work_cancel(CANRCVWORK, &priv->rcvwork);

  gd32_reset(priv);

  netdev_carrier_off(dev);

  return OK;
}

/****************************************************************************
 * Function: gd32_txavail_work
 *
 * Description:
 *   Perform an out-of-cycle poll.
 *
 * Input Parameters:
 *   arg - Reference to the NuttX driver state structure (cast to void*)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_txavail_work(void *arg)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)arg;

  /* Ignore the notification if the interface is not yet up */

  netdev_lock(&priv->dev);
  if (priv->bifup)
    {
      /* Check if there is room in the hardware to hold another outgoing
       * packet.
       */

      if (!gd32_txringfull(priv))
        {
          /* There is space for another transfer.  Poll the network for
           * new XMIT data.
           */

          devif_poll(&priv->dev, gd32_txpoll);
        }
    }

  netdev_unlock(&priv->dev);
}

/****************************************************************************
 * Function: gd32_txavail
 *
 * Description:
 *   Driver callback invoked when new TX data is available.  This is a
 *   stimulus perform an out-of-cycle poll and, thereby, reduce the TX
 *   latency.
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   OK
 *
 * Assumptions:
 *   Called in normal user mode
 *
 ****************************************************************************/

static int gd32_txavail(struct net_driver_s *dev)
{
  struct gd32_driver_s *priv = (struct gd32_driver_s *)dev->d_private;

  /* Is our single work structure available?  It may not be if there are
   * pending interrupt actions and we will have to ignore the Tx
   * availability action.
   */

  if (work_available(&priv->pollwork))
    {
      gd32_txavail_work(priv);
    }

  return OK;
}

#ifdef CONFIG_NETDEV_CAN_IOCTL

/****************************************************************************
 * Function: gd32_filter_parse
 *
 * Description:
 *   Convert a filter request to hardware filters: one for CAN_FILTER_MASK
 *   (fid1 under the mask fid2), two exact ones for CAN_FILTER_DUAL.  The
 *   controller matches under a mask only, so CAN_FILTER_RANGE is refused.
 *
 * Returned Value:
 *   The number of filters (1 or 2); -EINVAL for an unsupported type.
 *
 ****************************************************************************/

static int gd32_filter_parse(bool ext, const struct can_ioctl_filter_s *req,
                             struct gd32_filter_s *f)
{
  uint32_t idmask = ext ? MASKEXTID : MASKSTDID;

  switch (req->ftype)
    {
      case CAN_FILTER_MASK:
        f[0].id   = req->fid1 & idmask;
        f[0].mask = req->fid2 & idmask;
        f[0].ext  = ext;
        return 1;

      case CAN_FILTER_DUAL:
        f[0].id   = req->fid1 & idmask;
        f[0].mask = idmask;
        f[0].ext  = ext;
        f[1].id   = req->fid2 & idmask;
        f[1].mask = idmask;
        f[1].ext  = ext;
        return 2;

      default:
        return -EINVAL;
    }
}

/****************************************************************************
 * Function: gd32_filter_apply
 *
 * Description:
 *   Program the filter list.  A controller that is up stops in Inactive
 *   mode meanwhile; the frames already in the Rx mailboxes are passed to
 *   the network first.  A controller that is down gets them at ifup.
 *
 ****************************************************************************/

static int gd32_filter_apply(struct gd32_driver_s *priv)
{
  int ret;

  if (!priv->bifup)
    {
      return OK;
    }

  netdev_lock(&priv->dev);

  ret = gd32_freeze(priv, true);
  if (ret == OK)
    {
#ifndef CONFIG_GD32H7_CAN_RXFIFO_DMA
      gd32_receive(priv, getreg32(GD32H7_CAN_STAT(priv->base)) & IFLAG_RX);
#endif
      gd32_setfilters(priv);
    }

  if (gd32_freeze(priv, false) < 0)
    {
      ret = -ETIMEDOUT;
    }

  netdev_unlock(&priv->dev);
  return ret;
}

/****************************************************************************
 * Function: gd32_filter_add
 *
 * Description:
 *   SIOCACANSTDFILTER / SIOCACANEXTFILTER: add a hardware filter.  Once a
 *   filter is set, only the frames that match one of them are received.
 *   At most NFILTERS filters, and in mailbox mode at most one per Rx
 *   mailbox.
 *
 ****************************************************************************/

static int gd32_filter_add(struct gd32_driver_s *priv, bool ext,
                           const struct can_ioctl_filter_s *req)
{
  struct gd32_filter_s f[2];
  int max = NFILTERS;
  int n;
  int i;

#ifndef CONFIG_GD32H7_CAN_RXFIFO_DMA
  if (max > RXMBCOUNT)
    {
      max = RXMBCOUNT;
    }
#endif

  n = gd32_filter_parse(ext, req, f);
  if (n < 0)
    {
      return n;
    }

  if (priv->nfilters + n > max)
    {
      return -ENOSPC;
    }

  for (i = 0; i < n; i++)
    {
      priv->filters[priv->nfilters++] = f[i];
    }

  return gd32_filter_apply(priv);
}

/****************************************************************************
 * Function: gd32_filter_del
 *
 * Description:
 *   SIOCDCANSTDFILTER / SIOCDCANEXTFILTER: remove the hardware filter(s)
 *   given with the same arguments to the add ioctl.
 *
 * Returned Value:
 *   OK on success; -ENOENT if no such filter is set.
 *
 ****************************************************************************/

static int gd32_filter_del(struct gd32_driver_s *priv, bool ext,
                           const struct can_ioctl_filter_s *req)
{
  struct gd32_filter_s f[2];
  int idx[2];
  int n;
  int i;
  int j;

  idx[0] = -1;
  n = gd32_filter_parse(ext, req, f);
  if (n < 0)
    {
      return n;
    }

  for (i = 0; i < n; i++)
    {
      for (j = 0; j < priv->nfilters; j++)
        {
          if (priv->filters[j].id == f[i].id &&
              priv->filters[j].mask == f[i].mask &&
              priv->filters[j].ext == f[i].ext &&
              (i == 0 || j != idx[0]))
            {
              break;
            }
        }

      if (j >= priv->nfilters)
        {
          return -ENOENT;
        }

      idx[i] = j;
    }

  /* Remove the highest index first so that the other one stays valid */

  if (n == 2 && idx[1] > idx[0])
    {
      j = idx[0];
      idx[0] = idx[1];
      idx[1] = j;
    }

  for (i = 0; i < n; i++)
    {
      priv->nfilters--;
      for (j = idx[i]; j < priv->nfilters; j++)
        {
          priv->filters[j] = priv->filters[j + 1];
        }
    }

  return gd32_filter_apply(priv);
}

/****************************************************************************
 * Function: gd32_txflush
 *
 * Description:
 *   SIOCCANOFLUSH: abort the frames still pending in the Tx mailboxes.
 *   A frame being sent is aborted when it ends (or not, if it wins); the
 *   mailbox flags then come and gd32_txdone() retires the mailboxes.
 *
 ****************************************************************************/

static int gd32_txflush(struct gd32_driver_s *priv)
{
  uint32_t mbi;
  uint32_t mb;

  netdev_lock(&priv->dev);

  for (mbi = TXMBFIRST; mbi < TOTALMBCOUNT; mbi++)
    {
      mb = gd32_mb_addr(priv, mbi);
      if ((getreg32(mb) & CAN_MDES0_CODE_MASK) ==
          CAN_MDES0_CODE(CAN_MB_TX_DATA))
        {
          putreg32(CAN_MDES0_CODE(CAN_MB_TX_ABORT), mb);
        }
    }

  netdev_unlock(&priv->dev);
  return OK;
}

/****************************************************************************
 * Function: gd32_recovery
 *
 * Description:
 *   SIOCCANRECOVERY: leave bus off state.  With
 *   CONFIG_GD32H7_CAN_BUSOFF_MANUAL, clearing ABORDIS lets the controller
 *   recover after the 128 x 11 recessive bits of the CAN standard (at once
 *   if they have already been seen); setting it again keeps the manual
 *   recovery for the next bus off (user manual, Bus off recovery).
 *   Otherwise the controller recovers by itself.
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int gd32_recovery(struct gd32_driver_s *priv)
{
  uint32_t err1 = gd32_sample_errors(priv);

  if ((err1 & CAN_ERR1_ERRSI_MASK) < CAN_ERR1_ERRSI_BUSOFF)
    {
      return OK;
    }

#ifdef CONFIG_GD32H7_CAN_BUSOFF_MANUAL
  modifyreg32(GD32H7_CAN_CTL1(priv->base), CAN_CTL1_ABORDIS, 0);
  modifyreg32(GD32H7_CAN_CTL1(priv->base), 0, CAN_CTL1_ABORDIS);
#endif

  return OK;
}

#endif /* CONFIG_NETDEV_CAN_IOCTL */

/****************************************************************************
 * Function: gd32_ioctl
 *
 * Description:
 *   CAN ioctl command handler
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *   cmd  - ioctl command
 *   arg  - Argument accompanying the command
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_IOCTL
static int gd32_ioctl(struct net_driver_s *dev, int cmd,
                      unsigned long arg)
{
#ifdef CONFIG_NETDEV_CAN_IOCTL
  struct gd32_driver_s *priv = (struct gd32_driver_s *)dev->d_private;
#endif
  int ret;

  switch (cmd)
    {
#ifdef CONFIG_NETDEV_CAN_IOCTL
      case SIOCGCANBITRATE: /* Get bitrate from a CAN controller */
        {
          struct can_ioctl_data_s *req =
              (struct can_ioctl_data_s *)((uintptr_t)arg);

          req->arbi_bitrate = priv->arbi_timing.bitrate;
          req->arbi_samplep = priv->arbi_timing.samplep;
#ifdef CONFIG_NET_CAN_CANFD
          req->data_bitrate = priv->data_timing.bitrate;
          req->data_samplep = priv->data_timing.samplep;
#else
          req->data_bitrate = 0;
          req->data_samplep = 0;
#endif
          ret = OK;
        }
        break;

      case SIOCSCANBITRATE: /* Set bitrate of a CAN controller */
        {
          struct can_ioctl_data_s *req =
              (struct can_ioctl_data_s *)((uintptr_t)arg);
          struct gd32_timeseg_s arbi;
          struct gd32_timeseg_s data;

          memset(&arbi, 0, sizeof(arbi));
          memset(&data, 0, sizeof(data));

          arbi.bitrate = req->arbi_bitrate;
          arbi.samplep = req->arbi_samplep;
          data.bitrate = req->data_bitrate;
          data.samplep = req->data_samplep;

          /* The interface is down (checked by the network layer); the new
           * timing is applied at the next ifup.
           */

          ret = gd32_settimings(priv, &arbi, &data, 10);
        }
        break;

      case SIOCACANSTDFILTER: /* Add a hardware filter */
      case SIOCACANEXTFILTER:
        ret = gd32_filter_add(priv, cmd == SIOCACANEXTFILTER,
                              (const struct can_ioctl_filter_s *)
                              ((uintptr_t)arg));
        break;

      case SIOCDCANSTDFILTER: /* Remove a hardware filter */
      case SIOCDCANEXTFILTER:
        ret = gd32_filter_del(priv, cmd == SIOCDCANEXTFILTER,
                              (const struct can_ioctl_filter_s *)
                              ((uintptr_t)arg));
        break;

      case SIOCCANOFLUSH: /* Abort the pending Tx frames */
        ret = gd32_txflush(priv);
        break;

      case SIOCCANRECOVERY: /* Leave bus off */
        ret = gd32_recovery(priv);
        break;

      case SIOCGCANERRORS: /* Get error counters and state */
        {
          struct can_ioctl_errors_s *req =
              (struct can_ioctl_errors_s *)((uintptr_t)arg);
          uint32_t err1 = gd32_sample_errors(priv);
          uint32_t err0 = getreg32(GD32H7_CAN_ERR0(priv->base));
          uint32_t state = err1 & CAN_ERR1_ERRSI_MASK;

          if (state >= CAN_ERR1_ERRSI_BUSOFF)
            {
              req->state = CAN_ERRSTATE_BUSOFF;
            }
          else if (state == CAN_ERR1_ERRSI_PASSIVE)
            {
              req->state = CAN_ERRSTATE_PASSIVE;
            }
          else if (err1 & (CAN_ERR1_TWERRF | CAN_ERR1_RWERRF))
            {
              req->state = CAN_ERRSTATE_WARNING;
            }
          else
            {
              req->state = CAN_ERRSTATE_ACTIVE;
            }

          req->txerr = (err0 & CAN_ERR0_TECNT_MASK) >>
                       CAN_ERR0_TECNT_SHIFT;
          req->rxerr = (err0 & CAN_ERR0_RECNT_MASK) >>
                       CAN_ERR0_RECNT_SHIFT;
          req->errors = priv->bus_errors;
          req->rx_overruns = priv->rx_overruns;
          ret = OK;
        }
        break;
#endif /* CONFIG_NETDEV_CAN_IOCTL */

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}
#endif /* CONFIG_NETDEV_IOCTL */

/****************************************************************************
 * Function: gd32_reset
 *
 * Description:
 *   Software reset of the controller, which leaves it in Inactive mode
 *   with every mailbox inactive and its interrupts masked, then the
 *   settings of CAN_CTL0 and CAN_CTL2 that do not depend on the bit rate.
 *
 * Input Parameters:
 *   priv - Reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; -ETIMEDOUT if the controller does not respond.
 *
 ****************************************************************************/

static int gd32_reset(struct gd32_driver_s *priv)
{
  uint32_t base = priv->base;
  uint32_t regval;
  uint32_t i;

  /* Leave CAN_Disable mode: SWRST has no effect while LPS is set */

  modifyreg32(GD32H7_CAN_CTL0(base), CAN_CTL0_CANDIS | CAN_CTL0_PNEN |
              CAN_CTL0_PNMOD, 0);
  if (!gd32_waitctl0(base, CAN_CTL0_LPS, 0))
    {
      nerr("ERROR: CAN still in low power state\n");
      return -ETIMEDOUT;
    }

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  /* Before DMAEN is cleared the Rx FIFO has to be cleared, in Inactive
   * mode, which also cancels the DMA request (user manual, DMA mode).
   */

  if ((getreg32(GD32H7_CAN_CTL0(base)) & CAN_CTL0_RFEN) != 0)
    {
      gd32_freeze(priv, true);
      putreg32(CAN_STAT_MS(0), GD32H7_CAN_STAT(base));
    }

  if (priv->rxdma != NULL)
    {
      gd32_dma_stop(priv->rxdma);
    }

  priv->rxarmed = false;
#endif

  /* Software reset.  It sets INAMOD and HALT again (CAN_CTL0 reset value
   * 0x5900000f), so the controller ends in Inactive mode.
   */

  modifyreg32(GD32H7_CAN_CTL0(base), 0, CAN_CTL0_SWRST);
  if (!gd32_waitctl0(base, CAN_CTL0_SWRST, 0))
    {
      nerr("ERROR: CAN software reset failed\n");
      return -ETIMEDOUT;
    }

  modifyreg32(GD32H7_CAN_CTL0(base), 0, CAN_CTL0_INAMOD | CAN_CTL0_HALT);
  if (!gd32_waitctl0(base, CAN_CTL0_INAS, CAN_CTL0_INAS))
    {
      nerr("ERROR: CAN did not enter Inactive mode\n");
      return -ETIMEDOUT;
    }

  /* Mask and clear the mailbox flags, then unlock any locked mailbox
   * (GigaDevice library, can_init()).
   */

  putreg32(0, GD32H7_CAN_INTEN(base));
  putreg32(0xffffffff, GD32H7_CAN_STAT(base));
  getreg32(GD32H7_CAN_TIMER(base));

  /* Clear the mailbox RAM and the filters, which have no reset value */

  for (i = GD32H7_CAN_MB_OFFSET; i < GD32H7_CAN_MB_END; i += 4)
    {
      putreg32(0, base + i);
    }

  for (i = 0; i < 32; i++)
    {
      putreg32(0, GD32H7_CAN_RFIFOMPF(base, i));
    }

  putreg32(0, GD32H7_CAN_RMPUBF(base));
  putreg32(0, GD32H7_CAN_RFIFOPUBF(base));

  /* CAN_CTL0: mailboxes, or the Rx FIFO (format A filter table) read by
   * DMA, no Pretended Networking, Rx private filters and mailbox queue,
   * transmission abort, error warning flags, and the memory used by the
   * mailboxes.  Self reception is off except in loopback mode, where it is
   * how the frames come back.
   */

  regval  = getreg32(GD32H7_CAN_CTL0(base));
  regval &= ~(CAN_CTL0_RFEN | CAN_CTL0_FDEN | CAN_CTL0_DMAEN |
              CAN_CTL0_PNEN | CAN_CTL0_PNMOD | CAN_CTL0_LAPRIOEN |
              CAN_CTL0_SRDIS | CAN_CTL0_FS_MASK | CAN_CTL0_MSZ_MASK);
  regval |= CAN_CTL0_WERREN | CAN_CTL0_RPFQEN | CAN_CTL0_MST |
            CAN_CTL0_MSZ(MB_UNITS);
#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  regval |= CAN_CTL0_RFEN | CAN_CTL0_DMAEN;
#endif
#ifndef CONFIG_GD32H7_CAN_LOOPBACK
  regval |= CAN_CTL0_SRDIS;
#endif
  putreg32(regval, GD32H7_CAN_CTL0(base));

  /* CAN_CTL2 (not reset by SWRST): remote request frames stored like data
   * frames, IDE and RTR filtered by the filter data, 8 Rx FIFO filter
   * elements (RFFN = 0) and the Rx FIFO matched first, timer counting
   * bits, edge filtering on, no error interrupts.  ASD keeps its reset
   * value.
   */

  regval  = getreg32(GD32H7_CAN_CTL2(base));
  regval &= ~(CAN_CTL2_ERRFSIE | CAN_CTL2_BORIE | CAN_CTL2_RFFN_MASK |
              CAN_CTL2_RFO | CAN_CTL2_ITSRC | CAN_CTL2_PREEN |
              CAN_CTL2_ISO | CAN_CTL2_EFDIS);
  regval |= CAN_CTL2_RRFRMS | CAN_CTL2_IDERTR_RMF;
  putreg32(regval, GD32H7_CAN_CTL2(base));

  /* CAN_CTL1 (not reset by SWRST): no error interrupts */

  modifyreg32(GD32H7_CAN_CTL1(base), CAN_CTL1_BOIE | CAN_CTL1_ERRSIE |
              CAN_CTL1_TWERRIE | CAN_CTL1_RWERRIE, 0);

  return OK;
}

/****************************************************************************
 * Function: gd32_initialize
 *
 * Description:
 *   Configure the controller and start the communication, following the
 *   typical configuration flow of the user manual: reset, bit timing,
 *   CAN FD, mailboxes, interrupts, then exit Inactive mode.
 *
 * Input Parameters:
 *   priv - Reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int gd32_initialize(struct gd32_driver_s *priv)
{
  uint32_t base = priv->base;
  const struct gd32_timeseg_s *nt = &priv->arbi_timing;
  uint32_t regval;
  uint32_t mb;
  uint32_t i;
  int ret;
#ifdef CONFIG_NET_CAN_CANFD
  const struct gd32_timeseg_s *dt = &priv->data_timing;
  uint32_t tdco;
#endif

  ret = gd32_reset(priv);
  if (ret < 0)
    {
      return ret;
    }

  /* CAN_CTL1: highest priority mailbox first (or lowest numbered mailbox
   * first, that is in write order), one sample per bit, automatic or
   * manual bus off recovery, and the loopback and silent mode if selected.
   */

  regval  = getreg32(GD32H7_CAN_CTL1(base));
  regval &= ~(CAN_CTL1_MMOD | CAN_CTL1_MTO | CAN_CTL1_TSYNC |
              CAN_CTL1_ABORDIS | CAN_CTL1_BSPMOD | CAN_CTL1_LSCMOD);
#ifdef CONFIG_GD32H7_CAN_TX_INORDER
  regval |= CAN_CTL1_MTO;
#endif
#ifdef CONFIG_GD32H7_CAN_BUSOFF_MANUAL
  regval |= CAN_CTL1_ABORDIS;
#endif
#ifdef CONFIG_GD32H7_CAN_LOOPBACK
  regval |= CAN_CTL1_LSCMOD;
#endif
  putreg32(regval, GD32H7_CAN_CTL1(base));

  /* Nominal bit time */

  putreg32(CAN_BT_BAUDPSC(nt->presdiv) | CAN_BT_SJW(nt->sjw) |
           CAN_BT_PTS(nt->propseg) | CAN_BT_PBS1(nt->pseg1) |
           CAN_BT_PBS2(nt->pseg2), GD32H7_CAN_BT(base));

#ifdef CONFIG_NET_CAN_CANFD
  /* CAN FD: ISO protocol, 64-byte mailboxes, data bit time, bit rate
   * switch.  The transmitter delay compensation checks each transmitted
   * data bit at the measured loop delay plus TDCO: put that check at the
   * data phase sample point, as the FlexCAN driver does.  TDCO counts
   * CANCLK periods in 5 bits (7 bits on the GD32H77x/78x); when the sample
   * point lies further than that (any data bit rate under about 8 Mbit/s
   * with the 300 MHz APB2, under about 4 Mbit/s with APB2 / 2; a quarter
   * of those rates on the GD32H77x/78x) the compensation stays off, as in
   * the GigaDevice library default, and the bits are checked at the sample
   * point.  It must be off in loopback mode.
   */

  modifyreg32(GD32H7_CAN_CTL2(base), 0, CAN_CTL2_ISO);
  modifyreg32(GD32H7_CAN_CTL0(base), 0, CAN_CTL0_FDEN);

  putreg32(CAN_FDBT_DBAUDPSC(dt->presdiv) | CAN_FDBT_DSJW(dt->sjw) |
           CAN_FDBT_DPTS(dt->propseg) | CAN_FDBT_DPBS1(dt->pseg1) |
           CAN_FDBT_DPBS2(dt->pseg2), GD32H7_CAN_FDBT(base));

  tdco = dt->presdiv * (1 + dt->propseg + dt->pseg1);

  regval = CAN_FDCTL_BRSEN | CAN_FDCTL_MDSZ_64;
#  ifndef CONFIG_GD32H7_CAN_LOOPBACK
  if (tdco <= CAN_FDCTL_TDCO_MAX)
    {
      regval |= CAN_FDCTL_TDCEN | CAN_FDCTL_TDCO(tdco);
    }
#  else
  UNUSED(tdco);
#  endif
  putreg32(regval, GD32H7_CAN_FDCTL(base));
#else
  /* Classical CAN only: CAN_FDCTL is not reset by SWRST */

  putreg32(0, GD32H7_CAN_FDCTL(base));
#endif

  /* Rx mailboxes (EMPTY) or Rx FIFO filter table, matching any identifier
   * or the hardware filters.
   */

  gd32_setfilters(priv);

  /* Tx mailboxes: INACTIVE */

  for (i = TXMBFIRST; i < TOTALMBCOUNT; i++)
    {
      mb = gd32_mb_addr(priv, i);
      putreg32(0, mb + 4);
      putreg32(CAN_MDES0_CODE(CAN_MB_TX_INACTIVE), mb);
    }

  /* Clear the error counters and the error flags */

  putreg32(0, GD32H7_CAN_ERR0(base));
  getreg32(GD32H7_CAN_ERR1(base));
  putreg32(ERR1_W1CFLAGS, GD32H7_CAN_ERR1(base));

  /* Interrupts: the Rx mailboxes now, each Tx mailbox when it is loaded.
   * With the Rx FIFO, writing MS0 in Inactive mode also clears the FIFO.
   */

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  putreg32(IFLAG_TX | CAN_STAT_MS(0), GD32H7_CAN_STAT(base));
#else
  putreg32(IFLAG_ALL, GD32H7_CAN_STAT(base));
#endif
  putreg32(IFLAG_RX, GD32H7_CAN_INTEN(base));

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  /* The DMA waits for the first frame (MS5 = Rx FIFO not empty) */

  /* The CPU never writes the ring: drop any cache line of it (dirty from
   * the clearing of .bss) before the DMA writes there.
   */

  up_invalidate_dcache((uintptr_t)priv->rxring,
                       (uintptr_t)priv->rxring + sizeof(priv->rxring));

  priv->rxhead = 0;
  priv->rxtail = 0;
  gd32_rxdma_arm(priv);
  if (!priv->rxarmed)
    {
      nerr("ERROR: Rx DMA setup failed\n");
      return -EIO;
    }
#endif

#ifdef CONFIG_NET_CAN_ERRORS
  modifyreg32(GD32H7_CAN_CTL1(base), 0, CTL1_STATEINT | CTL1_ERRINT);
  modifyreg32(GD32H7_CAN_CTL2(base), 0, CTL2_STATEINT | CTL2_ERRINT);
#endif

  /* Exit Inactive mode.  The controller then waits for 11 recessive bits
   * to synchronize to the bus.
   */

  modifyreg32(GD32H7_CAN_CTL0(base), CAN_CTL0_INAMOD | CAN_CTL0_HALT, 0);
  if (!gd32_waitctl0(base, CAN_CTL0_INAS, 0))
    {
      nerr("ERROR: CAN did not leave Inactive mode\n");
      return -ETIMEDOUT;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Function: gd32_caninitialize
 *
 * Description:
 *   Initialize a CAN controller and register it as the network interface
 *   can<intf>.
 *
 * Input Parameters:
 *   intf - The CAN controller: 0 (CAN0) to 2 (CAN2)
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 ****************************************************************************/

int gd32_caninitialize(int intf)
{
  const struct gd32_can_config_s *config;
  struct gd32_driver_s *priv;
  struct gd32_timeseg_s arbi;
  struct gd32_timeseg_s data;
  int ret;

  switch (intf)
    {
#ifdef CONFIG_GD32H7_CAN0
      case 0:
        priv   = &g_can0;
        config = &g_can0_config;
        break;
#endif

#ifdef CONFIG_GD32H7_CAN1
      case 1:
        priv   = &g_can1;
        config = &g_can1_config;
        break;
#endif

#ifdef CONFIG_GD32H7_CAN2
      case 2:
        priv   = &g_can2;
        config = &g_can2_config;
        break;
#endif

      default:
        return -ENODEV;
    }

  memset(priv, 0, sizeof(struct gd32_driver_s));
  priv->config = config;
  priv->base   = config->base;
  spin_lock_init(&priv->lock);

  /* Default bit timing */

  memset(&arbi, 0, sizeof(arbi));
  memset(&data, 0, sizeof(data));
  arbi.bitrate = config->bitrate;
  arbi.samplep = config->samplep;
#ifdef CONFIG_NET_CAN_CANFD
  data.bitrate = config->data_bitrate;
  data.samplep = config->data_samplep;
#endif

  ret = gd32_settimings(priv, &arbi, &data, 1);
  if (ret < 0)
    {
      nerr("ERROR: CAN%d: no bit timing for the configured bit rate and "
           "sample point with a %lu Hz CAN clock\n", intf,
           (unsigned long)CAN_CLK_FREQ);
      return ret;
    }

  /* Select the CAN clock, enable and reset the controller */

  modifyreg32(GD32H7_RCU_CFG1, config->clksel_mask,
              CAN_CLKSEL << config->clksel_shift);
  modifyreg32(GD32H7_RCU_ADDAPB2EN, 0, config->rcu_en);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, 0, config->rcu_rst);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, config->rcu_rst, 0);

  /* Configure the pins */

  ret = gd32_gpio_config(config->tx_pin);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_gpio_config(config->rx_pin);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_GD32H7_CAN_RXFIFO_DMA
  /* A DMA channel for the Rx FIFO, kept for good */

  priv->rxdma = gd32_dma_channel_alloc(config->dmareq);
  if (priv->rxdma == NULL)
    {
      nerr("ERROR: No DMA channel for CAN%d\n", intf);
      return -EBUSY;
    }
#endif

  /* Attach the interrupts; they are enabled by gd32_ifup() */

  ret = irq_attach(config->mb_irq, gd32_can_interrupt, priv);
  if (ret < 0)
    {
      nerr("ERROR: Failed to attach CAN%d IRQ\n", intf);
      return -EAGAIN;
    }

#ifdef CONFIG_NET_CAN_ERRORS
  irq_attach(config->boff_irq, gd32_err_interrupt, priv);
  irq_attach(config->err_irq, gd32_err_interrupt, priv);
  irq_attach(config->ferr_irq, gd32_err_interrupt, priv);
  irq_attach(config->tec_irq, gd32_err_interrupt, priv);
  irq_attach(config->rec_irq, gd32_err_interrupt, priv);
#endif

  /* Initialize the driver structure */

  priv->dev.d_ifup    = gd32_ifup;     /* I/F up callback */
  priv->dev.d_ifdown  = gd32_ifdown;   /* I/F down callback */
  priv->dev.d_txavail = gd32_txavail;  /* New TX data callback */
#ifdef CONFIG_NETDEV_IOCTL
  priv->dev.d_ioctl   = gd32_ioctl;    /* Support CAN ioctl() calls */
#endif
  priv->dev.d_private = priv;          /* Used to recover private state */
  priv->dev.d_buf     = (uint8_t *)priv->txbuf;

  /* Name the interface after the controller, not after the order of
   * registration: CAN1 alone is still can1.
   */

  snprintf(priv->dev.d_ifname, IFNAMSIZ, "can%d", intf);

  /* Put the interface in the down state */

  gd32_ifdown(&priv->dev);

  /* Register the device with the OS so that socket IOCTLs can be
   * performed
   */

  ret = netdev_register(&priv->dev, NET_LL_CAN);
  if (ret < 0)
    {
      nerr("ERROR: netdev_register failed: %d\n", ret);
    }

  return ret;
}

#endif /* CONFIG_GD32H7_CAN */
