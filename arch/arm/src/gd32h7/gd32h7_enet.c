/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_enet.c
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

/* The ENET MACs of the GD32H7 are the same Ethernet IP as the MAC of the
 * STM32F4/F7.  This driver is the zero-copy netdev lower half driver of
 * the STM32 (arch/arm/src/common/stm32/stm32_eth_v1.c), without the PTP,
 * for the two MACs ENET0 and ENET1 in RMII mode.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <arch/barriers.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/wdog.h>
#include <nuttx/wqueue.h>
#include <nuttx/cache.h>
#include <nuttx/crc64.h>
#include <nuttx/net/phy.h>
#include <nuttx/net/mii.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/netdev_lowerhalf.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_enet.h"
#include "hardware/gd32h7_enet.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_syscfg.h"

#include <arch/board/board.h>

#if defined(CONFIG_GD32H7_ENET0) || defined(CONFIG_GD32H7_ENET1)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

#ifdef CONFIG_GD32H7_ENET0
#  define ENET0_INDEX     0
#  ifdef CONFIG_GD32H7_ENET1
#    define ENET1_INDEX   1
#  endif
#else
#  define ENET1_INDEX     0
#endif

#if defined(CONFIG_GD32H7_ENET0) && defined(CONFIG_GD32H7_ENET1)
#  define GD32_NETHERNET  2
#else
#  define GD32_NETHERNET  1
#endif

/* The network runs on the low priority work queue */

#define ETHWORK LPWORK

#ifdef CONFIG_GD32H7_ENET_AUTONEG
#  ifndef CONFIG_GD32H7_PHYSR
#    error "CONFIG_GD32H7_PHYSR must be defined in the NuttX configuration"
#  endif
#  ifdef CONFIG_GD32H7_PHYSR_ALTCONFIG
#    if !defined(CONFIG_GD32H7_PHYSR_ALTMODE) || \
        !defined(CONFIG_GD32H7_PHYSR_10HD) || \
        !defined(CONFIG_GD32H7_PHYSR_100HD) || \
        !defined(CONFIG_GD32H7_PHYSR_10FD) || \
        !defined(CONFIG_GD32H7_PHYSR_100FD)
#      error "The CONFIG_GD32H7_PHYSR_* values are not all defined"
#    endif
#  else
#    if !defined(CONFIG_GD32H7_PHYSR_SPEED) || \
        !defined(CONFIG_GD32H7_PHYSR_100MBPS) || \
        !defined(CONFIG_GD32H7_PHYSR_MODE) || \
        !defined(CONFIG_GD32H7_PHYSR_FULLDUPLEX)
#      error "The CONFIG_GD32H7_PHYSR_* values are not all defined"
#    endif
#  endif
#endif

/* These definitions are used to enable the PHY interrupts.  Both MACs
 * use the PHY selected for eth0.
 */

#if defined(CONFIG_NETDEV_PHY_IOCTL) && defined(CONFIG_ARCH_PHY_INTERRUPT)
#  if defined(CONFIG_ETH0_PHY_KSZ8081)
#    define MII_INT_REG    MII_KSZ8081_INT
#    define MII_INT_SETEN  MII_KSZ80X1_INT_LDEN | MII_KSZ80X1_INT_LUEN
#    define MII_INT_CLREN  0
#  elif defined(CONFIG_ETH0_PHY_DP83848C)
#    define MII_INT_REG    MII_DP83848C_MISR
#    define MII_INT_SETEN  MII_DP83848C_LINK_INT_EN
#    define MII_INT_CLREN  0
#  else
#    error "No PHY interrupt logic for the selected PHY"
#  endif
#endif

/* Each DMA buffer is one IOB.  The frame starts at netpkt_getdata(), the
 * buffer size is a multiple of 4 bytes (the DMA bus width) and fills the
 * IOB, so that the network does not need to pack the received buffers.
 */

#if CONFIG_NET_LL_GUARDSIZE < ETH_HDRLEN
#  error "CONFIG_NET_LL_GUARDSIZE must be at least ETH_HDRLEN"
#endif

/* The DMA ignores the low address bits of the RX buffers of the middle and
 * the last segments of a frame: the buffers must be word aligned.
 */

#if (CONFIG_IOB_ALIGNMENT % 4) != 0 || \
    ((CONFIG_NET_LL_GUARDSIZE - ETH_HDRLEN) % 4) != 0
#  error "The Ethernet DMA buffers must be word aligned"
#endif

/* With the D-Cache, the data of each IOB must fill whole D-Cache lines:
 * the RX DMA corrupts other data in the lines of its buffers, also in the
 * write-through mode.
 */

#ifdef CONFIG_ARCH_DCACHE
#  define ENET_DCACHE_LINESIZE ARCH_DCACHE_LINESIZE
#  if (CONFIG_IOB_ALIGNMENT % ENET_DCACHE_LINESIZE) != 0 || \
      (CONFIG_IOB_BUFSIZE % ENET_DCACHE_LINESIZE) != 0 || \
      defined(CONFIG_IOB_ALLOC)
#    error "The IOBs must be aligned to the D-Cache lines"
#  endif
#else
#  define ENET_DCACHE_LINESIZE 4
#endif

#define GD32_ENET_BUFSIZE \
  ((CONFIG_IOB_BUFSIZE - (CONFIG_NET_LL_GUARDSIZE - ETH_HDRLEN)) & ~3)

#if GD32_ENET_BUFSIZE > ENET_TDES1_TB1S_MASK
#  error "CONFIG_IOB_BUFSIZE is too large"
#endif

/* DMA buffers of the largest frame, with the 4 byte CRC */

#define GD32_ENET_NSEGS \
  ((CONFIG_NET_ETH_PKTSIZE + 4 + GD32_ENET_BUFSIZE - 1) / GD32_ENET_BUFSIZE)

/* Number of RX and TX frames.  The descriptor rings have GD32_ENET_NSEGS
 * descriptors for each frame.
 */

#define GD32_ENET_NRXBUF  (CONFIG_GD32H7_ENET_NRXDESC * GD32_ENET_NSEGS)
#define GD32_ENET_NTXBUF  (CONFIG_GD32H7_ENET_NTXDESC * GD32_ENET_NSEGS)

/* IOBs held by the driver of each MAC: the RX ring and the new IOBs of one
 * received frame, and one packet for each TX frame.
 */

#define GD32_ENET_RXIOBS  (GD32_ENET_NRXBUF + GD32_ENET_NSEGS)
#define GD32_ENET_TXPKTS  CONFIG_GD32H7_ENET_NTXDESC

#if GD32_NETHERNET * (GD32_ENET_RXIOBS + GD32_ENET_TXPKTS) > \
    CONFIG_IOB_NBUFFERS
#  error "CONFIG_IOB_NBUFFERS is too small for the Ethernet DMA rings"
#endif

/* The descriptors are padded to the D-Cache line size, so that D-Cache
 * clean and invalidate operations have no effect on other descriptors.
 */

#define DESC_ALIGN_UP(n) \
  (((n) + ENET_DCACHE_LINESIZE - 1) & ~(ENET_DCACHE_LINESIZE - 1))

/* Clocking *****************************************************************/

/* MDC clock range of MAC_PHY_CTL, chosen from HCLK as the GD32H7 firmware
 * libraries do (enet_mdc_config()): the MDC clock must not exceed 2.5 MHz.
 */

#if BOARD_HCLK_FREQUENCY >= 20000000 && BOARD_HCLK_FREQUENCY < 35000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV16
#elif BOARD_HCLK_FREQUENCY >= 35000000 && BOARD_HCLK_FREQUENCY < 60000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV26
#elif BOARD_HCLK_FREQUENCY >= 60000000 && BOARD_HCLK_FREQUENCY < 100000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV42
#elif BOARD_HCLK_FREQUENCY >= 100000000 && BOARD_HCLK_FREQUENCY < 150000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV62
#elif BOARD_HCLK_FREQUENCY >= 150000000 && BOARD_HCLK_FREQUENCY < 250000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV102
#elif BOARD_HCLK_FREQUENCY >= 250000000 && BOARD_HCLK_FREQUENCY < 300000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV124
#elif BOARD_HCLK_FREQUENCY >= 300000000 && BOARD_HCLK_FREQUENCY <= 375000000
#  define ENET_MDC_CLR ENET_MAC_PHY_CTL_CLR_DIV162
#else
#  error "BOARD_HCLK_FREQUENCY not supported by the ENET MDC clock"
#endif

/* Timing *******************************************************************/

/* TX timeout */

#define GD32_TXTIMEOUT    (CONFIG_GD32H7_ENET_TXTIMEOUT * CLK_TCK)

/* PHY reset/configuration delays in milliseconds */

#define PHY_RESET_DELAY   (65)
#define PHY_CONFIG_DELAY  (1000)

/* PHY read/write delays in loop counts */

#define PHY_READ_TIMEOUT  (0x0004ffff)
#define PHY_WRITE_TIMEOUT (0x0004ffff)
#define PHY_RETRY_TIMEOUT (0x0004ffff)

/* Software reset of the MAC in microseconds.  The reset completes only
 * with the RMII reference clock running.
 */

#define ENET_RESET_TIMEOUT (10000)

/* Register values **********************************************************/

/* MAC_CFG bits set up during the MAC initialization or cleared.  The
 * reserved bits keep their reset value.
 */

#define MACCR_CLEAR_BITS \
  (ENET_MAC_CFG_REN | ENET_MAC_CFG_TEN | ENET_MAC_CFG_DFC | \
   ENET_MAC_CFG_BOL_MASK | ENET_MAC_CFG_APCD | ENET_MAC_CFG_RTD | \
   ENET_MAC_CFG_IPFCO | ENET_MAC_CFG_DPM | ENET_MAC_CFG_LBM | \
   ENET_MAC_CFG_ROD | ENET_MAC_CFG_SPD | ENET_MAC_CFG_CSD | \
   ENET_MAC_CFG_IGBS_MASK | ENET_MAC_CFG_JBD | ENET_MAC_CFG_WDD | \
   ENET_MAC_CFG_TFCD)

/* Back-off limit 10, retry disabled, interframe gap 96 bit times.  The
 * duplex mode (DPM) and the speed (SPD) depend on the PHY.
 */

#define MACCR_SET_BITS \
  (ENET_MAC_CFG_BOL_10 | ENET_MAC_CFG_RTD | ENET_MAC_CFG_IGBS(96))

/* MAC_FRMF: perfect destination address filtering, broadcast frames
 * received, control frames blocked except PAUSE.
 */

#define MACFFR_CLEAR_BITS \
  (ENET_MAC_FRMF_PM | ENET_MAC_FRMF_HUF | ENET_MAC_FRMF_HMF | \
   ENET_MAC_FRMF_DAIFLT | ENET_MAC_FRMF_MFD | ENET_MAC_FRMF_BFRMD | \
   ENET_MAC_FRMF_PCFRM_MASK | ENET_MAC_FRMF_SAIFLT | ENET_MAC_FRMF_SAFLT | \
   ENET_MAC_FRMF_HPFLT | ENET_MAC_FRMF_FAR)

#ifdef CONFIG_NET_PROMISCUOUS
#  define MACFFR_SET_BITS (ENET_MAC_FRMF_PCFRM_ALL | ENET_MAC_FRMF_PM)
#else
#  define MACFFR_SET_BITS (ENET_MAC_FRMF_PCFRM_PAUSE)
#endif

/* MAC_FCTL: no flow control, zero-quanta pause disabled */

#define MACFCR_CLEAR_MASK \
  (ENET_MAC_FCTL_FLCBBKPA | ENET_MAC_FCTL_TFCEN | ENET_MAC_FCTL_RFCEN | \
   ENET_MAC_FCTL_UPFDT | ENET_MAC_FCTL_PLTS_MASK | ENET_MAC_FCTL_DZQP | \
   ENET_MAC_FCTL_PTM_MASK)

#define MACFCR_SET_MASK (ENET_MAC_FCTL_PLTS_MINUS4 | ENET_MAC_FCTL_DZQP)

/* DMA_CTL: operate on second frame, store and forward in both directions,
 * frames with TCP/IP checksum errors not dropped (no checksum offload).
 */

#define DMAOMR_CLEAR_MASK \
  (ENET_DMA_CTL_SRE | ENET_DMA_CTL_OSF | ENET_DMA_CTL_RTHC_MASK | \
   ENET_DMA_CTL_FUF | ENET_DMA_CTL_FERF | ENET_DMA_CTL_STE | \
   ENET_DMA_CTL_TTHC_MASK | ENET_DMA_CTL_FTF | ENET_DMA_CTL_TSFD | \
   ENET_DMA_CTL_DAFRF | ENET_DMA_CTL_RSFD | ENET_DMA_CTL_DTCERFD)

#define DMAOMR_SET_MASK \
  (ENET_DMA_CTL_OSF | ENET_DMA_CTL_RTHC_64 | ENET_DMA_CTL_TTHC_64 | \
   ENET_DMA_CTL_TSFD | ENET_DMA_CTL_RSFD | ENET_DMA_CTL_DTCERFD)

/* DMA_BCTL: normal descriptors, 32 beat bursts, RX:TX priority 2:1, fixed
 * and address-aligned bursts.
 */

#define DMABMR_CLEAR_MASK \
  (ENET_DMA_BCTL_SWR | ENET_DMA_BCTL_DAB | ENET_DMA_BCTL_DPSL_MASK | \
   ENET_DMA_BCTL_DFM | ENET_DMA_BCTL_PGBL_MASK | ENET_DMA_BCTL_RTPR_MASK | \
   ENET_DMA_BCTL_FB | ENET_DMA_BCTL_RXDP_MASK | ENET_DMA_BCTL_UIP | \
   ENET_DMA_BCTL_FPBL | ENET_DMA_BCTL_AA | ENET_DMA_BCTL_MB)

#define DMABMR_SET_MASK \
  (ENET_DMA_BCTL_DPSL(0) | ENET_DMA_BCTL_PGBL(32) | \
   ENET_DMA_BCTL_RTPR_2TO1 | ENET_DMA_BCTL_FB | ENET_DMA_BCTL_RXDP(32) | \
   ENET_DMA_BCTL_UIP | ENET_DMA_BCTL_AA)

/* Interrupt bit sets *******************************************************/

/* All interrupts in the normal and abnormal interrupt summary.  The bits
 * of DMA_INTEN are at the same positions as the status bits of DMA_STAT.
 * The early transmit interrupt (ETIE) is excluded from the abnormal set
 * because it causes too many interrupts and is not interesting.
 */

#define ENET_DMAINT_NORMAL \
  (ENET_DMA_INTEN_TIE | ENET_DMA_INTEN_TBUIE | ENET_DMA_INTEN_RIE | \
   ENET_DMA_INTEN_ERIE)

#define ENET_DMAINT_ABNORMAL \
  (ENET_DMA_INTEN_TPSIE | ENET_DMA_INTEN_TJTIE | ENET_DMA_INTEN_ROIE | \
   ENET_DMA_INTEN_TUIE | ENET_DMA_INTEN_RBUIE | ENET_DMA_INTEN_RPSIE | \
   ENET_DMA_INTEN_RWTIE | ENET_DMA_INTEN_FBEIE)

/* Normal receive, transmit, error interrupt enable bit sets */

#define ENET_DMAINT_RECV_ENABLE  (ENET_DMA_INTEN_NIE | ENET_DMA_INTEN_RIE)
#define ENET_DMAINT_XMIT_ENABLE  (ENET_DMA_INTEN_NIE | ENET_DMA_INTEN_TIE)
#define ENET_DMAINT_XMIT_DISABLE (ENET_DMA_INTEN_TIE)

#define ENET_DMAINT_ERROR_ENABLE (ENET_DMA_INTEN_AIE | ENET_DMAINT_ABNORMAL)

/* Index of a descriptor in the ring of its MAC */

#define GD32_RXINDEX(p, desc) ((union gd32_rxdesc_u *)(desc) - (p)->rxtable)
#define GD32_TXINDEX(p, desc) ((union gd32_txdesc_u *)(desc) - (p)->txtable)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Descriptors padded to the D-Cache line size */

union gd32_txdesc_u
{
  uint8_t              pad[DESC_ALIGN_UP(sizeof(struct enet_txdesc_s))];
  struct enet_txdesc_s txdesc;
};

union gd32_rxdesc_u
{
  uint8_t              pad[DESC_ALIGN_UP(sizeof(struct enet_rxdesc_s))];
  struct enet_rxdesc_s rxdesc;
};

/* The fixed hardware of one MAC */

struct gd32_enet_config_s
{
  uint32_t             base;        /* Base address of the registers */
  uint32_t             rcuen;       /* RCU_AHB1EN clock enable bits */
  uint32_t             rcurst;      /* RCU_AHB1RST reset bit */
  uint32_t             physel;      /* SYSCFG_PMCFG RMII select bit */
  uint32_t             pins[9];     /* RMII and MDIO pins */
  uint16_t             irq;         /* MAC interrupt */
  uint8_t              phyaddr;     /* PHY address on the MDIO bus */
  uint8_t              intf;        /* Interface number */
  union gd32_rxdesc_u *rxtable;     /* RX descriptor ring */
  union gd32_txdesc_u *txtable;     /* TX descriptor ring */
};

/* The gd32_enet_s encapsulates all state information for a single
 * hardware interface
 */

struct gd32_enet_s
{
  /* This holds the information visible to the NuttX network */

  struct netdev_lowerhalf_s dev;    /* Interface understood by the network */

  const struct gd32_enet_config_s *config;
  union gd32_rxdesc_u *rxtable;     /* RX descriptor ring */
  union gd32_txdesc_u *txtable;     /* TX descriptor ring */

  uint8_t              ifup    : 1; /* true:ifup false:ifdown */
  uint8_t              mbps100 : 1; /* 100MBps operation (vs 10 MBps) */
  uint8_t              fduplex : 1; /* Full (vs. half) duplex */
  struct wdog_s        txtimeout;   /* TX timeout timer */
  struct work_s        irqwork;     /* Deferred interrupt work */
  mutex_t              lock;        /* Protects the descriptor rings */

  /* Used to track transmit and receive descriptors */

  struct enet_txdesc_s *txhead;     /* Next available TX descriptor */
  struct enet_rxdesc_s *rxhead;     /* Next available RX descriptor */

  struct enet_txdesc_s *txtail;     /* First "in_flight" TX descriptor */
  struct enet_rxdesc_s *rxcurr;     /* First RX descriptor of the segment */
  uint16_t             segments;    /* RX segment count */
  uint16_t             inflight;    /* Number of TX transfers "in_flight" */

  /* The packet of each RX descriptor, and the packet sent by each TX
   * descriptor, held by the descriptor with the last segment.
   */

  netpkt_t            *rxpkt[GD32_ENET_NRXBUF];
  netpkt_t            *txpkt[GD32_ENET_NTXBUF];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Common TX logic */

static netpkt_t *gd32_txrepack(netpkt_t *pkt);
static int  gd32_txiov(netpkt_t *pkt, struct iovec *iov);
static int  gd32_transmit(struct netdev_lowerhalf_s *dev, netpkt_t *pkt);

/* Interrupt handling */

static void gd32_enableint(struct gd32_enet_s *priv, uint32_t ierbit);
static void gd32_disableint(struct gd32_enet_s *priv, uint32_t ierbit);

static void gd32_freesegment(struct gd32_enet_s *priv,
                             struct enet_rxdesc_s *rxfirst, int segments);
static netpkt_t *gd32_rxframe(struct gd32_enet_s *priv,
                              struct enet_rxdesc_s *rxfirst,
                              struct enet_rxdesc_s *rxlast, int segments);
static netpkt_t *gd32_receive(struct netdev_lowerhalf_s *dev);
static int  gd32_freeframe(struct gd32_enet_s *priv);
static int  gd32_txreap(struct gd32_enet_s *priv);
#ifdef CONFIG_NET_NETPOLL
static void gd32_txpoll(struct netdev_lowerhalf_s *dev);
#endif
static void gd32_txdone(struct gd32_enet_s *priv);

static void gd32_interrupt_work(void *arg);
static int  gd32_interrupt(int irq, void *context, void *arg);

/* Watchdog timer expirations */

static void gd32_txtimeout_work(void *arg);
static void gd32_txtimeout_expiry(wdparm_t arg);

/* NuttX callback functions */

static int  gd32_ifup(struct netdev_lowerhalf_s *lower);
static int  gd32_ifdown(struct netdev_lowerhalf_s *lower);
static int  gd32_down(struct gd32_enet_s *priv, bool freerx);

#if defined(CONFIG_NET_MCASTGROUP) || defined(CONFIG_NET_ICMPv6)
static int  gd32_addmac(struct netdev_lowerhalf_s *dev,
                        const uint8_t *mac);
#endif
#ifdef CONFIG_NET_MCASTGROUP
static int  gd32_rmmac(struct netdev_lowerhalf_s *dev,
                       const uint8_t *mac);
#endif
#ifdef CONFIG_NETDEV_IOCTL
static int  gd32_ioctl(struct netdev_lowerhalf_s *dev, int cmd,
                       unsigned long arg);
#endif

/* Descriptor Initialization */

static void gd32_txdescinit(struct gd32_enet_s *priv,
                            union gd32_txdesc_u *txtable);
static int  gd32_rxdescinit(struct gd32_enet_s *priv,
                            union gd32_rxdesc_u *rxtable);

/* PHY Initialization */

#if defined(CONFIG_NETDEV_PHY_IOCTL) && defined(CONFIG_ARCH_PHY_INTERRUPT)
static int  gd32_phyintenable(struct gd32_enet_s *priv);
#endif
#if defined(CONFIG_GD32H7_ENET_AUTONEG) || defined(CONFIG_NETDEV_PHY_IOCTL)
static int  gd32_phyread(struct gd32_enet_s *priv, uint16_t phydevaddr,
                         uint16_t phyregaddr, uint16_t *value);
#endif
static int  gd32_phywrite(struct gd32_enet_s *priv, uint16_t phydevaddr,
                          uint16_t phyregaddr, uint16_t value);
static int  gd32_phyinit(struct gd32_enet_s *priv);

/* MAC/DMA Initialization */

static void gd32_ethgpioconfig(struct gd32_enet_s *priv);
static int  gd32_ethreset(struct gd32_enet_s *priv);
static int  gd32_macconfig(struct gd32_enet_s *priv);
static void gd32_macaddress(struct gd32_enet_s *priv);
static int  gd32_macenable(struct gd32_enet_s *priv);
static int  gd32_ethconfig(struct gd32_enet_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ENET0
static union gd32_rxdesc_u g_enet0_rxtable[GD32_ENET_NRXBUF]
  aligned_data(ENET_DCACHE_LINESIZE);
static union gd32_txdesc_u g_enet0_txtable[GD32_ENET_NTXBUF]
  aligned_data(ENET_DCACHE_LINESIZE);

static const struct gd32_enet_config_s g_enet0_config =
{
  .base    = GD32H7_ENET0_BASE,
  .rcuen   = RCU_AHB1EN_ENET0EN | RCU_AHB1EN_ENET0TXEN |
             RCU_AHB1EN_ENET0RXEN,
  .rcurst  = RCU_AHB1RST_ENET0RST,
  .physel  = SYSCFG_PMCFG_ENET0_PHY_SEL,
  .pins    =
  {
    GPIO_ENET0_MDC, GPIO_ENET0_MDIO, GPIO_ENET0_RMII_REF_CLK,
    GPIO_ENET0_RMII_CRS_DV, GPIO_ENET0_RMII_RXD0, GPIO_ENET0_RMII_RXD1,
    GPIO_ENET0_RMII_TX_EN, GPIO_ENET0_RMII_TXD0, GPIO_ENET0_RMII_TXD1
  },
  .irq     = GD32H7_IRQ_ENET0,
  .phyaddr = CONFIG_GD32H7_ENET0_PHYADDR,
  .intf    = ENET0_INDEX,
  .rxtable = g_enet0_rxtable,
  .txtable = g_enet0_txtable,
};
#endif

#ifdef CONFIG_GD32H7_ENET1
static union gd32_rxdesc_u g_enet1_rxtable[GD32_ENET_NRXBUF]
  aligned_data(ENET_DCACHE_LINESIZE);
static union gd32_txdesc_u g_enet1_txtable[GD32_ENET_NTXBUF]
  aligned_data(ENET_DCACHE_LINESIZE);

static const struct gd32_enet_config_s g_enet1_config =
{
  .base    = GD32H7_ENET1_BASE,
  .rcuen   = RCU_AHB1EN_ENET1EN | RCU_AHB1EN_ENET1TXEN |
             RCU_AHB1EN_ENET1RXEN,
  .rcurst  = RCU_AHB1RST_ENET1RST,
  .physel  = SYSCFG_PMCFG_ENET1_PHY_SEL,
  .pins    =
  {
    GPIO_ENET1_MDC, GPIO_ENET1_MDIO, GPIO_ENET1_RMII_REF_CLK,
    GPIO_ENET1_RMII_CRS_DV, GPIO_ENET1_RMII_RXD0, GPIO_ENET1_RMII_RXD1,
    GPIO_ENET1_RMII_TX_EN, GPIO_ENET1_RMII_TXD0, GPIO_ENET1_RMII_TXD1
  },
  .irq     = GD32H7_IRQ_ENET1,
  .phyaddr = CONFIG_GD32H7_ENET1_PHYADDR,
  .intf    = ENET1_INDEX,
  .rxtable = g_enet1_rxtable,
  .txtable = g_enet1_txtable,
};
#endif

static struct gd32_enet_s g_gd32enet[GD32_NETHERNET];

static const struct netdev_ops_s g_gd32_ops =
{
  .ifup     = gd32_ifup,
  .ifdown   = gd32_ifdown,
  .transmit = gd32_transmit,
  .receive  = gd32_receive,
#ifdef CONFIG_NET_MCASTGROUP
  .addmac   = gd32_addmac,
  .rmmac    = gd32_rmmac,
#endif
#ifdef CONFIG_NETDEV_IOCTL
  .ioctl    = gd32_ioctl,
#endif
#ifdef CONFIG_NET_NETPOLL
  .txpoll   = gd32_txpoll,
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_getreg / gd32_putreg
 *
 * Description:
 *   Read or write a register of the MAC.
 *
 ****************************************************************************/

static inline uint32_t gd32_getreg(struct gd32_enet_s *priv,
                                   uint32_t offset)
{
  return getreg32(priv->config->base + offset);
}

static inline void gd32_putreg(struct gd32_enet_s *priv, uint32_t value,
                               uint32_t offset)
{
  putreg32(value, priv->config->base + offset);
}

/****************************************************************************
 * Function: gd32_txrepack
 *
 * Description:
 *   Copy a packet that has more buffers than a TX frame can use to a new
 *   packet with full buffers.  The old packet is freed on success.
 *
 * Input Parameters:
 *   pkt - The packet to copy
 *
 * Returned Value:
 *   The new packet, or NULL on failure.
 *
 ****************************************************************************/

static netpkt_t *gd32_txrepack(netpkt_t *pkt)
{
  netpkt_t *copy;

  copy = iob_tryalloc(false);
  if (copy == NULL)
    {
      return NULL;
    }

  iob_reserve(copy, CONFIG_NET_LL_GUARDSIZE);
  if (iob_clone_partial(pkt, pkt->io_pktlen, 0, copy, 0, false, false) < 0)
    {
      iob_free_chain(copy);
      return NULL;
    }

  /* The Ethernet header is in front of the data of the first buffer */

  memcpy(IOB_DATA(copy) - ETH_HDRLEN, IOB_DATA(pkt) - ETH_HDRLEN,
         ETH_HDRLEN);
  iob_free_chain(pkt);
  return copy;
}

/****************************************************************************
 * Function: gd32_txiov
 *
 * Description:
 *   Get the buffers of a packet, one for each TX descriptor.
 *
 * Input Parameters:
 *   pkt - The packet
 *   iov - The GD32_ENET_NSEGS buffers
 *
 * Returned Value:
 *   The number of buffers, or -E2BIG if there are more than
 *   GD32_ENET_NSEGS.
 *
 ****************************************************************************/

static int gd32_txiov(netpkt_t *pkt, struct iovec *iov)
{
  int n = 1;

  iov[0].iov_base = IOB_DATA(pkt) - ETH_HDRLEN;
  iov[0].iov_len  = pkt->io_len + ETH_HDRLEN;

  for (pkt = pkt->io_flink; pkt != NULL; pkt = pkt->io_flink)
    {
      if (pkt->io_len == 0)
        {
          continue;
        }

      if (n >= GD32_ENET_NSEGS)
        {
          return -E2BIG;
        }

      iov[n].iov_base = IOB_DATA(pkt);
      iov[n].iov_len  = pkt->io_len;
      n++;
    }

  return n;
}

/****************************************************************************
 * Function: gd32_transmit
 *
 * Description:
 *   NuttX Callback: start the hardware transmission of a packet.  The
 *   buffers of the packet are sent in place, one TX descriptor each.  The
 *   packet is held until the transmission is complete.
 *
 * Input Parameters:
 *   dev - Reference to the lower half driver state structure
 *   pkt - The packet to send
 *
 * Returned Value:
 *   OK on success; a negated errno on failure
 *
 ****************************************************************************/

static int gd32_transmit(struct netdev_lowerhalf_s *dev, netpkt_t *pkt)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;
  struct enet_txdesc_s *txdesc;
  struct enet_txdesc_s *txfirst;
  struct iovec iov[GD32_ENET_NSEGS];
  uint32_t tdes0;
  int nsegs;
  int ret = OK;
  int i;

  /* A packet with too many buffers is copied to full buffers, which
   * need at most GD32_ENET_NSEGS descriptors.
   */

  nsegs = gd32_txiov(pkt, iov);

  nxmutex_lock(&priv->lock);

  if (!priv->ifup)
    {
      ret = -ENETDOWN;
      goto errout;
    }

  /* Free the completed frames, then check that the TX descriptors are
   * free.  If not, -EBUSY: the upper half sends the packet again after
   * netdev_lower_txdone().
   *
   * In a race condition, ENET_TDES0_DAV may be cleared BUT still
   * not available because gd32_freeframe() has not yet run. If
   * gd32_freeframe() has run, the buffer1 pointer (tdes2) will be
   * nullified.
   */

  gd32_freeframe(priv);

  txfirst = priv->txhead;
  txdesc  = txfirst;

  for (i = 0; i < (nsegs < 0 ? GD32_ENET_NSEGS : nsegs); i++)
    {
      if ((txdesc->tdes0 & ENET_TDES0_DAV) != 0 || txdesc->tdes2 != 0)
        {
          ret = -EBUSY;
          goto errout;
        }

      txdesc = (struct enet_txdesc_s *)txdesc->tdes3;
    }

  /* Nothing can fail after the packet is copied: on failure the upper half
   * frees the packet that it passed.
   */

  if (nsegs < 0)
    {
      netpkt_t *copy = gd32_txrepack(pkt);

      if (copy == NULL)
        {
          ret = -ENOMEM;
          goto errout;
        }

      pkt   = copy;
      nsegs = gd32_txiov(pkt, iov);
      DEBUGASSERT(nsegs > 0);

      txdesc = txfirst;
      for (i = 0; i < nsegs; i++)
        {
          txdesc = (struct enet_txdesc_s *)txdesc->tdes3;
        }
    }

  priv->txhead = txdesc;

  ninfo("len: %u nsegs: %d txhead: %p\n",
        netpkt_getdatalen(dev, pkt), nsegs, txfirst);

  /* Set up the descriptors of all segments, but give the first one to the
   * DMA last, so that the DMA never sees an incomplete frame.
   */

  txdesc = txfirst;
  for (i = 0; i < nsegs; i++)
    {
      /* Flush the contents of the TX buffer into physical memory */

      up_clean_dcache((uintptr_t)iov[i].iov_base,
                      (uintptr_t)iov[i].iov_base + iov[i].iov_len);

      tdes0 = ENET_TDES0_TCHM;

      if (i == 0)
        {
          tdes0 |= ENET_TDES0_FSG;
        }

      if (i == nsegs - 1)
        {
          uint32_t txindex = GD32_TXINDEX(priv, txdesc);

          /* This is the last segment.  Hold the packet here and ask for
           * an interrupt when the transfer completes.
           */

          tdes0 |= ENET_TDES0_LSG | ENET_TDES0_INTC;
          priv->txpkt[txindex] = pkt;
        }

      txdesc->tdes1 = iov[i].iov_len;
      txdesc->tdes2 = (uint32_t)iov[i].iov_base;

      if (i > 0)
        {
          tdes0 |= ENET_TDES0_DAV;
        }

      txdesc->tdes0 = tdes0;

      /* Flush the modified TX descriptor into physical memory */

      up_clean_dcache((uintptr_t)txdesc,
                      (uintptr_t)txdesc + sizeof(struct enet_txdesc_s));

      txdesc = (struct enet_txdesc_s *)txdesc->tdes3;
    }

  txfirst->tdes0 |= ENET_TDES0_DAV;
  up_clean_dcache((uintptr_t)txfirst,
                  (uintptr_t)txfirst + sizeof(struct enet_txdesc_s));

  /* If there is no other TX buffer, in flight, then remember the location
   * of the TX descriptor.  This is the location to check for TX done events.
   */

  if (!priv->txtail)
    {
      DEBUGASSERT(priv->inflight == 0);
      priv->txtail = txfirst;
    }

  /* Increment the number of TX transfer in-flight */

  priv->inflight++;

  ninfo("txhead: %p txtail: %p inflight: %d\n",
        priv->txhead, priv->txtail, priv->inflight);

  /* Check if the TX Buffer unavailable flag is set */

  UP_MB();

  if ((gd32_getreg(priv, GD32H7_ENET_DMA_STAT_OFFSET) &
       ENET_DMA_INTEN_TBUIE) != 0)
    {
      /* Clear TX Buffer unavailable flag */

      gd32_putreg(priv, ENET_DMA_INTEN_TBUIE, GD32H7_ENET_DMA_STAT_OFFSET);

      /* Resume DMA transmission */

      gd32_putreg(priv, 0, GD32H7_ENET_DMA_TPEN_OFFSET);
    }

  /* Enable TX interrupts */

  gd32_enableint(priv, ENET_DMA_INTEN_TIE);

  /* Setup the TX timeout watchdog (perhaps restarting the timer) */

  wd_start(&priv->txtimeout, GD32_TXTIMEOUT,
           gd32_txtimeout_expiry, (wdparm_t)priv);

errout:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Function: gd32_enableint
 *
 * Description:
 *   Enable a "normal" interrupt
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Called with priv->lock held.
 *
 ****************************************************************************/

static void gd32_enableint(struct gd32_enet_s *priv,
                             uint32_t ierbit)
{
  uint32_t regval;

  /* Enable the specified "normal" interrupt */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_INTEN_OFFSET);
  regval |= (ENET_DMA_INTEN_NIE | ierbit);
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_INTEN_OFFSET);
}

/****************************************************************************
 * Function: gd32_disableint
 *
 * Description:
 *   Disable a normal interrupt.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Called with priv->lock held.
 *
 ****************************************************************************/

static void gd32_disableint(struct gd32_enet_s *priv,
                             uint32_t ierbit)
{
  uint32_t regval;

  /* Disable the "normal" interrupt */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_INTEN_OFFSET);
  regval &= ~ierbit;

  /* Are all "normal" interrupts now disabled? */

  if ((regval & ENET_DMAINT_NORMAL) == 0)
    {
      /* Yes.. disable normal interrupts */

      regval &= ~ENET_DMA_INTEN_NIE;
    }

  gd32_putreg(priv, regval, GD32H7_ENET_DMA_INTEN_OFFSET);
}

/****************************************************************************
 * Function: gd32_freesegment
 *
 * Description:
 *   The function is called when a frame is received using the DMA receive
 *   interrupt.  It scans the RX descriptors to the received frame.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Called with priv->lock held.
 *
 ****************************************************************************/

static void gd32_freesegment(struct gd32_enet_s *priv,
                              struct enet_rxdesc_s *rxfirst, int segments)
{
  struct enet_rxdesc_s *rxdesc;
  int i;

  ninfo("rxfirst: %p segments: %d\n", rxfirst, segments);

  /* Set OWN bit in RX descriptors.  This gives the buffers back to DMA */

  rxdesc = rxfirst;
  for (i = 0; i < segments; i++)
    {
      rxdesc->rdes0 = ENET_RDES0_DAV;

      /* Write the modified RX descriptor to physical memory */

      up_clean_dcache((uintptr_t)rxdesc,
                      (uintptr_t)rxdesc + sizeof(struct enet_rxdesc_s));

      rxdesc = (struct enet_rxdesc_s *)rxdesc->rdes3;
    }

  /* Reset the segment management logic */

  priv->rxcurr   = NULL;
  priv->segments = 0;

  /* Check if the RX Buffer unavailable flag is set */

  if ((gd32_getreg(priv, GD32H7_ENET_DMA_STAT_OFFSET) &
       ENET_DMA_INTEN_RBUIE) != 0)
    {
      /* Clear RBUS Ethernet DMA flag */

      gd32_putreg(priv, ENET_DMA_INTEN_RBUIE, GD32H7_ENET_DMA_STAT_OFFSET);

      /* Resume DMA reception */

      gd32_putreg(priv, 0, GD32H7_ENET_DMA_RPEN_OFFSET);
    }
}

/****************************************************************************
 * Function: gd32_rxframe
 *
 * Description:
 *   Take the buffers of a received frame from its RX descriptors and give
 *   the descriptors new buffers.  If there are no new buffers, the frame is
 *   dropped and the descriptors keep their buffers.
 *
 * Input Parameters:
 *   priv     - Reference to the driver state structure
 *   rxfirst  - The descriptor of the first segment
 *   rxlast   - The descriptor of the last segment
 *   segments - The number of segments
 *
 * Returned Value:
 *   The packet of the frame, or NULL if it was dropped.
 *
 * Assumptions:
 *   The descriptor ring lock is held.
 *
 ****************************************************************************/

static netpkt_t *gd32_rxframe(struct gd32_enet_s *priv,
                               struct enet_rxdesc_s *rxfirst,
                               struct enet_rxdesc_s *rxlast, int segments)
{
  struct netdev_lowerhalf_s *dev = &priv->dev;
  struct enet_rxdesc_s *rxdesc;
  netpkt_t *newpkt[GD32_ENET_NSEGS];
  netpkt_t *head = NULL;
  netpkt_t *tail = NULL;
  unsigned int remain;
  unsigned int len;
  int i;

  /* Get the Frame Length of the received packet: substruct 4 bytes of the
   * CRC
   */

  len = ((rxlast->rdes0 & ENET_RDES0_FRML_MASK) >>
         ENET_RDES0_FRML_SHIFT) - 4;

  /* Check if the packet is a valid size for the network buffer
   * configuration.  A frame of this size has at most GD32_ENET_NSEGS
   * segments.
   */

  if (len > CONFIG_NET_ETH_PKTSIZE || len < ETH_HDRLEN ||
      segments > GD32_ENET_NSEGS)
    {
      nwarn("WARNING: DROPPED Too big: %u in %d segments\n", len, segments);
      NETDEV_RXERRORS(&dev->netdev);
      gd32_freesegment(priv, rxfirst, segments);
      return NULL;
    }

  for (i = 0; i < segments; i++)
    {
      newpkt[i] = netpkt_alloc(dev, NETPKT_RX);
      if (newpkt[i] == NULL)
        {
          while (i-- > 0)
            {
              netpkt_free(dev, newpkt[i], NETPKT_RX);
            }

          nwarn("WARNING: No free buffer, packet dropped\n");
          NETDEV_RXDROPPED(&dev->netdev);
          gd32_freesegment(priv, rxfirst, segments);

          return NULL;
        }
    }

  /* Link the buffers of the segments.  The last segment can hold the CRC
   * only.
   */

  remain = len;
  rxdesc = rxfirst;

  for (i = 0; i < segments; i++)
    {
      uint32_t rxindex = GD32_RXINDEX(priv, rxdesc);
      netpkt_t *iob = priv->rxpkt[rxindex];
      unsigned int seglen = MIN(remain, GD32_ENET_BUFSIZE);
      uint8_t *buffer;

      /* Force the received data to be re-read from physical memory */

      buffer = netpkt_getdata(dev, iob);
      up_invalidate_dcache((uintptr_t)buffer,
                           (uintptr_t)buffer + GD32_ENET_BUFSIZE);

      /* No cached data of the new buffer may be written over the received
       * data.
       */

      buffer = netpkt_getdata(dev, newpkt[i]);
      up_invalidate_dcache((uintptr_t)buffer,
                           (uintptr_t)buffer + GD32_ENET_BUFSIZE);

      priv->rxpkt[rxindex] = newpkt[i];
      rxdesc->rdes2 = (uint32_t)buffer;

      if (i == 0)
        {
          /* The Ethernet header is in front of the data of the packet */

          iob->io_len    = seglen - ETH_HDRLEN;
          iob->io_pktlen = len - ETH_HDRLEN;
          head           = iob;
          tail           = iob;
        }
      else if (seglen > 0)
        {
          iob->io_offset  = CONFIG_NET_LL_GUARDSIZE - ETH_HDRLEN;
          iob->io_len     = seglen;
          tail->io_flink  = iob;
          tail            = iob;
        }
      else
        {
          netpkt_free(dev, iob, NETPKT_RX);
        }

      remain -= seglen;
      rxdesc  = (struct enet_rxdesc_s *)rxdesc->rdes3;
    }

  /* Give the descriptors with the new buffers back to the DMA */

  gd32_freesegment(priv, rxfirst, segments);
  return head;
}

/****************************************************************************
 * Function: gd32_receive
 *
 * Description:
 *   NuttX Callback: take the next received frame from the RX descriptor
 *   ring.
 *
 *   NOTE: This function will silently discard any packets containing errors.
 *
 * Input Parameters:
 *   dev - Reference to the lower half driver state structure
 *
 * Returned Value:
 *   The received packet, or NULL if there is none.
 *
 ****************************************************************************/

static netpkt_t *gd32_receive(struct netdev_lowerhalf_s *dev)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;
  struct enet_rxdesc_s *rxdesc;
  netpkt_t *pkt = NULL;
  int i;

  nxmutex_lock(&priv->lock);

  ninfo("rxhead: %p rxcurr: %p segments: %d\n",
        priv->rxhead, priv->rxcurr, priv->segments);

  /* Scan descriptors owned by the CPU.  Scan until:
   *
   *   1) We find a descriptor still owned by the DMA,
   *   2) We have examined all of the RX descriptors, or
   *   3) We have a frame.
   */

  rxdesc = priv->rxhead;
  for (i = 0; priv->ifup && pkt == NULL && i < GD32_ENET_NRXBUF; i++)
    {
      struct enet_rxdesc_s *next = (struct enet_rxdesc_s *)rxdesc->rdes3;

      /* Force the RX descriptor to be re-read from physical memory */

      up_invalidate_dcache((uintptr_t)rxdesc,
                           (uintptr_t)rxdesc + sizeof(struct enet_rxdesc_s));

      if ((rxdesc->rdes0 & ENET_RDES0_DAV) != 0)
        {
          break;
        }

      /* Check if this is the first segment in the frame */

      if ((rxdesc->rdes0 & ENET_RDES0_FDES) != 0)
        {
          if (priv->rxcurr != NULL)
            {
              /* Drop the incomplete previous frame */

              gd32_freesegment(priv, priv->rxcurr, priv->segments);
            }

          priv->rxcurr   = rxdesc;
          priv->segments = 1;
        }
      else if (priv->rxcurr == NULL)
        {
          /* A segment without its first segment, drop it */

          gd32_freesegment(priv, rxdesc, 1);
          rxdesc = next;
          continue;
        }
      else
        {
          priv->segments++;
        }

      if ((rxdesc->rdes0 & ENET_RDES0_LDES) == 0)
        {
          /* The frame is longer than the whole ring, drop it */

          if (priv->segments >= GD32_ENET_NRXBUF)
            {
              gd32_freesegment(priv, priv->rxcurr, priv->segments);
            }

          rxdesc = next;
          continue;
        }

      ninfo("rxhead: %p rxcurr: %p segments: %d\n",
            priv->rxhead, priv->rxcurr, priv->segments);

      /* Check if any errors are reported in the frame */

      if ((rxdesc->rdes0 & ENET_RDES0_ERRS) == 0)
        {
          pkt = gd32_rxframe(priv, priv->rxcurr, rxdesc, priv->segments);
        }
      else if ((rxdesc->rdes0 & ENET_RDES0_DERR) != 0)
        {
          /* The ring had no free descriptor for the rest of the frame */

          NETDEV_RXDROPPED(&priv->dev.netdev);
          gd32_freesegment(priv, priv->rxcurr, priv->segments);
        }
      else
        {
          /* Drop the frame that contains the errors, reset the segment
           * scanning logic, and continue scanning with the next frame.
           */

          nerr("ERROR: Dropped, RX descriptor errors: %08" PRIx32 "\n",
               rxdesc->rdes0);
          NETDEV_RXERRORS(&priv->dev.netdev);
          gd32_freesegment(priv, priv->rxcurr, priv->segments);
        }

      rxdesc = next;
    }

  /* Remember where we left off */

  priv->rxhead = rxdesc;

  ninfo("rxhead: %p rxcurr: %p segments: %d pkt: %p\n",
        priv->rxhead, priv->rxcurr, priv->segments, pkt);

  nxmutex_unlock(&priv->lock);
  return pkt;
}

/****************************************************************************
 * Function: gd32_freeframe
 *
 * Description:
 *   Scans the TX descriptors and frees the packets of completed transfers.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   The number of frames freed.
 *
 * Assumptions:
 *   The descriptor ring lock is held.
 *
 ****************************************************************************/

static int gd32_freeframe(struct gd32_enet_s *priv)
{
  struct enet_txdesc_s *txdesc;
  int freed = 0;

  ninfo("txhead: %p txtail: %p inflight: %d\n",
        priv->txhead, priv->txtail, priv->inflight);

  /* Scan for "in-flight" descriptors owned by the CPU */

  txdesc = priv->txtail;
  if (txdesc)
    {
      DEBUGASSERT(priv->inflight > 0);

      /* Force re-reading of the TX descriptor from physical memory */

      up_invalidate_dcache((uintptr_t)txdesc,
                           (uintptr_t)txdesc + sizeof(struct enet_txdesc_s));

      while ((txdesc->tdes0 & ENET_TDES0_DAV) == 0)
        {
          /* There should be a buffer assigned to all in-flight
           * TX descriptors.
           */

          ninfo("txtail: %p tdes0: %08" PRIx32
                " tdes2: %08" PRIx32 " tdes3: %08" PRIx32 "\n",
                txdesc, txdesc->tdes0, txdesc->tdes2, txdesc->tdes3);

          DEBUGASSERT(txdesc->tdes2 != 0);

          /* In any event, make sure that TDES2 is nullified. */

          txdesc->tdes2 = 0;

          /* Flush the modified TX descriptor into physical memory */

          up_clean_dcache((uintptr_t)txdesc,
                          (uintptr_t)txdesc + sizeof(struct enet_txdesc_s));

          /* Check if this is the last segment of a TX frame */

          if ((txdesc->tdes0 & ENET_TDES0_LSG) != 0)
            {
              uint32_t tail = GD32_TXINDEX(priv, txdesc);

              /* Yes.. Free the packet of the frame */

              netpkt_free(&priv->dev, priv->txpkt[tail], NETPKT_TX);
              priv->txpkt[tail] = NULL;
              freed++;

              /* Decrement the number of frames "in-flight". */

              priv->inflight--;

              /* If there are no more frames in-flight, then bail. */

              if (priv->inflight <= 0)
                {
                  priv->txtail   = NULL;
                  priv->inflight = 0;
                  return freed;
                }
            }

          /* Try the next descriptor in the TX chain */

          txdesc = (struct enet_txdesc_s *)txdesc->tdes3;

          /* Force re-reading of the TX descriptor from physical memory */

          up_invalidate_dcache((uintptr_t)txdesc,
                               (uintptr_t)txdesc +
                               sizeof(struct enet_txdesc_s));
        }

      /* We get here if (1) there are still frames "in-flight". Remember
       * where we left off.
       */

      priv->txtail = txdesc;

      ninfo("txhead: %p txtail: %p inflight: %d\n",
            priv->txhead, priv->txtail, priv->inflight);
    }

  return freed;
}

/****************************************************************************
 * Function: gd32_txreap
 *
 * Description:
 *   Free the packets of completed transfers.  The TX timeout is cancelled
 *   and the TX interrupts are disabled when no transfer is pending.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   The number of frames freed.
 *
 ****************************************************************************/

static int gd32_txreap(struct gd32_enet_s *priv)
{
  int freed;

  nxmutex_lock(&priv->lock);

  freed = gd32_freeframe(priv);

  /* If no further xmits are pending, then cancel the TX timeout */

  if (priv->inflight <= 0)
    {
      /* Cancel the TX timeout */

      wd_cancel(&priv->txtimeout);

      /* And disable further TX interrupts. */

      gd32_disableint(priv, ENET_DMA_INTEN_TIE);
    }

  nxmutex_unlock(&priv->lock);
  return freed;
}

/****************************************************************************
 * Function: gd32_txpoll
 *
 * Description:
 *   NuttX Callback: free the packets of completed transfers for netpoll.
 *   It must not block, so it skips the work when the lock is busy: the
 *   holder frees the packets then.
 *
 * Input Parameters:
 *   dev - Reference to the lower half driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_NETPOLL
static void gd32_txpoll(struct netdev_lowerhalf_s *dev)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;

  if (nxmutex_trylock(&priv->lock) == OK)
    {
      gd32_freeframe(priv);
      nxmutex_unlock(&priv->lock);
    }
}
#endif

/****************************************************************************
 * Function: gd32_txdone
 *
 * Description:
 *   An interrupt was received indicating that the last TX packet
 *   transfer(s) are complete.
 *
 * Input Parameters:
 *   priv - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void gd32_txdone(struct gd32_enet_s *priv)
{
  /* Scan the TX descriptor chain, then let the network send again */

  if (gd32_txreap(priv) > 0)
    {
      netdev_lower_txdone(&priv->dev);
    }
}

/****************************************************************************
 * Function: gd32_interrupt_work
 *
 * Description:
 *   Perform interrupt related work from the worker thread
 *
 * Input Parameters:
 *   arg - The argument passed when work_queue() was called.
 *
 * Returned Value:
 *   OK on success
 *
 * Assumptions:
 *   Ethernet interrupts are disabled
 *
 ****************************************************************************/

static void gd32_interrupt_work(void *arg)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)arg;
  uint32_t dmasr;

  DEBUGASSERT(priv);

  /* Process pending Ethernet interrupts */

  /* Get the DMA interrupt status bits (no MAC interrupts are expected) */

  dmasr = gd32_getreg(priv, GD32H7_ENET_DMA_STAT_OFFSET);

  /* Mask only enabled interrupts.  This depends on the fact that the
   * interrupt related bits (0-16) correspond in these two registers.
   */

  dmasr &= gd32_getreg(priv, GD32H7_ENET_DMA_INTEN_OFFSET);

  /* Check if there are pending "normal" interrupts */

  if ((dmasr & ENET_DMA_INTEN_NIE) != 0)
    {
      /* Yes.. Check if we received an incoming packet, if so, let the
       * upper half take it
       */

      if ((dmasr & ENET_DMA_INTEN_RIE) != 0)
        {
          /* Clear the pending receive interrupt */

          gd32_putreg(priv, ENET_DMA_INTEN_RIE, GD32H7_ENET_DMA_STAT_OFFSET);

          /* Handle the received package */

          netdev_lower_rxready(&priv->dev);
        }

      /* Check if a packet transmission just completed.  If so, call
       * gd32_txdone(). This may disable further TX interrupts if there
       * are no pending transmissions.
       */

      if ((dmasr & ENET_DMA_INTEN_TIE) != 0)
        {
          /* Clear the pending receive interrupt */

          gd32_putreg(priv, ENET_DMA_INTEN_TIE, GD32H7_ENET_DMA_STAT_OFFSET);

          /* Check if there are pending transmissions */

          gd32_txdone(priv);
        }

      /* Clear the pending normal summary interrupt */

      gd32_putreg(priv, ENET_DMA_INTEN_NIE, GD32H7_ENET_DMA_STAT_OFFSET);
    }

  /* Check if there are pending "abnormal" interrupts */

  if ((dmasr & ENET_DMA_INTEN_AIE) != 0)
    {
      /* Just let the user know what happened */

      nerr("ERROR: Abnormal event(s): %08" PRIx32 "\n", dmasr);

      /* Clear all pending abnormal events */

      gd32_putreg(priv, ENET_DMAINT_ABNORMAL, GD32H7_ENET_DMA_STAT_OFFSET);

      /* Clear the pending abnormal summary interrupt */

      gd32_putreg(priv, ENET_DMA_INTEN_AIE, GD32H7_ENET_DMA_STAT_OFFSET);

      /* In case of any error that stops the DMA, reset the MAC. */

      if (dmasr & (ENET_DMA_INTEN_FBEIE | ENET_DMA_INTEN_RPSIE |
          ENET_DMA_INTEN_TJTIE | ENET_DMA_INTEN_TPSIE))
        {
          /* The DMA does not recover from these errors without
           * a reset of the MAC.  The scheduled job takes the
           * interface down and up again.
           */

          work_queue(ETHWORK, &priv->irqwork, gd32_txtimeout_work, priv, 0);

          /* Interrupts need to remain disabled, no other
           * processing will take place. After reset
           * everything will be restored.
           */

          return;
        }
    }

  /* Re-enable Ethernet interrupts at the NVIC */

  up_enable_irq(priv->config->irq);
}

/****************************************************************************
 * Function: gd32_interrupt
 *
 * Description:
 *   Hardware interrupt handler
 *
 * Input Parameters:
 *   irq     - Number of the IRQ that generated the interrupt
 *   context - Interrupt register state save info (architecture-specific)
 *
 * Returned Value:
 *   OK on success
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_interrupt(int irq, void *context, void *arg)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)arg;
  uint32_t dmasr;

  /* Get the DMA interrupt status bits (no MAC interrupts are expected) */

  dmasr = gd32_getreg(priv, GD32H7_ENET_DMA_STAT_OFFSET);
  if (dmasr != 0)
    {
      /* Disable further Ethernet interrupts.  Because Ethernet interrupts
       * are also disabled if the TX timeout event occurs, there can be no
       * race condition here.
       */

      up_disable_irq(priv->config->irq);

      /* Check if a packet transmission just completed. */

      if ((dmasr & ENET_DMA_INTEN_TIE) != 0)
        {
          /* If a TX transfer just completed, then cancel the TX timeout so
           * there will be no race condition between any subsequent timeout
           * expiration and the deferred interrupt processing.
           */

          wd_cancel(&priv->txtimeout);
        }

      /* Schedule to perform the interrupt processing on the worker thread. */

      work_queue(ETHWORK, &priv->irqwork, gd32_interrupt_work, priv, 0);
    }

  return OK;
}

/****************************************************************************
 * Function: gd32_txtimeout_work
 *
 * Description:
 *   Perform TX timeout related work from the worker thread
 *
 * Input Parameters:
 *   arg - The argument passed when work_queue() as called.
 *
 * Returned Value:
 *   OK on success
 *
 * Assumptions:
 *   Ethernet interrupts are disabled
 *
 ****************************************************************************/

static void gd32_txtimeout_work(void *arg)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)arg;

  /* Reset the hardware.  Just take the interface down, then back up again.
   * The TX packets are freed, the RX packets are kept for the descriptors.
   */

  NETDEV_TXTIMEOUTS(&priv->dev.netdev);
  if (priv->ifup)
    {
      gd32_down(priv, false);
      if (gd32_ifup(&priv->dev) < 0)
        {
          nerr("ERROR: Failed to bring the interface up again\n");
        }

      /* Then let the network send again */

      netdev_lower_txdone(&priv->dev);
    }
}

/****************************************************************************
 * Function: gd32_txtimeout_expiry
 *
 * Description:
 *   Our TX watchdog timed out.  Called from the timer interrupt handler.
 *   The last TX never completed.  Reset the hardware and start again.
 *
 * Input Parameters:
 *   arg  - The argument
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Global interrupts are disabled by the watchdog logic.
 *
 ****************************************************************************/

static void gd32_txtimeout_expiry(wdparm_t arg)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)arg;

  nerr("ERROR: Timeout!\n");

  /* Disable further Ethernet interrupts.  This will prevent some race
   * conditions with interrupt work.  There is still a potential race
   * condition with interrupt work that is already queued and in progress.
   *
   * Interrupts will be re-enabled when gd32_ifup() is called.
   */

  up_disable_irq(priv->config->irq);

  /* Schedule to perform the TX timeout processing on the worker thread,
   * perhaps canceling any pending IRQ processing.
   */

  work_queue(ETHWORK, &priv->irqwork, gd32_txtimeout_work, priv, 0);
}

/****************************************************************************
 * Function: gd32_ifup
 *
 * Description:
 *   NuttX Callback: Bring up the Ethernet interface when an IP address is
 *   provided
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   Zero is returned on success; a negated errno value is returned on any
 *   failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_ifup(struct netdev_lowerhalf_s *lower)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)lower;
  struct net_driver_s *dev = &priv->dev.netdev;
  int ret;

#ifdef CONFIG_NET_IPv4
  ninfo("Bringing up: %u.%u.%u.%u\n",
        ip4_addr1(dev->d_ipaddr), ip4_addr2(dev->d_ipaddr),
        ip4_addr3(dev->d_ipaddr), ip4_addr4(dev->d_ipaddr));
#endif
#ifdef CONFIG_NET_IPv6
  ninfo("Bringing up: %04x:%04x:%04x:%04x:%04x:%04x:%04x:%04x\n",
        dev->d_ipv6addr[0], dev->d_ipv6addr[1], dev->d_ipv6addr[2],
        dev->d_ipv6addr[3], dev->d_ipv6addr[4], dev->d_ipv6addr[5],
        dev->d_ipv6addr[6], dev->d_ipv6addr[7]);
#endif

  /* Configure the Ethernet interface for DMA operation. */

  nxmutex_lock(&priv->lock);
  ret = gd32_ethconfig(priv);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

  /* Enable the Ethernet interrupt */

  priv->ifup = true;
  up_enable_irq(priv->config->irq);
  nxmutex_unlock(&priv->lock);

  netdev_lower_carrier_on(lower);
  return OK;
}

/****************************************************************************
 * Function: gd32_down
 *
 * Description:
 *   Reset the hardware and free the TX packets.  The RX packets are freed
 *   only if freerx is true, so that a reset does not need free IOBs to
 *   bring the interface up again.
 *
 * Input Parameters:
 *   priv   - Reference to the driver state structure
 *   freerx - Free the RX packets too
 *
 * Returned Value:
 *   Returns zero on success; a negated errno value is returned on any
 *   failure.
 *
 ****************************************************************************/

static int gd32_down(struct gd32_enet_s *priv, bool freerx)
{
  struct netdev_lowerhalf_s *lower = &priv->dev;
  irqstate_t flags;
  int ret = OK;
  int i;

  ninfo("Taking the network down\n");

  /* Disable the Ethernet interrupt */

  nxmutex_lock(&priv->lock);
  flags = enter_critical_section();
  up_disable_irq(priv->config->irq);

  /* Cancel the TX timeout timers */

  wd_cancel(&priv->txtimeout);

  /* Put the EMAC in its reset, non-operational state.  This should be
   * a known configuration that will guarantee the gd32_ifup() always
   * successfully brings the interface back up.
   */

  ret = gd32_ethreset(priv);
  if (ret < 0)
    {
      nerr("ERROR: gd32_ethreset failed (timeout), "
           "still assuming it's going down.\n");
    }

  /* Mark the device "down" */

  priv->ifup = false;
  leave_critical_section(flags);

  /* Free the packets held by the descriptors */

  for (i = 0; i < GD32_ENET_NTXBUF; i++)
    {
      if (priv->txpkt[i] != NULL)
        {
          netpkt_free(lower, priv->txpkt[i], NETPKT_TX);
          priv->txpkt[i] = NULL;
        }
    }

  for (i = 0; freerx && i < GD32_ENET_NRXBUF; i++)
    {
      if (priv->rxpkt[i] != NULL)
        {
          netpkt_free(lower, priv->rxpkt[i], NETPKT_RX);
          priv->rxpkt[i] = NULL;
        }
    }

  nxmutex_unlock(&priv->lock);

  netdev_lower_carrier_off(lower);
  return ret;
}

/****************************************************************************
 * Function: gd32_ifdown
 *
 * Description:
 *   NuttX Callback: Stop the interface.
 *
 * Input Parameters:
 *   lower - Reference to the lower half driver state structure
 *
 * Returned Value:
 *   Returns zero on success; a negated errno value is returned on any
 *   failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_ifdown(struct netdev_lowerhalf_s *lower)
{
  return gd32_down((struct gd32_enet_s *)lower, true);
}

/****************************************************************************
 * Function: gd32_calcethcrc
 *
 * Description:
 *   Function to calculate the CRC used by the MAC to check an ethernet frame
 *
 * Input Parameters:
 *   data   - the data to be checked
 *   length - length of the data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

#if defined(CONFIG_NET_MCASTGROUP) || defined(CONFIG_NET_ICMPv6)
static uint32_t gd32_calcethcrc(const uint8_t *data, size_t length)
{
  uint32_t crc = 0xffffffff;
  size_t i;
  int j;

  for (i = 0; i < length; i++)
    {
      for (j = 0; j < 8; j++)
        {
          if (((crc >> 31) ^ (data[i] >> j)) & 0x01)
            {
              /* x^26+x^23+x^22+x^16+x^12+x^11+x^10+x^8+x^7+x^5+x^4+x^2+x+1 */

              crc = (crc << 1) ^ 0x04c11db7;
            }
          else
            {
              crc = crc << 1;
            }
        }
    }

  return ~crc;
}
#endif

/****************************************************************************
 * Function: gd32_addmac
 *
 * Description:
 *   NuttX Callback: Add the specified MAC address to the hardware multicast
 *   address filtering
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *   mac  - The MAC address to be added
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

#if defined(CONFIG_NET_MCASTGROUP) || defined(CONFIG_NET_ICMPv6)
static int gd32_addmac(struct netdev_lowerhalf_s *dev, const uint8_t *mac)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;
  uint32_t crc;
  uint32_t hashindex;
  uint32_t temp;
  uint32_t registeraddress;

  ninfo("MAC: %02x:%02x:%02x:%02x:%02x:%02x\n",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  /* Add the MAC address to the hardware multicast hash table */

  crc = gd32_calcethcrc(mac, 6);

  hashindex = (crc >> 26) & 0x3f;

  if (hashindex > 31)
    {
      registeraddress = GD32H7_ENET_MAC_HLH_OFFSET;
      hashindex -= 32;
    }
  else
    {
      registeraddress = GD32H7_ENET_MAC_HLL_OFFSET;
    }

  temp = gd32_getreg(priv, registeraddress);
  temp |= 1 << hashindex;
  gd32_putreg(priv, temp, registeraddress);

  temp = gd32_getreg(priv, GD32H7_ENET_MAC_FRMF_OFFSET);
  temp |= (ENET_MAC_FRMF_HMF | ENET_MAC_FRMF_HPFLT);
  gd32_putreg(priv, temp, GD32H7_ENET_MAC_FRMF_OFFSET);

  return OK;
}
#endif /* CONFIG_NET_MCASTGROUP || CONFIG_NET_ICMPv6 */

/****************************************************************************
 * Function: gd32_rmmac
 *
 * Description:
 *   NuttX Callback: Remove the specified MAC address from the hardware
 *   multicast address filtering
 *
 * Input Parameters:
 *   dev  - Reference to the NuttX driver state structure
 *   mac  - The MAC address to be removed
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

#ifdef CONFIG_NET_MCASTGROUP
static int gd32_rmmac(struct netdev_lowerhalf_s *dev, const uint8_t *mac)
{
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;
  uint32_t crc;
  uint32_t hashindex;
  uint32_t temp;
  uint32_t registeraddress;

  ninfo("MAC: %02x:%02x:%02x:%02x:%02x:%02x\n",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  /* Remove the MAC address to the hardware multicast hash table */

  crc = gd32_calcethcrc(mac, 6);

  hashindex = (crc >> 26) & 0x3f;

  if (hashindex > 31)
    {
      registeraddress = GD32H7_ENET_MAC_HLH_OFFSET;
      hashindex -= 32;
    }
  else
    {
      registeraddress = GD32H7_ENET_MAC_HLL_OFFSET;
    }

  temp = gd32_getreg(priv, registeraddress);
  temp &= ~(1 << hashindex);
  gd32_putreg(priv, temp, registeraddress);

  /* If there is no address registered any more, delete multicast filtering */

  if (gd32_getreg(priv, GD32H7_ENET_MAC_HLH_OFFSET) == 0 &&
      gd32_getreg(priv, GD32H7_ENET_MAC_HLL_OFFSET) == 0)
    {
      temp = gd32_getreg(priv, GD32H7_ENET_MAC_FRMF_OFFSET);
      temp &= ~(ENET_MAC_FRMF_HMF | ENET_MAC_FRMF_HPFLT);
      gd32_putreg(priv, temp, GD32H7_ENET_MAC_FRMF_OFFSET);
    }

  return OK;
}
#endif

/****************************************************************************
 * Function: gd32_txdescinit
 *
 * Description:
 *   Initializes the DMA TX descriptors in chain mode.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

static void gd32_txdescinit(struct gd32_enet_s *priv,
                             union gd32_txdesc_u *txtable)
{
  struct enet_txdesc_s *txdesc;
  int i;

  /* priv->txhead point to the first, available TX descriptor in the chain.
   * Set the priv->txhead pointer to the first descriptor in the table.
   */

  priv->txhead = &txtable[0].txdesc;

  /* priv->txtail will point to the first segment of the oldest pending
   * "in-flight" TX transfer.  NULL means that there are no active TX
   * transfers.
   */

  priv->txtail   = NULL;
  priv->inflight = 0;

  /* Initialize each TX descriptor */

  for (i = 0; i < GD32_ENET_NTXBUF; i++)
    {
      txdesc = &txtable[i].txdesc;

      /* Set Second Address Chained bit */

      txdesc->tdes0 = ENET_TDES0_TCHM;

      /* Clear Buffer1 address pointer (buffers will be assigned as they
       * are used)
       */

      txdesc->tdes2 = 0;

      /* Initialize the next descriptor with
       * the Next Descriptor Polling Enable
       */

      if (i < (GD32_ENET_NTXBUF - 1))
        {
          /* Set next descriptor address register with next descriptor base
           * address
           */

          txdesc->tdes3 = (uint32_t)&txtable[i + 1].txdesc;
        }
      else
        {
          /* For last descriptor, set next descriptor address register equal
           * to the first descriptor base address
           */

          txdesc->tdes3 = (uint32_t)&txtable[0].txdesc;
        }
    }

  /* Flush all of the initialized TX descriptors to physical memory */

  up_clean_dcache((uintptr_t)txtable,
                  (uintptr_t)&txtable[GD32_ENET_NTXBUF]);

  /* Set Transmit Descriptor List Address Register */

  gd32_putreg(priv, (uint32_t)&txtable[0].txdesc,
              GD32H7_ENET_DMA_TDTADDR_OFFSET);
}

/****************************************************************************
 * Function: gd32_rxdescinit
 *
 * Description:
 *   Initializes the DMA RX descriptors in chain mode.
 *
 * Input Parameters:
 *   priv  - Reference to the driver state structure
 *
 * Returned Value:
 *   Zero on success; -ENOMEM if no IOB is free.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_rxdescinit(struct gd32_enet_s *priv,
                            union gd32_rxdesc_u *rxtable)
{
  struct enet_rxdesc_s *rxdesc;
  int i;

  /* priv->rxhead will point to the first,  RX descriptor in the chain.
   * This will be where we receive the first incomplete frame.
   */

  priv->rxhead = &rxtable[0].rxdesc;

  /* If we accumulate the frame in segments, priv->rxcurr points to the
   * RX descriptor of the first segment in the current TX frame.
   */

  priv->rxcurr   = NULL;
  priv->segments = 0;

  /* Initialize each TX descriptor */

  for (i = 0; i < GD32_ENET_NRXBUF; i++)
    {
      uint8_t *buffer;

      rxdesc = &rxtable[i].rxdesc;

      /* Each descriptor owns one packet */

      if (priv->rxpkt[i] == NULL)
        {
          priv->rxpkt[i] = netpkt_alloc(&priv->dev, NETPKT_RX);
          if (priv->rxpkt[i] == NULL)
            {
              nerr("ERROR: No RX buffers\n");
              return -ENOMEM;
            }
        }

      /* No cached data may be written over the received data */

      buffer = netpkt_getdata(&priv->dev, priv->rxpkt[i]);
      up_invalidate_dcache((uintptr_t)buffer,
                           (uintptr_t)buffer + GD32_ENET_BUFSIZE);

      /* Set Own bit of the RX descriptor rdes0 */

      rxdesc->rdes0 = ENET_RDES0_DAV;

      /* Set Buffer1 size and Second Address Chained bit and enabled DMA
       * RX desc receive interrupt
       */

      rxdesc->rdes1 = ENET_RDES1_RCHM | (uint32_t)GD32_ENET_BUFSIZE;

      /* Set Buffer1 address pointer */

      rxdesc->rdes2 = (uint32_t)buffer;

      /* Initialize the next descriptor with
       * the Next Descriptor Polling Enable
       */

      if (i < (GD32_ENET_NRXBUF - 1))
        {
          /* Set next descriptor address register with next descriptor base
           * address
           */

          rxdesc->rdes3 = (uint32_t)&rxtable[i + 1].rxdesc;
        }
      else
        {
          /* For last descriptor, set next descriptor address register equal
           * to the first descriptor base address
           */

          rxdesc->rdes3 = (uint32_t)&rxtable[0].rxdesc;
        }
    }

  /* Flush all of the initialized RX descriptors to physical memory */

  up_clean_dcache((uintptr_t)rxtable,
                  (uintptr_t)&rxtable[GD32_ENET_NRXBUF]);

  /* Set Receive Descriptor List Address Register */

  gd32_putreg(priv, (uint32_t)&rxtable[0].rxdesc,
              GD32H7_ENET_DMA_RDTADDR_OFFSET);
  return OK;
}

/****************************************************************************
 * Function: gd32_ioctl
 *
 * Description:
 *  Executes the SIOCxMIIxxx command and responds using the request struct
 *  that must be provided as its 2nd parameter.
 *
 *  When called with SIOCGMIIPHY it will get the PHY address for the device
 *  and write it to the req->phy_id field of the request struct.
 *
 *  When called with SIOCGMIIREG it will read a register of the PHY that is
 *  specified using the req->reg_no struct field and then write its output
 *  to the req->val_out field.
 *
 *  When called with SIOCSMIIREG it will write to a register of the PHY that
 *  is specified using the req->reg_no struct field and use req->val_in as
 *  its input.
 *
 * Input Parameters:
 *   dev - Ethernet device structure
 *   cmd - SIOCxMIIxxx command code
 *   arg - Request structure also used to return values
 *
 * Returned Value: Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_IOCTL
static int gd32_ioctl(struct netdev_lowerhalf_s *dev, int cmd,
                       unsigned long arg)
{
#ifdef CONFIG_NETDEV_PHY_IOCTL
  struct gd32_enet_s *priv = (struct gd32_enet_s *)dev;
#endif
  int ret;

  switch (cmd)
    {
#ifdef CONFIG_NETDEV_PHY_IOCTL
#ifdef CONFIG_ARCH_PHY_INTERRUPT
      case SIOCMIINOTIFY: /* Set up for PHY event notifications */
        {
          struct mii_ioctl_notify_s *req =
        (struct mii_ioctl_notify_s *)((uintptr_t)arg);

          ret = phy_notify_subscribe(dev->netdev.d_ifname, req->pid,
                                     &req->event);
          if (ret == OK)
            {
              /* Enable PHY link up/down interrupts */

              ret = gd32_phyintenable(priv);
            }
        }
        break;
#endif

      case SIOCGMIIPHY: /* Get MII PHY address */
        {
          struct mii_ioctl_data_s *req =
        (struct mii_ioctl_data_s *)((uintptr_t)arg);

          req->phy_id = priv->config->phyaddr;
          ret = OK;
        }
        break;

      case SIOCGMIIREG: /* Get register from MII PHY */
        {
          struct mii_ioctl_data_s *req =
        (struct mii_ioctl_data_s *)((uintptr_t)arg);

          ret = gd32_phyread(priv, req->phy_id, req->reg_num, &req->val_out);
        }
        break;

      case SIOCSMIIREG: /* Set register in MII PHY */
        {
          struct mii_ioctl_data_s *req =
        (struct mii_ioctl_data_s *)((uintptr_t)arg);

          ret = gd32_phywrite(priv, req->phy_id, req->reg_num, req->val_in);
        }
        break;
#endif /* CONFIG_NETDEV_PHY_IOCTL */

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}
#endif /* CONFIG_NETDEV_IOCTL */

/****************************************************************************
 * Function: gd32_phyintenable
 *
 * Description:
 *  Enable link up/down PHY interrupts.  The interrupt protocol is like this:
 *
 *  - Interrupt status is cleared when the interrupt is enabled.
 *  - Interrupt occurs.  Interrupt is disabled (at the processor level) when
 *    is received.
 *  - Interrupt status is cleared when the interrupt is re-enabled.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno (-ETIMEDOUT) on failure.
 *
 ****************************************************************************/

#if defined(CONFIG_NETDEV_PHY_IOCTL) && defined(CONFIG_ARCH_PHY_INTERRUPT)
static int gd32_phyintenable(struct gd32_enet_s *priv)
{
  uint16_t phyval;
  int ret;

  ret = gd32_phyread(priv, priv->config->phyaddr, MII_INT_REG, &phyval);
  if (ret == OK)
    {
      /* Enable link up/down interrupts */

#ifdef CONFIG_ETH0_PHY_DP83848C
      ret = gd32_phywrite(priv, priv->config->phyaddr, MII_DP83848C_MICR,
                           MII_DP83848C_INT_EN | MII_DP83848C_INT_OEN);
#endif
      ret = gd32_phywrite(priv, priv->config->phyaddr, MII_INT_REG,
                           (phyval & ~MII_INT_CLREN) | MII_INT_SETEN);
    }

  return ret;
}
#endif

/****************************************************************************
 * Function: gd32_phyread
 *
 * Description:
 *  Read a PHY register.
 *
 * Input Parameters:
 *   phydevaddr - The PHY device address
 *   phyregaddr - The PHY register address
 *   value - The location to return the 16-bit PHY register value.
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_ENET_AUTONEG) || defined(CONFIG_NETDEV_PHY_IOCTL)
static int gd32_phyread(struct gd32_enet_s *priv, uint16_t phydevaddr,
                        uint16_t phyregaddr, uint16_t *value)
{
  volatile uint32_t timeout;
  uint32_t regval;

  regval = gd32_getreg(priv, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Clear the busy bit before accessing the MAC_PHY_CTL register. */

  regval &= ~ENET_MAC_PHY_CTL_PB;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Configure the MAC_PHY_CTL register,
   * preserving the MDC clock range CLR[2:0]
   */

  regval &= ENET_MAC_PHY_CTL_CLR_MASK;

  /* Set the PHY device address, PHY register address, and set the busy bit.
   * the ENET_MAC_PHY_CTL_PW is clear, indicating a read operation.
   */

  regval |= (phydevaddr << ENET_MAC_PHY_CTL_PA_SHIFT) &
            ENET_MAC_PHY_CTL_PA_MASK;
  regval |= (phyregaddr << ENET_MAC_PHY_CTL_PR_SHIFT) &
            ENET_MAC_PHY_CTL_PR_MASK;
  regval |= ENET_MAC_PHY_CTL_PB;

  gd32_putreg(priv, regval, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Wait for the transfer to complete */

  for (timeout = 0; timeout < PHY_READ_TIMEOUT; timeout++)
    {
      if ((gd32_getreg(priv, GD32H7_ENET_MAC_PHY_CTL_OFFSET) &
           ENET_MAC_PHY_CTL_PB) == 0)
        {
          *value = (uint16_t)gd32_getreg(priv,
                                         GD32H7_ENET_MAC_PHY_DATA_OFFSET);
          return OK;
        }
    }

  nerr("ERROR: MII transfer timed out: phydevaddr: %04x phyregaddr: %04x\n",
       phydevaddr, phyregaddr);

  return -ETIMEDOUT;
}
#endif

/****************************************************************************
 * Function: gd32_phywrite
 *
 * Description:
 *  Write to a PHY register.
 *
 * Input Parameters:
 *   phydevaddr - The PHY device address
 *   phyregaddr - The PHY register address
 *   value - The 16-bit value to write to the PHY register value.
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_phywrite(struct gd32_enet_s *priv, uint16_t phydevaddr,
                         uint16_t phyregaddr, uint16_t value)
{
  volatile uint32_t timeout;
  uint32_t regval;

  regval = gd32_getreg(priv, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Clear the busy bit before accessing the MAC_PHY_CTL register. */

  regval &= ~ENET_MAC_PHY_CTL_PB;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Configure the MAC_PHY_CTL register,
   * preserving the MDC clock range CLR[2:0]
   */

  regval &= ENET_MAC_PHY_CTL_CLR_MASK;

  /* Set the PHY device address, PHY register address, and set the busy bit.
   * the ENET_MAC_PHY_CTL_PW is set, indicating a write operation.
   */

  regval |= (phydevaddr << ENET_MAC_PHY_CTL_PA_SHIFT) &
            ENET_MAC_PHY_CTL_PA_MASK;
  regval |= (phyregaddr << ENET_MAC_PHY_CTL_PR_SHIFT) &
            ENET_MAC_PHY_CTL_PR_MASK;
  regval |= (ENET_MAC_PHY_CTL_PB | ENET_MAC_PHY_CTL_PW);

  /* Write the value into the MAC_PHY_DATA register before setting the new
   * MAC_PHY_CTL register value.
   */

  gd32_putreg(priv, value, GD32H7_ENET_MAC_PHY_DATA_OFFSET);
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Wait for the transfer to complete */

  for (timeout = 0; timeout < PHY_WRITE_TIMEOUT; timeout++)
    {
      if ((gd32_getreg(priv, GD32H7_ENET_MAC_PHY_CTL_OFFSET) &
           ENET_MAC_PHY_CTL_PB) == 0)
        {
          return OK;
        }
    }

  nerr("ERROR: MII transfer timed out: "
       "phydevaddr: %04x phyregaddr: %04x value: %04x\n",
       phydevaddr, phyregaddr, value);

  return -ETIMEDOUT;
}

/****************************************************************************
 * Function: gd32_phyinit
 *
 * Description:
 *  Configure the PHY and determine the link speed/duplex.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_phyinit(struct gd32_enet_s *priv)
{
#ifdef CONFIG_GD32H7_ENET_AUTONEG
  volatile uint32_t timeout;
#endif

  uint32_t regval;
  uint16_t phyval;
  int ret;

  /* Assume 10MBps and half duplex */

  priv->mbps100 = 0;
  priv->fduplex = 0;

  /* Setup up PHY clocking by setting the CLR field of MAC_PHY_CTL */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_PHY_CTL_OFFSET);
  regval &= ~ENET_MAC_PHY_CTL_CLR_MASK;
  regval |= ENET_MDC_CLR;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_PHY_CTL_OFFSET);

  /* Put the PHY in reset mode */

  ret = gd32_phywrite(priv, priv->config->phyaddr, MII_MCR, MII_MCR_RESET);
  if (ret < 0)
    {
      nerr("ERROR: Failed to reset the PHY: %d\n", ret);
      return ret;
    }

  up_mdelay(PHY_RESET_DELAY);

  /* Perform any necessary, board-specific PHY initialization */

#ifdef CONFIG_GD32H7_ENET_PHYINIT
  ret = gd32_phy_boardinitialize(priv->config->intf);
  if (ret < 0)
    {
      nerr("ERROR: Failed to initialize the PHY: %d\n", ret);
      return ret;
    }
#endif

  /* Perform auto-negotiation if so configured */

#ifdef CONFIG_GD32H7_ENET_AUTONEG
  /* Wait for link status */

  for (timeout = 0; timeout < PHY_RETRY_TIMEOUT; timeout++)
    {
      ret = gd32_phyread(priv, priv->config->phyaddr, MII_MSR, &phyval);
      if (ret < 0)
        {
          nerr("ERROR: Failed to read the PHY MSR: %d\n", ret);
          return ret;
        }
      else if ((phyval & MII_MSR_LINKSTATUS) != 0)
        {
          break;
        }
    }

  if (timeout >= PHY_RETRY_TIMEOUT)
    {
      nerr("ERROR: Timed out waiting for link status: %04x\n", phyval);
      return -ETIMEDOUT;
    }

  /* Enable auto-negotiation */

  ret = gd32_phywrite(priv, priv->config->phyaddr, MII_MCR,
                      MII_MCR_ANENABLE);
  if (ret < 0)
    {
      nerr("ERROR: Failed to enable auto-negotiation: %d\n", ret);
      return ret;
    }

  /* Wait until auto-negotiation completes */

  for (timeout = 0; timeout < PHY_RETRY_TIMEOUT; timeout++)
    {
      ret = gd32_phyread(priv, priv->config->phyaddr, MII_MSR, &phyval);
      if (ret < 0)
        {
          nerr("ERROR: Failed to read the PHY MSR: %d\n", ret);
          return ret;
        }
      else if ((phyval & MII_MSR_ANEGCOMPLETE) != 0)
        {
          break;
        }
    }

  if (timeout >= PHY_RETRY_TIMEOUT)
    {
      nerr("ERROR: Timed out waiting for auto-negotiation\n");
      return -ETIMEDOUT;
    }

  /* Read the result of the auto-negotiation from the PHY-specific register */

  ret = gd32_phyread(priv, priv->config->phyaddr, CONFIG_GD32H7_PHYSR,
                     &phyval);
  if (ret < 0)
    {
      nerr("ERROR: Failed to read PHY status register\n");
      return ret;
    }

  /* Remember the selected speed and duplex modes */

  ninfo("PHYSR[%d]: %04x\n", CONFIG_GD32H7_PHYSR, phyval);

  /* Different PHYs present speed and mode information in different ways.
   * IF This CONFIG_GD32H7_PHYSR_ALTCONFIG is selected, this indicates that
   * the PHY represents speed and mode information are combined, for example,
   * with separate bits for 10HD, 100HD, 10FD and 100FD.
   */

#ifdef CONFIG_GD32H7_PHYSR_ALTCONFIG
  switch (phyval & CONFIG_GD32H7_PHYSR_ALTMODE)
    {
      default:
      case CONFIG_GD32H7_PHYSR_10HD:
        priv->fduplex = 0;
        priv->mbps100 = 0;
        break;

      case CONFIG_GD32H7_PHYSR_100HD:
        priv->fduplex = 0;
        priv->mbps100 = 1;
        break;

      case CONFIG_GD32H7_PHYSR_10FD:
        priv->fduplex = 1;
        priv->mbps100 = 0;
        break;

      case CONFIG_GD32H7_PHYSR_100FD:
        priv->fduplex = 1;
        priv->mbps100 = 1;
        break;
    }

  /* Different PHYs present speed and mode information in different ways.
   * Some will present separate information for speed and mode (this is the
   * default). Those PHYs, for example, may provide a 10/100 Mbps indication
   * and a separate full/half duplex indication.
   */

#else
  if ((phyval & CONFIG_GD32H7_PHYSR_MODE) == CONFIG_GD32H7_PHYSR_FULLDUPLEX)
    {
      priv->fduplex = 1;
    }

  if ((phyval & CONFIG_GD32H7_PHYSR_SPEED) == CONFIG_GD32H7_PHYSR_100MBPS)
    {
      priv->mbps100 = 1;
    }
#endif

#else /* Auto-negotiation not selected */

  phyval = 0;
#ifdef CONFIG_GD32H7_ENET_FULLDUPLEX
  phyval |= MII_MCR_FULLDPLX;
#endif
#ifdef CONFIG_GD32H7_ENET_100MBPS
  phyval |= MII_MCR_SPEED100;
#endif

  ret = gd32_phywrite(priv, priv->config->phyaddr, MII_MCR, phyval);
  if (ret < 0)
    {
      nerr("ERROR: Failed to write the PHY MCR: %d\n", ret);
      return ret;
    }

  up_mdelay(PHY_CONFIG_DELAY);

  /* Remember the selected speed and duplex modes */

#ifdef CONFIG_GD32H7_ENET_FULLDUPLEX
  priv->fduplex = 1;
#endif
#ifdef CONFIG_GD32H7_ENET_100MBPS
  priv->mbps100 = 1;
#endif
#endif

  ninfo("Duplex: %s Speed: %d MBps\n",
        priv->fduplex ? "FULL" : "HALF",
        priv->mbps100 ? 100 : 10);

  return OK;
}

/****************************************************************************
 * Function: gd32_ethgpioconfig
 *
 * Description:
 *  Configure GPIOs for the Ethernet interface.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *
 ****************************************************************************/

static void gd32_ethgpioconfig(struct gd32_enet_s *priv)
{
  int i;

  /* Select the RMII interface of the MAC.  The demos of the GD32H7
   * firmware libraries select it before they enable the clocks of the MAC.
   */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_SYSCFGEN);
  modifyreg32(GD32H7_SYSCFG_PMCFG, 0, priv->config->physel);

#ifdef CONFIG_GD32H7_ENET_CKOUT0
  /* Output the RMII reference clock of the PHYs on CKOUT0 */

  modifyreg32(GD32H7_RCU_CFG2,
              RCU_CFG2_CKOUT0SEL_MASK | RCU_CFG2_CKOUT0DIV_MASK,
              (BOARD_CKOUT0_SEL << RCU_CFG2_CKOUT0SEL_SHIFT) |
              (BOARD_CKOUT0_DIV << RCU_CFG2_CKOUT0DIV_SHIFT));
  gd32_gpio_config(GPIO_CKOUT0);
#endif

  /* RMII interface pins (7) and MDC and MDIO:
   *
   * RMII_TXD[1:0], RMII_TX_EN, RMII_RXD[1:0], RMII_CRS_DV, RMII_REF_CLK
   */

  for (i = 0; i < nitems(priv->config->pins); i++)
    {
      gd32_gpio_config(priv->config->pins[i]);
    }
}

/****************************************************************************
 * Function: gd32_ethreset
 *
 * Description:
 *  Reset the Ethernet block.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   Zero on success, or a negated errno value on any failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_ethreset(struct gd32_enet_s *priv)
{
  uint32_t regval;
  uint32_t retries;

  /* Reset the MAC on the AHB1 bus */

  modifyreg32(GD32H7_RCU_AHB1RST, 0, priv->config->rcurst);
  modifyreg32(GD32H7_RCU_AHB1RST, priv->config->rcurst, 0);

  /* Perform a software reset by setting the SWR bit in DMA_BCTL.  This
   * resets all MAC subsystem internal registers and logic.
   */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_BCTL_OFFSET);
  regval |= ENET_DMA_BCTL_SWR;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_BCTL_OFFSET);

  /* Wait for the software reset to complete.  The SWR bit is cleared
   * after the reset of all core clock domains, which needs the RMII
   * reference clock.
   */

  retries = ENET_RESET_TIMEOUT;
  while ((gd32_getreg(priv, GD32H7_ENET_DMA_BCTL_OFFSET) &
          ENET_DMA_BCTL_SWR) != 0)
    {
      if (retries-- == 0)
        {
          return -ETIMEDOUT;
        }

      up_udelay(1);
    }

  return 0;
}

/****************************************************************************
 * Function: gd32_macconfig
 *
 * Description:
 *  Configure the Ethernet MAC for DMA operation.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_macconfig(struct gd32_enet_s *priv)
{
  uint32_t regval;

  /* Set up the MAC_CFG register */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_CFG_OFFSET);
  regval &= ~MACCR_CLEAR_BITS;
  regval |= MACCR_SET_BITS;

  /* Disable reception of our own transmitted frames. In half-duplex
   * mode the MAC otherwise reflects every frame it transmits back to
   * its own receiver (this bit has no effect in full-duplex, so it is
   * safe to set unconditionally). Without it, a busy transmitter can
   * flood the receive path with its own traffic right as a genuine
   * reply arrives.
   */

  regval |= ENET_MAC_CFG_ROD;

  if (priv->fduplex)
    {
      /* Set the DM bit for full duplex support */

      regval |= ENET_MAC_CFG_DPM;
    }

  if (priv->mbps100)
    {
      /* Set the FES bit for 100Mbps fast ethernet support */

      regval |= ENET_MAC_CFG_SPD;
    }

  gd32_putreg(priv, regval, GD32H7_ENET_MAC_CFG_OFFSET);

  /* Set up the MAC_FRMF register */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_FRMF_OFFSET);
  regval &= ~MACFFR_CLEAR_BITS;
  regval |= MACFFR_SET_BITS;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_FRMF_OFFSET);

  /* Set up the MAC_HLH and MAC_HLL registers */

  gd32_putreg(priv, 0, GD32H7_ENET_MAC_HLH_OFFSET);
  gd32_putreg(priv, 0, GD32H7_ENET_MAC_HLL_OFFSET);

  /* Set up the MAC_FCTL register */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_FCTL_OFFSET);
  regval &= ~MACFCR_CLEAR_MASK;
  regval |= MACFCR_SET_MASK;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_FCTL_OFFSET);

  /* Set up the MAC_VLT register */

  gd32_putreg(priv, 0, GD32H7_ENET_MAC_VLT_OFFSET);

  /* DMA Configuration */

  /* Set up the DMA_CTL register */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_CTL_OFFSET);
  regval &= ~DMAOMR_CLEAR_MASK;
  regval |= DMAOMR_SET_MASK;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_CTL_OFFSET);

  /* Set up the DMA_BCTL register */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_BCTL_OFFSET);
  regval &= ~DMABMR_CLEAR_MASK;
  regval |= DMABMR_SET_MASK;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_BCTL_OFFSET);

  return OK;
}

/****************************************************************************
 * Function: gd32_macaddress
 *
 * Description:
 *   Configure the selected MAC address.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static void gd32_macaddress(struct gd32_enet_s *priv)
{
  struct net_driver_s *dev = &priv->dev.netdev;
  uint32_t regval;

  ninfo("%s MAC: %02x:%02x:%02x:%02x:%02x:%02x\n",
        dev->d_ifname,
        dev->d_mac.ether.ether_addr_octet[0],
        dev->d_mac.ether.ether_addr_octet[1],
        dev->d_mac.ether.ether_addr_octet[2],
        dev->d_mac.ether.ether_addr_octet[3],
        dev->d_mac.ether.ether_addr_octet[4],
        dev->d_mac.ether.ether_addr_octet[5]);

  /* Set the MAC address high register */

  regval = ((uint32_t)dev->d_mac.ether.ether_addr_octet[5] << 8) |
            (uint32_t)dev->d_mac.ether.ether_addr_octet[4];
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_ADDR0H_OFFSET);

  /* Set the MAC address low register */

  regval = ((uint32_t)dev->d_mac.ether.ether_addr_octet[3] << 24) |
           ((uint32_t)dev->d_mac.ether.ether_addr_octet[2] << 16) |
           ((uint32_t)dev->d_mac.ether.ether_addr_octet[1] <<  8) |
            (uint32_t)dev->d_mac.ether.ether_addr_octet[0];
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_ADDR0L_OFFSET);
}

/****************************************************************************
 * Function: gd32_macenable
 *
 * Description:
 *  Enable normal MAC operation.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_macenable(struct gd32_enet_s *priv)
{
  uint32_t regval;

  /* Set the MAC address */

  gd32_macaddress(priv);

  /* Enable transmit state machine of the MAC for transmission on the MII */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_CFG_OFFSET);
  regval |= ENET_MAC_CFG_TEN;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_CFG_OFFSET);

  /* Flush Transmit FIFO */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_CTL_OFFSET);
  regval |= ENET_DMA_CTL_FTF;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_CTL_OFFSET);

  /* Enable receive state machine of the MAC for reception from the MII */

  /* Enables or disables the MAC reception. */

  regval  = gd32_getreg(priv, GD32H7_ENET_MAC_CFG_OFFSET);
  regval |= ENET_MAC_CFG_REN;
  gd32_putreg(priv, regval, GD32H7_ENET_MAC_CFG_OFFSET);

  /* Start DMA transmission */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_CTL_OFFSET);
  regval |= ENET_DMA_CTL_STE;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_CTL_OFFSET);

  /* Start DMA reception */

  regval  = gd32_getreg(priv, GD32H7_ENET_DMA_CTL_OFFSET);
  regval |= ENET_DMA_CTL_SRE;
  gd32_putreg(priv, regval, GD32H7_ENET_DMA_CTL_OFFSET);

  /* Enable Ethernet DMA interrupts.
   *
   * The MAC supports two interrupts: (1) one dedicated to normal
   * Ethernet operations and the other, used only for the Ethernet wakeup
   * event.  The wake-up interrupt is not used by this driver.
   *
   * The first Ethernet vector is reserved for interrupts generated by the
   * MAC and the DMA. The MAC provides PMT and time stamp trigger interrupts,
   * neither of which are used by this driver.
   */

  gd32_putreg(priv, ENET_MAC_INTMSK_ALL, GD32H7_ENET_MAC_INTMSK_OFFSET);

  /* Ethernet DMA supports two classes of interrupts: Normal interrupt
   * summary (NIS) and Abnormal interrupt summary (AIS) with a variety
   * individual normal and abnormal interrupting events.  Here only
   * the normal receive event is enabled (unless DEBUG is enabled).  Transmit
   * events will only be enabled when a transmit interrupt is expected.
   */

  gd32_putreg(priv, ENET_DMAINT_RECV_ENABLE | ENET_DMAINT_ERROR_ENABLE,
               GD32H7_ENET_DMA_INTEN_OFFSET);
  return OK;
}

/****************************************************************************
 * Function: gd32_ethconfig
 *
 * Description:
 *  Configure the Ethernet interface for DMA operation.
 *
 * Input Parameters:
 *   priv - A reference to the private driver state structure
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int gd32_ethconfig(struct gd32_enet_s *priv)
{
  int ret;

  /* The clocks of the MAC were enabled by gd32_enet_initialize() */

  /* Reset the Ethernet block */

  ninfo("Reset the Ethernet block\n");
  ret = gd32_ethreset(priv);
  if (ret < 0)
    {
      nerr("ERROR: Reset of Ethernet block failed\n");
      return ret;
    }

  /* Initialize the PHY */

  ninfo("Initialize the PHY\n");
  ret = gd32_phyinit(priv);
  if (ret < 0)
    {
      return ret;
    }

  /* Initialize the MAC and DMA */

  ninfo("Initialize the MAC and DMA\n");
  ret = gd32_macconfig(priv);
  if (ret < 0)
    {
      return ret;
    }

  /* Initialize TX Descriptors list: Chain Mode */

  gd32_txdescinit(priv, priv->txtable);

  /* Initialize RX Descriptors list: Chain Mode  */

  ret = gd32_rxdescinit(priv, priv->rxtable);
  if (ret < 0)
    {
      return ret;
    }

  /* Enable normal MAC operation */

  ninfo("Enable normal operation\n");
  return gd32_macenable(priv);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Function: gd32_enet_initialize
 *
 * Description:
 *   Initialize one MAC for use with NuttX.
 *
 * Input Parameters:
 *   priv   - The state of the MAC
 *   config - The fixed hardware of the MAC
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 ****************************************************************************/

static int gd32_enet_initialize(struct gd32_enet_s *priv,
                                const struct gd32_enet_config_s *config)
{
  const uint32_t *uid = (const uint32_t *)GD32H7_UID_BASE;
  uint8_t *mac;
  uint32_t id[3];
  uint64_t crc;
  int ret;

  ninfo("intf: %d\n", config->intf);

  /* Initialize the driver structure */

  memset(priv, 0, sizeof(struct gd32_enet_s));
  priv->config       = config;
  priv->rxtable      = config->rxtable;
  priv->txtable      = config->txtable;
  priv->dev.ops      = &g_gd32_ops;
  priv->dev.rxtype   = NETDEV_RX_DIRECT; /* From the IRQ work */
  priv->dev.priority = ETHWORK;
  nxmutex_init(&priv->lock);

  /* A locally administered MAC address from the 96-bit unique ID, different
   * for each MAC.  The board can set another one with SIOCSIFHWADDR.
   */

  id[0] = uid[0];
  id[1] = uid[1];
  id[2] = uid[2] ^ config->intf;
  crc   = crc64((const uint8_t *)id, sizeof(id));

  mac    = priv->dev.netdev.d_mac.ether.ether_addr_octet;
  mac[0] = ((crc >> 0) | 0x02) & ~0x01;
  mac[1] = crc >> 8;
  mac[2] = crc >> 16;
  mac[3] = crc >> 24;
  mac[4] = crc >> 32;
  mac[5] = crc >> 40;

  /* Configure the pins and the clocks of the MAC */

  gd32_ethgpioconfig(priv);
  modifyreg32(GD32H7_RCU_AHB1EN, 0, config->rcuen);

  /* Attach the IRQ to the driver */

  ret = irq_attach(config->irq, gd32_interrupt, priv);
  if (ret < 0)
    {
      return ret;
    }

  /* Put the MAC in its reset, non-operational state.  A failure here
   * usually means that the RMII reference clock is missing.
   */

  ret = gd32_ethreset(priv);
  if (ret < 0)
    {
      nerr("ERROR: ENET%d reset failed, no RMII clock?: %d\n",
           config->intf, ret);
      return ret;
    }

  /* Register the device with the OS so that socket IOCTLs can be
   * performed.
   */

  ret = netdev_lower_register(&priv->dev, NET_LL_ETHERNET);
  if (ret < 0)
    {
      nerr("ERROR: netdev_lower_register failed: %d\n", ret);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Function: gd32_enetinitialize
 *
 * Description:
 *   Initialize the Ethernet driver for one interface.  If the GD32H7 chip
 *   supports multiple Ethernet controllers, then board specific logic
 *   must implement arm_netinitialize() and call this function to initialize
 *   the desired interfaces.
 *
 * Input Parameters:
 *   intf - In the case where there are multiple EMACs, this value
 *          identifies which EMAC is to be initialized: 0 for the first
 *          enabled MAC (ENET0 if enabled), 1 for the second.
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 ****************************************************************************/

int gd32_enetinitialize(int intf)
{
  DEBUGASSERT(intf >= 0 && intf < GD32_NETHERNET);

#ifdef CONFIG_GD32H7_ENET0
  if (intf == ENET0_INDEX)
    {
      return gd32_enet_initialize(&g_gd32enet[intf], &g_enet0_config);
    }
#endif

#ifdef CONFIG_GD32H7_ENET1
  if (intf == ENET1_INDEX)
    {
      return gd32_enet_initialize(&g_gd32enet[intf], &g_enet1_config);
    }
#endif

  return -ENODEV;
}

/****************************************************************************
 * Function: arm_netinitialize
 *
 * Description:
 *   This is the "standard" network initialization logic called from the
 *   low-level initialization logic in arm_initialize.c.  It initializes
 *   all enabled MACs.
 *
 ****************************************************************************/

#ifndef CONFIG_NETDEV_LATEINIT
void arm_netinitialize(void)
{
  int i;

  for (i = 0; i < GD32_NETHERNET; i++)
    {
      int ret = gd32_enetinitialize(i);

      if (ret < 0)
        {
          nerr("ERROR: Ethernet interface %d: %d\n", i, ret);
        }
    }
}
#endif

#endif /* CONFIG_GD32H7_ENET0 || CONFIG_GD32H7_ENET1 */
