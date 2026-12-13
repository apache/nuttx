/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_serial.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/serial/serial.h>

#ifdef CONFIG_SERIAL_TERMIOS
#  include <termios.h>
#endif

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_config.h"
#include "gd32h7_lowputc.h"

#if defined(HAVE_SERIAL_RXDMA) || defined(HAVE_SERIAL_TXDMA)
#  include "gd32h7_dma.h"
#endif

#include "hardware/gd32h7_usart.h"

#ifdef HAVE_UART_DEVICE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The console is /dev/ttyS0; the other enabled ports follow in the order
 * USART0, USART1, USART2, UART3, UART4, USART5, UART6, UART7.
 */

#if defined(CONSOLE_USART0)
#  define CONSOLE_DEV g_usart0port
#elif defined(CONSOLE_USART1)
#  define CONSOLE_DEV g_usart1port
#elif defined(CONSOLE_USART2)
#  define CONSOLE_DEV g_usart2port
#elif defined(CONSOLE_UART3)
#  define CONSOLE_DEV g_uart3port
#elif defined(CONSOLE_UART4)
#  define CONSOLE_DEV g_uart4port
#elif defined(CONSOLE_USART5)
#  define CONSOLE_DEV g_usart5port
#elif defined(CONSOLE_UART6)
#  define CONSOLE_DEV g_uart6port
#elif defined(CONSOLE_UART7)
#  define CONSOLE_DEV g_uart7port
#endif

/* Interrupt enables owned by this driver */

#define USART_CTL0_INTS \
  (USART_CTL0_RBNEIE | USART_CTL0_TBEIE | USART_CTL0_IDLEIE)

/* The Rx DMA buffer fills whole data cache lines, so that it can be
 * invalidated without touching other data.  The DMA moves bytes: ports
 * with 9-bit data words are served by interrupts.
 */

#ifdef HAVE_SERIAL_RXDMA
#  define RXDMA_BUFFER_SIZE \
     ((CONFIG_GD32H7_SERIAL_RXDMA_BUFFER_SIZE + ARMV7M_DCACHE_LINESIZE - 1) & \
      ~(ARMV7M_DCACHE_LINESIZE - 1))
#  define RXDMA_CTL \
     (DMA_CHCTL_TM_P2M | DMA_CHCTL_CMEN | DMA_CHCTL_MNAGA | \
      DMA_CHCTL_PWIDTH_8BIT | DMA_CHCTL_MWIDTH_8BIT | DMA_CHCTL_PRIO_HIGH)
#endif

#ifdef HAVE_SERIAL_TXDMA
#  define TXDMA_CTL \
     (DMA_CHCTL_TM_M2P | DMA_CHCTL_MNAGA | DMA_CHCTL_PWIDTH_8BIT | \
      DMA_CHCTL_MWIDTH_8BIT | DMA_CHCTL_PRIO_MEDIUM)
#endif

/* Receive errors, cleared together */

#define USART_STAT_ERRORS \
  (USART_STAT_PERR | USART_STAT_FERR | USART_STAT_NERR | USART_STAT_ORERR)
#define USART_INTC_ERRORS \
  (USART_INTC_PEC | USART_INTC_FEC | USART_INTC_NEC | USART_INTC_OREC)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_usart_s
{
  uintptr_t base;      /* Register base */
  uint32_t  clock;     /* Kernel clock frequency */
  uint32_t  baud;      /* Baud rate */
  uint32_t  im;        /* Enabled interrupts (CTL0 bits) */
  uint8_t   irq;       /* NVIC interrupt */
  uint8_t   parity;    /* 0 none, 1 odd, 2 even */
  uint8_t   bits;      /* Data bits: 7, 8 or 9 */
  bool      stopbits2; /* Two stop bits */
  bool      rs485;     /* Drive DE from the RTS pin */
  uint8_t   depol;     /* DE level while transmitting */
  uint32_t  depin;     /* DE pin, GPIO_<name>_DE */
#ifdef HAVE_SERIAL_RXDMA
  uint8_t   rxreq;     /* DMAMUX request for Rx DMA, 0: no Rx DMA */
  bool      rxenable;  /* The upper half accepts received data */
  uint16_t  rxnext;    /* Next byte to read in rxfifo */
  uint16_t  rxclean;   /* Bytes from rxnext already invalidated */
  char     *rxfifo;    /* Circular buffer filled by the Rx DMA */
  DMA_HANDLE rxdma;    /* Rx DMA channel, NULL: Rx by interrupt */
#endif
#ifdef HAVE_SERIAL_TXDMA
  uint8_t   txreq;     /* DMAMUX request for Tx DMA, 0: no Tx DMA */
  DMA_HANDLE txdma;    /* Tx DMA channel, NULL: Tx by interrupt */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  gd32_setup(struct uart_dev_s *dev);
static void gd32_shutdown(struct uart_dev_s *dev);
static int  gd32_attach(struct uart_dev_s *dev);
static void gd32_detach(struct uart_dev_s *dev);
static int  gd32_interrupt(int irq, void *context, void *arg);
static int  gd32_ioctl(struct file *filep, int cmd, unsigned long arg);
static int  gd32_receive(struct uart_dev_s *dev, unsigned int *status);
static void gd32_rxint(struct uart_dev_s *dev, bool enable);
static bool gd32_rxavailable(struct uart_dev_s *dev);
static void gd32_send(struct uart_dev_s *dev, int ch);
static void gd32_txint(struct uart_dev_s *dev, bool enable);
static bool gd32_txready(struct uart_dev_s *dev);
static bool gd32_txempty(struct uart_dev_s *dev);
#ifdef HAVE_SERIAL_RXDMA
static void gd32_dma_rxcallback(DMA_HANDLE handle, uint8_t status,
                                void *arg);
#endif
#ifdef HAVE_SERIAL_TXDMA
static void gd32_dma_txcallback(DMA_HANDLE handle, uint8_t status,
                                void *arg);
static void gd32_dma_txavailable(struct uart_dev_s *dev);
static void gd32_dma_send(struct uart_dev_s *dev);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct uart_ops_s g_uart_ops =
{
  .setup          = gd32_setup,
  .shutdown       = gd32_shutdown,
  .attach         = gd32_attach,
  .detach         = gd32_detach,
  .ioctl          = gd32_ioctl,
  .receive        = gd32_receive,
  .rxint          = gd32_rxint,
  .rxavailable    = gd32_rxavailable,
#ifdef CONFIG_SERIAL_IFLOWCONTROL
  .rxflowcontrol  = NULL,
#endif
  .send           = gd32_send,
  .txint          = gd32_txint,
  .txready        = gd32_txready,
  .txempty        = gd32_txempty,
#ifdef HAVE_SERIAL_TXDMA
  .dmatxavail     = gd32_dma_txavailable,
  .dmasend        = gd32_dma_send,
#endif
};

#ifdef CONFIG_GD32H7_USART0
static char g_usart0rxbuffer[CONFIG_USART0_RXBUFSIZE];
static char g_usart0txbuffer[CONFIG_USART0_TXBUFSIZE];
#ifdef CONFIG_USART0_RXDMA
static char g_usart0rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_usart0priv =
{
  .base      = GD32H7_USART0_BASE,
  .clock     = BOARD_PCLK2_FREQUENCY,
  .baud      = CONFIG_USART0_BAUD,
  .parity    = CONFIG_USART0_PARITY,
  .bits      = CONFIG_USART0_BITS,
  .stopbits2 = CONFIG_USART0_2STOP,
#ifdef CONFIG_USART0_RS485
  .rs485     = true,
  .depol     = CONFIG_USART0_RS485_DIR_POLARITY,
  .depin     = GPIO_USART0_DE,
#endif
#ifdef CONFIG_USART0_RXDMA
  .rxreq     = DMAMUX_REQ_USART0_RX,
  .rxfifo    = g_usart0rxfifo,
#endif
#ifdef CONFIG_USART0_TXDMA
  .txreq     = DMAMUX_REQ_USART0_TX,
#endif
  .irq       = GD32H7_IRQ_USART0,
};

static uart_dev_t g_usart0port =
{
  .recv =
  {
    .size   = CONFIG_USART0_RXBUFSIZE,
    .buffer = g_usart0rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_USART0_TXBUFSIZE,
    .buffer = g_usart0txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_usart0priv,
};
#endif

#ifdef CONFIG_GD32H7_USART1
static char g_usart1rxbuffer[CONFIG_USART1_RXBUFSIZE];
static char g_usart1txbuffer[CONFIG_USART1_TXBUFSIZE];
#ifdef CONFIG_USART1_RXDMA
static char g_usart1rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_usart1priv =
{
  .base      = GD32H7_USART1_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_USART1_BAUD,
  .parity    = CONFIG_USART1_PARITY,
  .bits      = CONFIG_USART1_BITS,
  .stopbits2 = CONFIG_USART1_2STOP,
#ifdef CONFIG_USART1_RS485
  .rs485     = true,
  .depol     = CONFIG_USART1_RS485_DIR_POLARITY,
  .depin     = GPIO_USART1_DE,
#endif
#ifdef CONFIG_USART1_RXDMA
  .rxreq     = DMAMUX_REQ_USART1_RX,
  .rxfifo    = g_usart1rxfifo,
#endif
#ifdef CONFIG_USART1_TXDMA
  .txreq     = DMAMUX_REQ_USART1_TX,
#endif
  .irq       = GD32H7_IRQ_USART1,
};

static uart_dev_t g_usart1port =
{
  .recv =
  {
    .size   = CONFIG_USART1_RXBUFSIZE,
    .buffer = g_usart1rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_USART1_TXBUFSIZE,
    .buffer = g_usart1txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_usart1priv,
};
#endif

#ifdef CONFIG_GD32H7_USART2
static char g_usart2rxbuffer[CONFIG_USART2_RXBUFSIZE];
static char g_usart2txbuffer[CONFIG_USART2_TXBUFSIZE];
#ifdef CONFIG_USART2_RXDMA
static char g_usart2rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_usart2priv =
{
  .base      = GD32H7_USART2_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_USART2_BAUD,
  .parity    = CONFIG_USART2_PARITY,
  .bits      = CONFIG_USART2_BITS,
  .stopbits2 = CONFIG_USART2_2STOP,
#ifdef CONFIG_USART2_RS485
  .rs485     = true,
  .depol     = CONFIG_USART2_RS485_DIR_POLARITY,
  .depin     = GPIO_USART2_DE,
#endif
#ifdef CONFIG_USART2_RXDMA
  .rxreq     = DMAMUX_REQ_USART2_RX,
  .rxfifo    = g_usart2rxfifo,
#endif
#ifdef CONFIG_USART2_TXDMA
  .txreq     = DMAMUX_REQ_USART2_TX,
#endif
  .irq       = GD32H7_IRQ_USART2,
};

static uart_dev_t g_usart2port =
{
  .recv =
  {
    .size   = CONFIG_USART2_RXBUFSIZE,
    .buffer = g_usart2rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_USART2_TXBUFSIZE,
    .buffer = g_usart2txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_usart2priv,
};
#endif

#ifdef CONFIG_GD32H7_UART3
static char g_uart3rxbuffer[CONFIG_UART3_RXBUFSIZE];
static char g_uart3txbuffer[CONFIG_UART3_TXBUFSIZE];
#ifdef CONFIG_UART3_RXDMA
static char g_uart3rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_uart3priv =
{
  .base      = GD32H7_UART3_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_UART3_BAUD,
  .parity    = CONFIG_UART3_PARITY,
  .bits      = CONFIG_UART3_BITS,
  .stopbits2 = CONFIG_UART3_2STOP,
#ifdef CONFIG_UART3_RS485
  .rs485     = true,
  .depol     = CONFIG_UART3_RS485_DIR_POLARITY,
  .depin     = GPIO_UART3_DE,
#endif
#ifdef CONFIG_UART3_RXDMA
  .rxreq     = DMAMUX_REQ_UART3_RX,
  .rxfifo    = g_uart3rxfifo,
#endif
#ifdef CONFIG_UART3_TXDMA
  .txreq     = DMAMUX_REQ_UART3_TX,
#endif
  .irq       = GD32H7_IRQ_UART3,
};

static uart_dev_t g_uart3port =
{
  .recv =
  {
    .size   = CONFIG_UART3_RXBUFSIZE,
    .buffer = g_uart3rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_UART3_TXBUFSIZE,
    .buffer = g_uart3txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_uart3priv,
};
#endif

#ifdef CONFIG_GD32H7_UART4
static char g_uart4rxbuffer[CONFIG_UART4_RXBUFSIZE];
static char g_uart4txbuffer[CONFIG_UART4_TXBUFSIZE];
#ifdef CONFIG_UART4_RXDMA
static char g_uart4rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_uart4priv =
{
  .base      = GD32H7_UART4_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_UART4_BAUD,
  .parity    = CONFIG_UART4_PARITY,
  .bits      = CONFIG_UART4_BITS,
  .stopbits2 = CONFIG_UART4_2STOP,
#ifdef CONFIG_UART4_RS485
  .rs485     = true,
  .depol     = CONFIG_UART4_RS485_DIR_POLARITY,
  .depin     = GPIO_UART4_DE,
#endif
#ifdef CONFIG_UART4_RXDMA
  .rxreq     = DMAMUX_REQ_UART4_RX,
  .rxfifo    = g_uart4rxfifo,
#endif
#ifdef CONFIG_UART4_TXDMA
  .txreq     = DMAMUX_REQ_UART4_TX,
#endif
  .irq       = GD32H7_IRQ_UART4,
};

static uart_dev_t g_uart4port =
{
  .recv =
  {
    .size   = CONFIG_UART4_RXBUFSIZE,
    .buffer = g_uart4rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_UART4_TXBUFSIZE,
    .buffer = g_uart4txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_uart4priv,
};
#endif

#ifdef CONFIG_GD32H7_USART5
static char g_usart5rxbuffer[CONFIG_USART5_RXBUFSIZE];
static char g_usart5txbuffer[CONFIG_USART5_TXBUFSIZE];
#ifdef CONFIG_USART5_RXDMA
static char g_usart5rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_usart5priv =
{
  .base      = GD32H7_USART5_BASE,
  .clock     = BOARD_PCLK2_FREQUENCY,
  .baud      = CONFIG_USART5_BAUD,
  .parity    = CONFIG_USART5_PARITY,
  .bits      = CONFIG_USART5_BITS,
  .stopbits2 = CONFIG_USART5_2STOP,
#ifdef CONFIG_USART5_RS485
  .rs485     = true,
  .depol     = CONFIG_USART5_RS485_DIR_POLARITY,
  .depin     = GPIO_USART5_DE,
#endif
#ifdef CONFIG_USART5_RXDMA
  .rxreq     = DMAMUX_REQ_USART5_RX,
  .rxfifo    = g_usart5rxfifo,
#endif
#ifdef CONFIG_USART5_TXDMA
  .txreq     = DMAMUX_REQ_USART5_TX,
#endif
  .irq       = GD32H7_IRQ_USART5,
};

static uart_dev_t g_usart5port =
{
  .recv =
  {
    .size   = CONFIG_USART5_RXBUFSIZE,
    .buffer = g_usart5rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_USART5_TXBUFSIZE,
    .buffer = g_usart5txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_usart5priv,
};
#endif

#ifdef CONFIG_GD32H7_UART6
static char g_uart6rxbuffer[CONFIG_UART6_RXBUFSIZE];
static char g_uart6txbuffer[CONFIG_UART6_TXBUFSIZE];
#ifdef CONFIG_UART6_RXDMA
static char g_uart6rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_uart6priv =
{
  .base      = GD32H7_UART6_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_UART6_BAUD,
  .parity    = CONFIG_UART6_PARITY,
  .bits      = CONFIG_UART6_BITS,
  .stopbits2 = CONFIG_UART6_2STOP,
#ifdef CONFIG_UART6_RS485
  .rs485     = true,
  .depol     = CONFIG_UART6_RS485_DIR_POLARITY,
  .depin     = GPIO_UART6_DE,
#endif
#ifdef CONFIG_UART6_RXDMA
  .rxreq     = DMAMUX_REQ_UART6_RX,
  .rxfifo    = g_uart6rxfifo,
#endif
#ifdef CONFIG_UART6_TXDMA
  .txreq     = DMAMUX_REQ_UART6_TX,
#endif
  .irq       = GD32H7_IRQ_UART6,
};

static uart_dev_t g_uart6port =
{
  .recv =
  {
    .size   = CONFIG_UART6_RXBUFSIZE,
    .buffer = g_uart6rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_UART6_TXBUFSIZE,
    .buffer = g_uart6txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_uart6priv,
};
#endif

#ifdef CONFIG_GD32H7_UART7
static char g_uart7rxbuffer[CONFIG_UART7_RXBUFSIZE];
static char g_uart7txbuffer[CONFIG_UART7_TXBUFSIZE];
#ifdef CONFIG_UART7_RXDMA
static char g_uart7rxfifo[RXDMA_BUFFER_SIZE]
  aligned_data(ARMV7M_DCACHE_LINESIZE);
#endif

static struct gd32_usart_s g_uart7priv =
{
  .base      = GD32H7_UART7_BASE,
  .clock     = BOARD_PCLK1_FREQUENCY,
  .baud      = CONFIG_UART7_BAUD,
  .parity    = CONFIG_UART7_PARITY,
  .bits      = CONFIG_UART7_BITS,
  .stopbits2 = CONFIG_UART7_2STOP,
#ifdef CONFIG_UART7_RS485
  .rs485     = true,
  .depol     = CONFIG_UART7_RS485_DIR_POLARITY,
  .depin     = GPIO_UART7_DE,
#endif
#ifdef CONFIG_UART7_RXDMA
  .rxreq     = DMAMUX_REQ_UART7_RX,
  .rxfifo    = g_uart7rxfifo,
#endif
#ifdef CONFIG_UART7_TXDMA
  .txreq     = DMAMUX_REQ_UART7_TX,
#endif
  .irq       = GD32H7_IRQ_UART7,
};

static uart_dev_t g_uart7port =
{
  .recv =
  {
    .size   = CONFIG_UART7_RXBUFSIZE,
    .buffer = g_uart7rxbuffer,
  },
  .xmit =
  {
    .size   = CONFIG_UART7_TXBUFSIZE,
    .buffer = g_uart7txbuffer,
  },
  .ops  = &g_uart_ops,
  .priv = &g_uart7priv,
};
#endif

/* Every enabled port, in ttyS order (the console is taken out) */

static uart_dev_t * const g_uart_devs[] =
{
#ifdef CONFIG_GD32H7_USART0
  &g_usart0port,
#endif
#ifdef CONFIG_GD32H7_USART1
  &g_usart1port,
#endif
#ifdef CONFIG_GD32H7_USART2
  &g_usart2port,
#endif
#ifdef CONFIG_GD32H7_UART3
  &g_uart3port,
#endif
#ifdef CONFIG_GD32H7_UART4
  &g_uart4port,
#endif
#ifdef CONFIG_GD32H7_USART5
  &g_usart5port,
#endif
#ifdef CONFIG_GD32H7_UART6
  &g_uart6port,
#endif
#ifdef CONFIG_GD32H7_UART7
  &g_uart7port,
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_restoreint
 ****************************************************************************/

static void gd32_restoreint(struct gd32_usart_s *priv)
{
  modifyreg32(priv->base + GD32H7_USART_CTL0_OFFSET, USART_CTL0_INTS,
              priv->im);
}

/****************************************************************************
 * Name: gd32_configure
 *
 * Description:
 *   Program the baud rate, the frame, the FIFO and the RS485 driver enable,
 *   then enable the port with the interrupts in priv->im.  The word length
 *   includes the parity bit, so 8 data bits with parity is a 9-bit word.
 *   The DE timing fields, DEM, DEP and FEN can be written only with UEN
 *   clear.
 *
 ****************************************************************************/

static void gd32_configure(struct gd32_usart_s *priv)
{
  uint32_t ctl0 = USART_CTL0_UEN | USART_CTL0_TEN | USART_CTL0_REN;
  uint32_t ctl1 = 0;
  uint32_t ctl2 = 0;
  unsigned int wl;

  putreg32(0, priv->base + GD32H7_USART_CTL0_OFFSET);

  wl = priv->bits + (priv->parity != 0 ? 1 : 0);
  if (wl == 9)
    {
      ctl0 |= USART_CTL0_WL0;
    }
  else if (wl == 7)
    {
      ctl0 |= USART_CTL0_WL1;
    }

  if (priv->parity != 0)
    {
      ctl0 |= USART_CTL0_PCEN;
      if (priv->parity == 1)
        {
          ctl0 |= USART_CTL0_PM;
        }
    }

  if (priv->stopbits2)
    {
      ctl1 |= USART_CTL1_STB_2BIT;
    }

#ifdef HAVE_RS485
  if (priv->rs485)
    {
      ctl0 |= (CONFIG_GD32H7_RS485_DE_ASSERT << USART_CTL0_DEA_SHIFT) |
              (CONFIG_GD32H7_RS485_DE_DEASSERT << USART_CTL0_DED_SHIFT);
      ctl2 |= USART_CTL2_DEM;
      if (priv->depol == 0)
        {
          ctl2 |= USART_CTL2_DEP;
        }
    }
#endif

#ifdef HAVE_SERIAL_RXDMA
  if (priv->rxdma != NULL)
    {
      ctl2 |= USART_CTL2_DENR;
    }
#endif

#ifdef HAVE_SERIAL_TXDMA
  if (priv->txdma != NULL)
    {
      ctl2 |= USART_CTL2_DENT;
    }
#endif

  putreg32(ctl1, priv->base + GD32H7_USART_CTL1_OFFSET);
  putreg32(ctl2, priv->base + GD32H7_USART_CTL2_OFFSET);
  putreg32((priv->clock + priv->baud / 2) / priv->baud,
           priv->base + GD32H7_USART_BAUD_OFFSET);
  modifyreg32(priv->base + GD32H7_USART_FCS_OFFSET, 0, USART_FCS_FEN);
  putreg32(ctl0 | priv->im, priv->base + GD32H7_USART_CTL0_OFFSET);
}

#ifdef HAVE_SERIAL_RXDMA
/****************************************************************************
 * Name: gd32_dma_nextrx
 *
 * Description:
 *   Index in rxfifo of the next byte that the Rx DMA will write.
 *
 ****************************************************************************/

static unsigned int gd32_dma_nextrx(struct gd32_usart_s *priv)
{
  unsigned int next;

  /* In circular mode the counter reloads when it reaches 0 */

  next = RXDMA_BUFFER_SIZE - gd32_dma_residual(priv->rxdma);
  return next < RXDMA_BUFFER_SIZE ? next : 0;
}

/****************************************************************************
 * Name: gd32_dma_rxavailable
 ****************************************************************************/

static bool gd32_dma_rxavailable(struct gd32_usart_s *priv)
{
  return gd32_dma_nextrx(priv) != priv->rxnext;
}

/****************************************************************************
 * Name: gd32_dma_receive
 *
 * Description:
 *   Return the next byte of the Rx DMA buffer.  The upper half calls
 *   gd32_rxavailable() first, so there is one.
 *
 ****************************************************************************/

static int gd32_dma_receive(struct gd32_usart_s *priv)
{
  unsigned int nextrx = gd32_dma_nextrx(priv);
  uintptr_t addr;
  int c = 0;

  if (nextrx != priv->rxnext)
    {
      /* Invalidate the bytes written by the DMA since the last time, up to
       * the DMA position or to the end of the buffer.  The buffer is made
       * of whole cache lines that the CPU never writes.
       */

      if (priv->rxclean == 0)
        {
          priv->rxclean = nextrx > priv->rxnext ?
                          nextrx - priv->rxnext :
                          RXDMA_BUFFER_SIZE - priv->rxnext;

          addr = (uintptr_t)&priv->rxfifo[priv->rxnext];
          up_invalidate_dcache(addr, addr + priv->rxclean);
        }

      priv->rxclean--;
      c = priv->rxfifo[priv->rxnext] & ((1u << priv->bits) - 1);

      if (++priv->rxnext >= RXDMA_BUFFER_SIZE)
        {
          priv->rxnext = 0;
        }
    }

  return c;
}

/****************************************************************************
 * Name: gd32_dma_rxstart
 *
 * Description:
 *   Start the circular Rx DMA into rxfifo, from its first byte.
 *
 ****************************************************************************/

static void gd32_dma_rxstart(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;
  struct gd32_dma_config_s cfg;
  uintptr_t addr = (uintptr_t)priv->rxfifo;
  int ret;

  cfg.paddr = priv->base + GD32H7_USART_RDATA_OFFSET;
  cfg.maddr = addr;
  cfg.ndata = RXDMA_BUFFER_SIZE;
  cfg.ctl   = RXDMA_CTL;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->rxdma, &cfg);
  DEBUGASSERT(ret == OK);
  UNUSED(ret);

  priv->rxnext  = 0;
  priv->rxclean = 0;
  up_invalidate_dcache(addr, addr + RXDMA_BUFFER_SIZE);

  gd32_dma_start(priv->rxdma, gd32_dma_rxcallback, dev, true);
}

/****************************************************************************
 * Name: gd32_dma_rxcallback
 *
 * Description:
 *   Half and full buffer of the Rx DMA: hand the new bytes to the upper
 *   half.  After a DMA error the channel is stopped: start it again.
 *
 ****************************************************************************/

static void gd32_dma_rxcallback(DMA_HANDLE handle, uint8_t status,
                                void *arg)
{
  struct uart_dev_s *dev = arg;
  struct gd32_usart_s *priv = dev->priv;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      gd32_dma_stop(handle);
      gd32_dma_rxstart(dev);
      return;
    }

  if (priv->rxenable && gd32_dma_rxavailable(priv))
    {
      uart_recvchars(dev);
    }
}
#endif /* HAVE_SERIAL_RXDMA */

#ifdef HAVE_SERIAL_TXDMA
/****************************************************************************
 * Name: gd32_dma_txstart
 ****************************************************************************/

static void gd32_dma_txstart(struct uart_dev_s *dev, const char *buffer,
                             size_t length)
{
  struct gd32_usart_s *priv = dev->priv;
  struct gd32_dma_config_s cfg;
  int ret;

  cfg.paddr = priv->base + GD32H7_USART_TDATA_OFFSET;
  cfg.maddr = (uintptr_t)buffer;
  cfg.ndata = length;
  cfg.ctl   = TXDMA_CTL;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->txdma, &cfg);
  DEBUGASSERT(ret == OK);
  UNUSED(ret);

  gd32_dma_start(priv->txdma, gd32_dma_txcallback, dev, false);
}

/****************************************************************************
 * Name: gd32_dma_txcallback
 *
 * Description:
 *   End of a Tx DMA transfer: send the second part of a buffer that wraps
 *   around, or release the sent bytes and look for more.
 *
 ****************************************************************************/

static void gd32_dma_txcallback(DMA_HANDLE handle, uint8_t status,
                                void *arg)
{
  struct uart_dev_s *dev = arg;

  if ((status & DMA_STATUS_FULL) != 0)
    {
      dev->dmatx.nbytes += dev->dmatx.length;
      if (dev->dmatx.nlength != 0)
        {
          dev->dmatx.length  = dev->dmatx.nlength;
          dev->dmatx.nlength = 0;
          gd32_dma_txstart(dev, dev->dmatx.nbuffer, dev->dmatx.length);
          return;
        }
    }
  else
    {
      gd32_dma_stop(handle);
    }

  uart_xmitchars_done(dev);
  gd32_dma_txavailable(dev);
}

/****************************************************************************
 * Name: gd32_dma_txavailable
 *
 * Description:
 *   The upper half has data to send: start the Tx DMA if it is idle.
 *
 ****************************************************************************/

static void gd32_dma_txavailable(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;
  irqstate_t flags;

  if (priv->txdma == NULL)
    {
      return;
    }

  flags = enter_critical_section();
  if (dev->dmatx.length == 0 && dev->dmatx.nlength == 0)
    {
      uart_xmitchars_dma(dev);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_dma_send
 *
 * Description:
 *   Called by uart_xmitchars_dma(): send dev->dmatx.buffer, then
 *   dev->dmatx.nbuffer when the data wraps around the Tx buffer.
 *
 ****************************************************************************/

static void gd32_dma_send(struct uart_dev_s *dev)
{
  dev->dmatx.nbytes = 0;

  up_clean_dcache((uintptr_t)dev->dmatx.buffer,
                  (uintptr_t)dev->dmatx.buffer + dev->dmatx.length);

  if (dev->dmatx.nlength != 0)
    {
      up_clean_dcache((uintptr_t)dev->dmatx.nbuffer,
                      (uintptr_t)dev->dmatx.nbuffer + dev->dmatx.nlength);
    }

  gd32_dma_txstart(dev, dev->dmatx.buffer, dev->dmatx.length);
}
#endif /* HAVE_SERIAL_TXDMA */

/****************************************************************************
 * Name: gd32_setup
 *
 * Description:
 *   Configure the baud rate and the frame.  The clock and the pins were set
 *   up by gd32h7_lowsetup().
 *
 ****************************************************************************/

static int gd32_setup(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

  priv->im = 0;

#ifdef HAVE_SERIAL_RXDMA
  /* Receive into the circular buffer.  Without a free channel, or with
   * 9-bit words, the port falls back to the receive interrupt.
   */

  if (priv->rxreq != 0 && priv->rxdma == NULL && priv->bits <= 8)
    {
      priv->rxdma = gd32_dma_channel_alloc(priv->rxreq);
      if (priv->rxdma != NULL)
        {
          gd32_dma_rxstart(dev);
          priv->im = USART_CTL0_IDLEIE;
        }
    }
#endif

#ifdef HAVE_SERIAL_TXDMA
  if (priv->txreq != 0 && priv->txdma == NULL)
    {
      priv->txdma = gd32_dma_channel_alloc(priv->txreq);
    }
#endif

  gd32_configure(priv);

#ifdef HAVE_RS485
  /* The USART drives DE from now on, at its inactive level until the
   * first transmission.
   */

  if (priv->rs485)
    {
      gd32_gpio_config(priv->depin);
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: gd32_shutdown
 ****************************************************************************/

static void gd32_shutdown(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

  priv->im = 0;
  gd32_restoreint(priv);

#ifdef HAVE_RS485
  /* Keep the transceiver driver off while the port is closed */

  if (priv->rs485)
    {
      gd32_gpio_config(GD32_DE_IDLE(priv->depin, priv->depol));
    }
#endif

#if defined(HAVE_SERIAL_RXDMA) || defined(HAVE_SERIAL_TXDMA)
  /* Stop the port and give the DMA channels back */

  modifyreg32(priv->base + GD32H7_USART_CTL0_OFFSET, USART_CTL0_UEN, 0);
  modifyreg32(priv->base + GD32H7_USART_CTL2_OFFSET,
              USART_CTL2_DENR | USART_CTL2_DENT, 0);
#endif

#ifdef HAVE_SERIAL_RXDMA
  if (priv->rxdma != NULL)
    {
      gd32_dma_channel_free(priv->rxdma);
      priv->rxdma = NULL;
    }
#endif

#ifdef HAVE_SERIAL_TXDMA
  if (priv->txdma != NULL)
    {
      gd32_dma_channel_free(priv->txdma);
      priv->txdma = NULL;
    }
#endif
}

/****************************************************************************
 * Name: gd32_attach
 ****************************************************************************/

static int gd32_attach(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;
  int ret;

  ret = irq_attach(priv->irq, gd32_interrupt, dev);
  if (ret == OK)
    {
      up_enable_irq(priv->irq);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_detach
 ****************************************************************************/

static void gd32_detach(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

  up_disable_irq(priv->irq);
  irq_detach(priv->irq);
}

/****************************************************************************
 * Name: gd32_interrupt
 ****************************************************************************/

static int gd32_interrupt(int irq, void *context, void *arg)
{
  struct uart_dev_s *dev = arg;
  struct gd32_usart_s *priv = dev->priv;
  uint32_t status;

  status = getreg32(priv->base + GD32H7_USART_STAT_OFFSET);

  if ((status & USART_STAT_ERRORS) != 0)
    {
      putreg32(USART_INTC_ERRORS, priv->base + GD32H7_USART_INTC_OFFSET);
    }

#ifdef HAVE_SERIAL_RXDMA
  /* The line went idle after a frame: hand the bytes that the DMA moved
   * so far to the upper half, without waiting for half or full buffer.
   */

  if ((status & USART_STAT_IDLEF) != 0 &&
      (priv->im & USART_CTL0_IDLEIE) != 0)
    {
      putreg32(USART_INTC_IDLEC, priv->base + GD32H7_USART_INTC_OFFSET);
      if (priv->rxenable && gd32_dma_rxavailable(priv))
        {
          uart_recvchars(dev);
        }
    }
#endif

  if ((status & USART_STAT_RBNE) != 0 &&
      (priv->im & USART_CTL0_RBNEIE) != 0)
    {
      uart_recvchars(dev);
    }

  if ((status & USART_STAT_TBE) != 0 &&
      (priv->im & USART_CTL0_TBEIE) != 0)
    {
      uart_xmitchars(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_ioctl
 ****************************************************************************/

static int gd32_ioctl(struct file *filep, int cmd, unsigned long arg)
{
#ifdef CONFIG_SERIAL_TERMIOS
  struct inode *inode = filep->f_inode;
  struct uart_dev_s *dev = inode->i_private;
  struct gd32_usart_s *priv = dev->priv;
  struct termios *termiosp = (struct termios *)arg;
  irqstate_t flags;

  switch (cmd)
    {
      case TCGETS:
        if (termiosp == NULL)
          {
            return -EINVAL;
          }

        cfsetispeed(termiosp, priv->baud);
        termiosp->c_cflag = (priv->parity != 0 ? PARENB : 0) |
                            (priv->parity == 1 ? PARODD : 0) |
                            (priv->stopbits2 ? CSTOPB : 0) |
                            (priv->bits == 7 ? CS7 : CS8);
        return OK;

      case TCSETS:
        if (termiosp == NULL)
          {
            return -EINVAL;
          }

        switch (termiosp->c_cflag & CSIZE)
          {
            case CS7:
              priv->bits = 7;
              break;

            case CS8:
              priv->bits = 8;
              break;

            default:
              return -EINVAL;
          }

        if ((termiosp->c_cflag & CRTSCTS) != 0 || termiosp->c_speed == 0)
          {
            return -EINVAL;
          }

        priv->parity = (termiosp->c_cflag & PARENB) == 0 ? 0 :
                       (termiosp->c_cflag & PARODD) != 0 ? 1 : 2;
        priv->stopbits2 = (termiosp->c_cflag & CSTOPB) != 0;
        priv->baud = cfgetispeed(termiosp);

        /* Let the last byte leave before the port is reprogrammed */

        while (!gd32_txempty(dev))
          {
          }

        flags = enter_critical_section();
        gd32_configure(priv);
        leave_critical_section(flags);
        return OK;

      default:
        break;
    }
#endif

  return -ENOTTY;
}

/****************************************************************************
 * Name: gd32_receive
 ****************************************************************************/

static int gd32_receive(struct uart_dev_s *dev, unsigned int *status)
{
  struct gd32_usart_s *priv = dev->priv;

  *status = getreg32(priv->base + GD32H7_USART_STAT_OFFSET);

#ifdef HAVE_SERIAL_RXDMA
  if (priv->rxdma != NULL)
    {
      return gd32_dma_receive(priv);
    }
#endif

  return getreg32(priv->base + GD32H7_USART_RDATA_OFFSET) &
         ((1u << priv->bits) - 1);
}

/****************************************************************************
 * Name: gd32_rxint
 ****************************************************************************/

static void gd32_rxint(struct uart_dev_s *dev, bool enable)
{
  struct gd32_usart_s *priv = dev->priv;
  irqstate_t flags;

  flags = enter_critical_section();

#ifdef HAVE_SERIAL_RXDMA
  /* With Rx DMA the data keeps flowing into the circular buffer; it is
   * handed to the upper half at the next DMA or idle line interrupt.
   * Calling uart_recvchars() from here could recurse.
   */

  if (priv->rxdma != NULL)
    {
      priv->rxenable = enable;
      leave_critical_section(flags);
      return;
    }
#endif

#ifndef CONFIG_SUPPRESS_SERIAL_INTS
  if (enable)
    {
      priv->im |= USART_CTL0_RBNEIE;
    }
  else
#endif
    {
      priv->im &= ~USART_CTL0_RBNEIE;
    }

  gd32_restoreint(priv);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_rxavailable
 ****************************************************************************/

static bool gd32_rxavailable(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

#ifdef HAVE_SERIAL_RXDMA
  if (priv->rxdma != NULL)
    {
      return gd32_dma_rxavailable(priv);
    }
#endif

  return (getreg32(priv->base + GD32H7_USART_STAT_OFFSET) &
          USART_STAT_RBNE) != 0;
}

/****************************************************************************
 * Name: gd32_send
 ****************************************************************************/

static void gd32_send(struct uart_dev_s *dev, int ch)
{
  struct gd32_usart_s *priv = dev->priv;

  putreg32((uint32_t)ch, priv->base + GD32H7_USART_TDATA_OFFSET);
}

/****************************************************************************
 * Name: gd32_txint
 ****************************************************************************/

static void gd32_txint(struct uart_dev_s *dev, bool enable)
{
  struct gd32_usart_s *priv = dev->priv;
  irqstate_t flags;

#ifdef HAVE_SERIAL_TXDMA
  /* The Tx DMA is started by gd32_dma_txavailable() */

  if (priv->txdma != NULL)
    {
      return;
    }
#endif

  flags = enter_critical_section();

#ifndef CONFIG_SUPPRESS_SERIAL_INTS
  if (enable)
    {
      priv->im |= USART_CTL0_TBEIE;
      gd32_restoreint(priv);

      /* Start the transfer now; this may recurse */

      uart_xmitchars(dev);
    }
  else
#endif
    {
      priv->im &= ~USART_CTL0_TBEIE;
      gd32_restoreint(priv);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_txready
 ****************************************************************************/

static bool gd32_txready(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

  return (getreg32(priv->base + GD32H7_USART_STAT_OFFSET) &
          USART_STAT_TBE) != 0;
}

/****************************************************************************
 * Name: gd32_txempty
 ****************************************************************************/

static bool gd32_txempty(struct uart_dev_s *dev)
{
  struct gd32_usart_s *priv = dev->priv;

  return (getreg32(priv->base + GD32H7_USART_STAT_OFFSET) &
          USART_STAT_TC) != 0;
}

#endif /* HAVE_UART_DEVICE */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_earlyserialinit
 *
 * Description:
 *   Set up the console early, so that it works during boot.  The clocks
 *   and the pins were configured by gd32h7_lowsetup().
 *
 ****************************************************************************/

#ifdef USE_EARLYSERIALINIT
void arm_earlyserialinit(void)
{
#ifdef HAVE_SERIAL_CONSOLE
  CONSOLE_DEV.isconsole = true;

  /* Program the port only: the DMA is not up yet, so the console is
   * always served by interrupts.
   */

  gd32_configure(CONSOLE_DEV.priv);
#endif
}
#endif

/****************************************************************************
 * Name: arm_serialinit
 *
 * Description:
 *   Register the console and the serial ports.
 *
 ****************************************************************************/

void arm_serialinit(void)
{
#ifdef HAVE_UART_DEVICE
  char devname[] = "/dev/ttySx";
  unsigned int minor = 0;
  unsigned int i;

#ifdef HAVE_SERIAL_CONSOLE
  uart_register("/dev/console", &CONSOLE_DEV);
  uart_register("/dev/ttyS0", &CONSOLE_DEV);
  minor = 1;
#endif

  for (i = 0; i < nitems(g_uart_devs); i++)
    {
#ifdef HAVE_SERIAL_CONSOLE
      if (g_uart_devs[i] == &CONSOLE_DEV)
        {
          continue;
        }
#endif

      devname[9] = '0' + minor++;
      uart_register(devname, g_uart_devs[i]);
    }
#endif
}

/****************************************************************************
 * Name: up_putc
 *
 * Description:
 *   Provide priority, low-level access to support OS debug writes
 *
 ****************************************************************************/

void up_putc(int ch)
{
#ifdef HAVE_SERIAL_CONSOLE
  arm_lowputc(ch);
#endif
}
