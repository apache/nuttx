/****************************************************************************
 * arch/arm/src/efr32/efr32_eusart_serial.c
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

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>
#include <debug.h>

#ifdef CONFIG_SERIAL_TERMIOS
#  include <termios.h>
#endif

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/serial/serial.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_eusart.h"
#include "hardware/efr32_gpio.h"
#include "hardware/efr32_memorymap.h"
#include "efr32_config.h"
#include "efr32_gpio.h"
#include "efr32_eusart_serial.h"

#if defined(USE_SERIALDRIVER) && defined(CONFIG_EFR32_EUSART_UART)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* EUSART1 runs from EM01GRPCCLK, which the board must describe.  It is
 * UART1 for the generic serial options (CONFIG_UART1_BAUD, ...).
 */

#ifdef CONFIG_EFR32_EUSART1_ISUART
#  ifndef BOARD_EM01GRPCCLK_FREQUENCY
#    error "BOARD_EM01GRPCCLK_FREQUENCY must be defined in board.h"
#  endif
#  if !defined(GPIO_EUSART1_TX) || !defined(GPIO_EUSART1_RX)
#    error "GPIO_EUSART1_TX and GPIO_EUSART1_RX must be defined in board.h"
#  endif
#  if CONFIG_UART1_BITS != 7 && CONFIG_UART1_BITS != 8
#    error "EUSART1 supports 7 or 8 data bits only"
#  endif
#  if defined(CONFIG_UART1_IFLOWCONTROL) || \
      defined(CONFIG_UART1_OFLOWCONTROL)
#    error "EUSART1 has no flow control support"
#  endif
#  if defined(CONFIG_UART1_RXDMA) || defined(CONFIG_UART1_TXDMA)
#    error "EUSART1 has no DMA support"
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct efr32_eusart_s
{
  uintptr_t base;         /* Base address of the EUSART registers */
  uint32_t  clkenbit;     /* Clock enable bit in CMU_CLKEN1 */
  uint32_t  clkfreq;      /* EUSART clock frequency */
  uint32_t  txpin;        /* TX pin (board.h) */
  uint32_t  rxpin;        /* RX pin (board.h) */
  uint32_t  baud;         /* Configured baud rate */
  uint32_t  ien;          /* Interrupts enabled by the upper half */
  uint8_t   port;         /* EUSART instance, for the GPIO routes */
  uint8_t   rxirq;        /* RX IRQ number */
  uint8_t   txirq;        /* TX IRQ number */
  uint8_t   parity;       /* 0 = none, 1 = odd, 2 = even */
  uint8_t   bits;         /* Number of data bits: 7 or 8 */
  bool      stop2;        /* True: two stop bits */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  eusart_setup(struct uart_dev_s *dev);
static void eusart_shutdown(struct uart_dev_s *dev);
static int  eusart_attach(struct uart_dev_s *dev);
static void eusart_detach(struct uart_dev_s *dev);
static int  eusart_rxinterrupt(int irq, void *context, void *arg);
static int  eusart_txinterrupt(int irq, void *context, void *arg);
static int  eusart_ioctl(struct file *filep, int cmd, unsigned long arg);
static int  eusart_receive(struct uart_dev_s *dev, unsigned int *status);
static void eusart_rxint(struct uart_dev_s *dev, bool enable);
static bool eusart_rxavailable(struct uart_dev_s *dev);
static void eusart_send(struct uart_dev_s *dev, int ch);
static void eusart_txint(struct uart_dev_s *dev, bool enable);
static bool eusart_txready(struct uart_dev_s *dev);
static bool eusart_txempty(struct uart_dev_s *dev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct uart_ops_s g_eusart_ops =
{
  .setup          = eusart_setup,
  .shutdown       = eusart_shutdown,
  .attach         = eusart_attach,
  .detach         = eusart_detach,
  .ioctl          = eusart_ioctl,
  .receive        = eusart_receive,
  .rxint          = eusart_rxint,
  .rxavailable    = eusart_rxavailable,
#ifdef CONFIG_SERIAL_IFLOWCONTROL
  .rxflowcontrol  = NULL,
#endif
  .send           = eusart_send,
  .txint          = eusart_txint,
  .txready        = eusart_txready,
  .txempty        = eusart_txempty,
};

#ifdef CONFIG_EFR32_EUSART1_ISUART
static char g_eusart1rxbuffer[CONFIG_UART1_RXBUFSIZE];
static char g_eusart1txbuffer[CONFIG_UART1_TXBUFSIZE];

static struct efr32_eusart_s g_eusart1priv =
{
  .base     = EFR32_EUSART1_BASE,
  .clkenbit = CMU_CLKEN1_EUSART1,
  .clkfreq  = BOARD_EM01GRPCCLK_FREQUENCY,
  .txpin    = GPIO_EUSART1_TX,
  .rxpin    = GPIO_EUSART1_RX,
  .baud     = CONFIG_UART1_BAUD,
  .port     = 1,
  .rxirq    = EFR32_IRQ_EUSART1_RX,
  .txirq    = EFR32_IRQ_EUSART1_TX,
  .parity   = CONFIG_UART1_PARITY,
  .bits     = CONFIG_UART1_BITS,
  .stop2    = CONFIG_UART1_2STOP != 0,
};

static struct uart_dev_s g_eusart1port =
{
  .recv     =
  {
    .size   = CONFIG_UART1_RXBUFSIZE,
    .buffer = g_eusart1rxbuffer,
  },
  .xmit     =
  {
    .size   = CONFIG_UART1_TXBUFSIZE,
    .buffer = g_eusart1txbuffer,
  },
  .ops      = &g_eusart_ops,
  .priv     = &g_eusart1priv,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: eusart_getreg / eusart_putreg
 ****************************************************************************/

static inline uint32_t eusart_getreg(struct efr32_eusart_s *priv,
                                     int offset)
{
  return getreg32(priv->base + offset);
}

static inline void eusart_putreg(struct efr32_eusart_s *priv, int offset,
                                 uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: eusart_setien
 *
 * Description:
 *   Write the interrupt enables of the upper half to the hardware.
 *
 ****************************************************************************/

static void eusart_setien(struct efr32_eusart_s *priv, uint32_t ien)
{
  priv->ien = ien;
  eusart_putreg(priv, EFR32_EUSART_IEN_OFFSET, ien);
}

/****************************************************************************
 * Name: eusart_command
 *
 * Description:
 *   Write CMD.  CMD is synchronized to the EUSART clock: wait for any
 *   earlier write to complete before and after.
 *
 ****************************************************************************/

static void eusart_command(struct efr32_eusart_s *priv, uint32_t cmd)
{
  while ((eusart_getreg(priv, EFR32_EUSART_SYNCBUSY_OFFSET) &
          EUSART_SYNCBUSY_MASK) != 0)
    {
    }

  eusart_putreg(priv, EFR32_EUSART_CMD_OFFSET, cmd);

  while ((eusart_getreg(priv, EFR32_EUSART_SYNCBUSY_OFFSET) &
          EUSART_SYNCBUSY_MASK) != 0)
    {
    }
}

/****************************************************************************
 * Name: eusart_divisor
 *
 * Description:
 *   Find the oversampling and the fractional divider for a baud rate:
 *   br = f / (OVS * (1 + DIV / 32)).  16x oversampling is used whenever
 *   the clock allows it.
 *
 * Returned Value:
 *   Zero (OK) with *cfg0ovs and *div set, or -EINVAL if the baud rate
 *   cannot be reached.
 *
 ****************************************************************************/

static int eusart_divisor(uint32_t clkfreq, uint32_t baud,
                          uint32_t *cfg0ovs, uint32_t *div)
{
  static const uint8_t ovs[4] =
  {
    16, 8, 6, 4
  };

  uint64_t div64;
  int i;

  if (baud == 0)
    {
      return -EINVAL;
    }

  for (i = 0; i < 4; i++)
    {
      if ((uint64_t)ovs[i] * baud <= clkfreq)
        {
          break;
        }
    }

  if (i == 4)
    {
      return -EINVAL;
    }

  /* DIV = 32 * (f / (OVS * br) - 1), rounded to the nearest */

  div64 = ((uint64_t)clkfreq * 64 / ((uint64_t)ovs[i] * baud) + 1) / 2;
  if (div64 < 32 || div64 - 32 > EUSART_CLKDIV_DIV_MAX)
    {
      return -EINVAL;
    }

  *cfg0ovs = (uint32_t)i << EUSART_CFG0_OVS_SHIFT;
  *div     = (uint32_t)(div64 - 32);
  return OK;
}

/****************************************************************************
 * Name: eusart_configure
 *
 * Description:
 *   Program the frame format and the baud rate, then enable the receiver
 *   and the transmitter.  CFG0, CFG1 and FRAMECFG may only be written
 *   with the module disabled (a write while enabled is a bus fault), so
 *   the module is disabled first.  The interrupts are left disabled.
 *
 ****************************************************************************/

static int eusart_configure(struct efr32_eusart_s *priv)
{
  uint32_t framecfg;
  uint32_t cfg0;
  uint32_t div;
  int ret;

  ret = eusart_divisor(priv->clkfreq, priv->baud, &cfg0, &div);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_EFR32_EUSART_UART_LOOPBACK
  cfg0 |= EUSART_CFG0_LOOPBK;
#endif

  framecfg = EUSART_FRAMECFG_DATABITS(priv->bits) |
             (priv->parity == 1 ? EUSART_FRAMECFG_PARITY_ODD :
              priv->parity == 2 ? EUSART_FRAMECFG_PARITY_EVEN :
              EUSART_FRAMECFG_PARITY_NONE) |
             (priv->stop2 ? EUSART_FRAMECFG_STOPBITS_TWO :
              EUSART_FRAMECFG_STOPBITS_ONE);

  eusart_setien(priv, 0);
  eusart_putreg(priv, EFR32_EUSART_EN_OFFSET, 0);
  while ((eusart_getreg(priv, EFR32_EUSART_EN_OFFSET) &
          EUSART_EN_DISABLING) != 0)
    {
    }

  /* Asynchronous, LSB first; RXFL and TXFL at one frame */

  eusart_putreg(priv, EFR32_EUSART_CFG0_OFFSET, cfg0);
  eusart_putreg(priv, EFR32_EUSART_CFG1_OFFSET,
                EUSART_CFG1_RXFIW(1) | EUSART_CFG1_TXFIW(1));
  eusart_putreg(priv, EFR32_EUSART_FRAMECFG_OFFSET, framecfg);
  eusart_putreg(priv, EFR32_EUSART_CLKDIV_OFFSET, EUSART_CLKDIV_DIV(div));

  eusart_putreg(priv, EFR32_EUSART_EN_OFFSET, EUSART_EN_EN);
  eusart_command(priv, EUSART_CMD_RXEN | EUSART_CMD_TXEN);
  eusart_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET,
                EUSART_INT_ALL);
  return OK;
}

/****************************************************************************
 * Name: eusart_setup
 *
 * Description:
 *   Configure the EUSART baud, bits, parity, etc.  This method is called
 *   the first time that the serial port is opened.
 *
 ****************************************************************************/

static int eusart_setup(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  putreg32(priv->clkenbit, EFR32_CMU_CLKEN1_SET);

  /* TX is a push-pull output idling high, so it is also a valid output
   * for the internal loopback.
   */

  efr32_configgpio(priv->txpin);
  efr32_configgpio(priv->rxpin);

  putreg32(GPIO_ROUTE(GPIO_PORTNO(priv->txpin), GPIO_PINNO(priv->txpin)),
           EFR32_GPIO_EUSART_TXROUTE(priv->port));
  putreg32(GPIO_ROUTE(GPIO_PORTNO(priv->rxpin), GPIO_PINNO(priv->rxpin)),
           EFR32_GPIO_EUSART_RXROUTE(priv->port));
  putreg32(GPIO_EUSART_ROUTEEN_TXPEN | GPIO_EUSART_ROUTEEN_RXPEN,
           EFR32_GPIO_EUSART_ROUTEEN(priv->port));

  return eusart_configure(priv);
}

/****************************************************************************
 * Name: eusart_shutdown
 *
 * Description:
 *   Disable the EUSART.  This method is called when the serial port is
 *   closed.
 *
 ****************************************************************************/

static void eusart_shutdown(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  eusart_setien(priv, 0);
  eusart_command(priv, EUSART_CMD_RXDIS | EUSART_CMD_TXDIS);
  eusart_putreg(priv, EFR32_EUSART_EN_OFFSET, 0);
  while ((eusart_getreg(priv, EFR32_EUSART_EN_OFFSET) &
          EUSART_EN_DISABLING) != 0)
    {
    }
}

/****************************************************************************
 * Name: eusart_attach
 *
 * Description:
 *   Attach the RX and TX interrupts.  This method is called when the
 *   serial port is opened, after setup().
 *
 ****************************************************************************/

static int eusart_attach(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;
  int ret;

  ret = irq_attach(priv->rxirq, eusart_rxinterrupt, dev);
  if (ret < 0)
    {
      return ret;
    }

  ret = irq_attach(priv->txirq, eusart_txinterrupt, dev);
  if (ret < 0)
    {
      irq_detach(priv->rxirq);
      return ret;
    }

  up_enable_irq(priv->rxirq);
  up_enable_irq(priv->txirq);
  return OK;
}

/****************************************************************************
 * Name: eusart_detach
 *
 * Description:
 *   Detach the interrupts.  This method is called when the serial port is
 *   closed, before shutdown().
 *
 ****************************************************************************/

static void eusart_detach(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  up_disable_irq(priv->rxirq);
  up_disable_irq(priv->txirq);
  irq_detach(priv->rxirq);
  irq_detach(priv->txirq);
}

/****************************************************************************
 * Name: eusart_rxinterrupt
 *
 * Description:
 *   RX interrupt handler.  RXFL stays set while the RX FIFO holds a frame
 *   and must be cleared by software once the FIFO has been read; frames
 *   with parity or framing errors are in the FIFO like the others.
 *
 ****************************************************************************/

static int eusart_rxinterrupt(int irq, void *context, void *arg)
{
  struct uart_dev_s *dev = (struct uart_dev_s *)arg;
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  if ((priv->ien & EUSART_INT_RXFL) != 0)
    {
      uart_recvchars(dev);
    }

  eusart_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET,
                EUSART_INT_RXFL | EUSART_INT_RXFULL | EUSART_INT_RXOF |
                EUSART_INT_PERR | EUSART_INT_FERR);
  return OK;
}

/****************************************************************************
 * Name: eusart_txinterrupt
 *
 * Description:
 *   TX interrupt handler.  TXFL is set again at once if the TX FIFO still
 *   has room after it is cleared.
 *
 ****************************************************************************/

static int eusart_txinterrupt(int irq, void *context, void *arg)
{
  struct uart_dev_s *dev = (struct uart_dev_s *)arg;
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  if ((priv->ien & EUSART_INT_TXFL) != 0)
    {
      uart_xmitchars(dev);
    }

  eusart_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET,
                EUSART_INT_TXFL);
  return OK;
}

/****************************************************************************
 * Name: eusart_ioctl
 *
 * Description:
 *   All ioctl calls will be routed through this method
 *
 ****************************************************************************/

static int eusart_ioctl(struct file *filep, int cmd, unsigned long arg)
{
#ifdef CONFIG_SERIAL_TERMIOS
  struct inode *inode = filep->f_inode;
  struct uart_dev_s *dev = inode->i_private;
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;
  struct termios *termiosp = (struct termios *)arg;
  irqstate_t flags;
  uint32_t cfg0;
  uint32_t div;
  uint32_t ien;
  speed_t baud;
#endif
  int ret = OK;

  switch (cmd)
    {
#ifdef CONFIG_SERIAL_TERMIOS
      case TCGETS:
        {
          if (termiosp == NULL)
            {
              ret = -EINVAL;
              break;
            }

          termiosp->c_cflag =
            (priv->parity != 0 ? PARENB : 0) |
            (priv->parity == 1 ? PARODD : 0) |
            (priv->stop2 ? CSTOPB : 0) |
            (priv->bits == 7 ? CS7 : CS8);

          cfsetispeed(termiosp, priv->baud);
        }
        break;

      case TCSETS:
        {
          if (termiosp == NULL)
            {
              ret = -EINVAL;
              break;
            }

          /* Only 7 or 8 data bits, and no hardware flow control */

          if (((termiosp->c_cflag & CSIZE) != CS7 &&
               (termiosp->c_cflag & CSIZE) != CS8) ||
              (termiosp->c_cflag & CRTSCTS) != 0)
            {
              ret = -EINVAL;
              break;
            }

          baud = cfgetispeed(termiosp);
          ret  = eusart_divisor(priv->clkfreq, baud, &cfg0, &div);
          if (ret < 0)
            {
              break;
            }

          priv->bits   = (termiosp->c_cflag & CSIZE) == CS7 ? 7 : 8;
          priv->parity = (termiosp->c_cflag & PARENB) == 0 ? 0 :
                         (termiosp->c_cflag & PARODD) != 0 ? 1 : 2;
          priv->stop2  = (termiosp->c_cflag & CSTOPB) != 0;
          priv->baud   = baud;

          /* Reconfigure with the interrupts held off.  Frames still in
           * the FIFOs are lost: tcsetattr(TCSADRAIN) drains first.
           */

          flags = enter_critical_section();
          ien   = priv->ien;
          ret   = eusart_configure(priv);
          eusart_setien(priv, ien);
          leave_critical_section(flags);
        }
        break;
#endif

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: eusart_receive
 *
 * Description:
 *   Read one frame from the RX FIFO.
 *
 ****************************************************************************/

static int eusart_receive(struct uart_dev_s *dev, unsigned int *status)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  *status = 0;
  return (int)(eusart_getreg(priv, EFR32_EUSART_RXDATA_OFFSET) &
               EUSART_RXDATA_MASK);
}

/****************************************************************************
 * Name: eusart_rxint
 *
 * Description:
 *   Call to enable or disable RX interrupts
 *
 ****************************************************************************/

static void eusart_rxint(struct uart_dev_s *dev, bool enable)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;
  irqstate_t flags;
  uint32_t ien;

  flags = enter_critical_section();

  ien = priv->ien;
  if (enable)
    {
#ifndef CONFIG_SUPPRESS_SERIAL_INTS
      ien |= EUSART_INT_RXFL;
#endif
    }
  else
    {
      ien &= ~EUSART_INT_RXFL;
    }

  eusart_setien(priv, ien);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: eusart_rxavailable
 *
 * Description:
 *   Return true if the RX FIFO holds a frame
 *
 ****************************************************************************/

static bool eusart_rxavailable(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  return (eusart_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
          EUSART_STATUS_RXFL) != 0;
}

/****************************************************************************
 * Name: eusart_send
 *
 * Description:
 *   Write one frame to the TX FIFO
 *
 ****************************************************************************/

static void eusart_send(struct uart_dev_s *dev, int ch)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  eusart_putreg(priv, EFR32_EUSART_TXDATA_OFFSET, (uint32_t)ch);
}

/****************************************************************************
 * Name: eusart_txint
 *
 * Description:
 *   Call to enable or disable TX interrupts.  TXFL is set while the TX
 *   FIFO has room, so enabling it raises the interrupt at once.
 *
 ****************************************************************************/

static void eusart_txint(struct uart_dev_s *dev, bool enable)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;
  irqstate_t flags;
  uint32_t ien;

  flags = enter_critical_section();

  ien = priv->ien;
  if (enable)
    {
#ifndef CONFIG_SUPPRESS_SERIAL_INTS
      ien |= EUSART_INT_TXFL;
#endif
    }
  else
    {
      ien &= ~EUSART_INT_TXFL;
    }

  eusart_setien(priv, ien);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: eusart_txready
 *
 * Description:
 *   Return true if the TX FIFO has room for another frame
 *
 ****************************************************************************/

static bool eusart_txready(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  return (eusart_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
          EUSART_STATUS_TXFL) != 0;
}

/****************************************************************************
 * Name: eusart_txempty
 *
 * Description:
 *   Return true if the TX FIFO and the shift register are empty
 *
 ****************************************************************************/

static bool eusart_txempty(struct uart_dev_s *dev)
{
  struct efr32_eusart_s *priv = (struct efr32_eusart_s *)dev->priv;

  return (eusart_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
          EUSART_STATUS_TXC) != 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_eusart_serialinit
 *
 * Description:
 *   Register the EUSARTs used as UARTs: EUSART1 is /dev/ttyS1.
 *
 ****************************************************************************/

void efr32_eusart_serialinit(void)
{
#ifdef CONFIG_EFR32_EUSART1_ISUART
  uart_register("/dev/ttyS1", &g_eusart1port);
#endif
}

#endif /* USE_SERIALDRIVER && CONFIG_EFR32_EUSART_UART */
