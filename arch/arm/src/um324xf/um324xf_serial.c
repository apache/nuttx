/****************************************************************************
 * arch/arm/src/um324xf/um324xf_serial.c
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
#include <unistd.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#ifdef CONFIG_SERIAL_TERMIOS
#  include <termios.h>
#endif

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/mutex.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/serial/serial.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/um324xf_uart.h"
#include "um324xf_gpio.h"
#include "um324xf_lowputc.h"

#ifdef USE_SERIALDRIVER

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_UART0_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART0)
#  define CONSOLE_DEV g_uart0port
#elif defined(CONFIG_UART1_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART1)
#  define CONSOLE_DEV g_uart1port
#elif defined(CONFIG_UART2_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART2)
#  define CONSOLE_DEV g_uart2port
#elif defined(CONFIG_UART3_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART3)
#  define CONSOLE_DEV g_uart3port
#elif defined(CONFIG_UART4_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART4)
#  define CONSOLE_DEV g_uart4port
#elif defined(CONFIG_UART5_SERIAL_CONSOLE) && defined(CONFIG_UM324XF_UART5)
#  define CONSOLE_DEV g_uart5port
#endif

#ifndef BOARD_UART0_TX_GPIO
#  define BOARD_UART0_TX_GPIO 0
#endif
#ifndef BOARD_UART0_RX_GPIO
#  define BOARD_UART0_RX_GPIO 0
#endif
#ifndef BOARD_UART1_TX_GPIO
#  define BOARD_UART1_TX_GPIO 0
#endif
#ifndef BOARD_UART1_RX_GPIO
#  define BOARD_UART1_RX_GPIO 0
#endif
#ifndef BOARD_UART2_TX_GPIO
#  define BOARD_UART2_TX_GPIO 0
#endif
#ifndef BOARD_UART2_RX_GPIO
#  define BOARD_UART2_RX_GPIO 0
#endif
#ifndef BOARD_UART3_TX_GPIO
#  define BOARD_UART3_TX_GPIO 0
#endif
#ifndef BOARD_UART3_RX_GPIO
#  define BOARD_UART3_RX_GPIO 0
#endif
#ifndef BOARD_UART4_TX_GPIO
#  define BOARD_UART4_TX_GPIO 0
#endif
#ifndef BOARD_UART4_RX_GPIO
#  define BOARD_UART4_RX_GPIO 0
#endif
#ifndef BOARD_UART5_TX_GPIO
#  define BOARD_UART5_TX_GPIO 0
#endif
#ifndef BOARD_UART5_RX_GPIO
#  define BOARD_UART5_RX_GPIO 0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct um324xf_uart_s
{
  uintptr_t uartbase;
  mutex_t   cfglock;
  uint32_t  baud;
  uint32_t  ier;
  uint32_t  tx_gpio;
  uint32_t  rx_gpio;
  uint8_t   irq;
  uint8_t   parity;
  uint8_t   bits;
  uint8_t   ier_hold;
  bool      stopbits2;
  bool      hwflow;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  um324xf_setup(FAR struct uart_dev_s *dev);
static void um324xf_shutdown(FAR struct uart_dev_s *dev);
static int  um324xf_attach(FAR struct uart_dev_s *dev);
static void um324xf_detach(FAR struct uart_dev_s *dev);
static int  um324xf_interrupt(int irq, FAR void *context, FAR void *arg);
static int  um324xf_ioctl(FAR struct file *filep, int cmd,
                          unsigned long arg);
static int  um324xf_receive(FAR struct uart_dev_s *dev,
                            FAR unsigned int *status);
static void um324xf_rxint(FAR struct uart_dev_s *dev, bool enable);
static bool um324xf_rxavailable(FAR struct uart_dev_s *dev);
static void um324xf_send(FAR struct uart_dev_s *dev, int ch);
static void um324xf_txint(FAR struct uart_dev_s *dev, bool enable);
static bool um324xf_txready(FAR struct uart_dev_s *dev);
static bool um324xf_txempty(FAR struct uart_dev_s *dev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct uart_ops_s g_uart_ops =
{
  .setup       = um324xf_setup,
  .shutdown    = um324xf_shutdown,
  .attach      = um324xf_attach,
  .detach      = um324xf_detach,
  .ioctl       = um324xf_ioctl,
  .receive     = um324xf_receive,
  .rxint       = um324xf_rxint,
  .rxavailable = um324xf_rxavailable,
  .send        = um324xf_send,
  .txint       = um324xf_txint,
  .txready     = um324xf_txready,
  .txempty     = um324xf_txempty,
};

#ifdef CONFIG_UM324XF_UART0
static char g_uart0rxbuffer[CONFIG_UART0_RXBUFSIZE];
static char g_uart0txbuffer[CONFIG_UART0_TXBUFSIZE];
static struct um324xf_uart_s g_uart0priv =
{
  .uartbase  = UM324XF_UART0_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART0_BAUD,
  .tx_gpio   = BOARD_UART0_TX_GPIO,
  .rx_gpio   = BOARD_UART0_RX_GPIO,
  .irq       = UM324XF_IRQ_UART0,
  .parity    = CONFIG_UART0_PARITY,
  .bits      = CONFIG_UART0_BITS,
  .stopbits2 = CONFIG_UART0_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart0port =
{
  .recv      =
    {
      .size   = CONFIG_UART0_RXBUFSIZE,
      .buffer = g_uart0rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART0_TXBUFSIZE,
      .buffer = g_uart0txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart0priv,
};
#endif

#ifdef CONFIG_UM324XF_UART1
static char g_uart1rxbuffer[CONFIG_UART1_RXBUFSIZE];
static char g_uart1txbuffer[CONFIG_UART1_TXBUFSIZE];
static struct um324xf_uart_s g_uart1priv =
{
  .uartbase  = UM324XF_UART1_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART1_BAUD,
  .tx_gpio   = BOARD_UART1_TX_GPIO,
  .rx_gpio   = BOARD_UART1_RX_GPIO,
  .irq       = UM324XF_IRQ_UART1,
  .parity    = CONFIG_UART1_PARITY,
  .bits      = CONFIG_UART1_BITS,
  .stopbits2 = CONFIG_UART1_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart1port =
{
  .recv      =
    {
      .size   = CONFIG_UART1_RXBUFSIZE,
      .buffer = g_uart1rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART1_TXBUFSIZE,
      .buffer = g_uart1txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart1priv,
};
#endif

#ifdef CONFIG_UM324XF_UART2
static char g_uart2rxbuffer[CONFIG_UART2_RXBUFSIZE];
static char g_uart2txbuffer[CONFIG_UART2_TXBUFSIZE];
static struct um324xf_uart_s g_uart2priv =
{
  .uartbase  = UM324XF_UART2_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART2_BAUD,
  .tx_gpio   = BOARD_UART2_TX_GPIO,
  .rx_gpio   = BOARD_UART2_RX_GPIO,
  .irq       = UM324XF_IRQ_UART2,
  .parity    = CONFIG_UART2_PARITY,
  .bits      = CONFIG_UART2_BITS,
  .stopbits2 = CONFIG_UART2_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart2port =
{
  .recv      =
    {
      .size   = CONFIG_UART2_RXBUFSIZE,
      .buffer = g_uart2rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART2_TXBUFSIZE,
      .buffer = g_uart2txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart2priv,
};
#endif

#ifdef CONFIG_UM324XF_UART3
static char g_uart3rxbuffer[CONFIG_UART3_RXBUFSIZE];
static char g_uart3txbuffer[CONFIG_UART3_TXBUFSIZE];
static struct um324xf_uart_s g_uart3priv =
{
  .uartbase  = UM324XF_UART3_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART3_BAUD,
  .tx_gpio   = BOARD_UART3_TX_GPIO,
  .rx_gpio   = BOARD_UART3_RX_GPIO,
  .irq       = UM324XF_IRQ_UART3,
  .parity    = CONFIG_UART3_PARITY,
  .bits      = CONFIG_UART3_BITS,
  .stopbits2 = CONFIG_UART3_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart3port =
{
  .recv      =
    {
      .size   = CONFIG_UART3_RXBUFSIZE,
      .buffer = g_uart3rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART3_TXBUFSIZE,
      .buffer = g_uart3txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart3priv,
};
#endif

#ifdef CONFIG_UM324XF_UART4
static char g_uart4rxbuffer[CONFIG_UART4_RXBUFSIZE];
static char g_uart4txbuffer[CONFIG_UART4_TXBUFSIZE];
static struct um324xf_uart_s g_uart4priv =
{
  .uartbase  = UM324XF_UART4_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART4_BAUD,
  .tx_gpio   = BOARD_UART4_TX_GPIO,
  .rx_gpio   = BOARD_UART4_RX_GPIO,
  .irq       = UM324XF_IRQ_UART4,
  .parity    = CONFIG_UART4_PARITY,
  .bits      = CONFIG_UART4_BITS,
  .stopbits2 = CONFIG_UART4_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart4port =
{
  .recv      =
    {
      .size   = CONFIG_UART4_RXBUFSIZE,
      .buffer = g_uart4rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART4_TXBUFSIZE,
      .buffer = g_uart4txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart4priv,
};
#endif

#ifdef CONFIG_UM324XF_UART5
static char g_uart5rxbuffer[CONFIG_UART5_RXBUFSIZE];
static char g_uart5txbuffer[CONFIG_UART5_TXBUFSIZE];
static struct um324xf_uart_s g_uart5priv =
{
  .uartbase  = UM324XF_UART5_BASE,
  .cfglock   = NXMUTEX_INITIALIZER,
  .baud      = CONFIG_UART5_BAUD,
  .tx_gpio   = BOARD_UART5_TX_GPIO,
  .rx_gpio   = BOARD_UART5_RX_GPIO,
  .irq       = UM324XF_IRQ_UART5,
  .parity    = CONFIG_UART5_PARITY,
  .bits      = CONFIG_UART5_BITS,
  .stopbits2 = CONFIG_UART5_2STOP != 0,
  .hwflow    = false,
};

static uart_dev_t g_uart5port =
{
  .recv      =
    {
      .size   = CONFIG_UART5_RXBUFSIZE,
      .buffer = g_uart5rxbuffer,
    },
  .xmit      =
    {
      .size   = CONFIG_UART5_TXBUFSIZE,
      .buffer = g_uart5txbuffer,
    },
  .ops       = &g_uart_ops,
  .priv      = &g_uart5priv,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t um324xf_serialin(FAR struct um324xf_uart_s *priv,
                                        int offset)
{
  return getreg32(priv->uartbase + offset);
}

static inline void um324xf_serialout(FAR struct um324xf_uart_s *priv,
                                     int offset, uint32_t value)
{
  putreg32(value, priv->uartbase + offset);
}

static void um324xf_disableuartint(FAR struct um324xf_uart_s *priv)
{
  irqstate_t flags = enter_critical_section();

  priv->ier = 0;
  um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, 0);

  leave_critical_section(flags);
}

#if defined(CONSOLE_DEV) || defined(CONFIG_SERIAL_TERMIOS)
static void um324xf_holduartint(FAR struct um324xf_uart_s *priv)
{
  irqstate_t flags = enter_critical_section();

  priv->ier_hold++;
  um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, 0);

  leave_critical_section(flags);
}

static void um324xf_releaseuartint(FAR struct uart_dev_s *dev, bool kick_tx)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  irqstate_t flags = enter_critical_section();

  DEBUGASSERT(priv->ier_hold > 0);
  priv->ier_hold--;
  if (priv->ier_hold == 0)
    {
      um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, priv->ier);
      if (kick_tx && (priv->ier & UART_IER_ETBEI) != 0)
        {
          uart_xmitchars(dev);
        }
    }

  leave_critical_section(flags);
}
#endif

static int um324xf_setup(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  int ret;

  if (priv->tx_gpio != 0)
    {
      um324xf_configgpio(priv->tx_gpio);
    }

  if (priv->rx_gpio != 0)
    {
      um324xf_configgpio(priv->rx_gpio);
    }

  ret = um324xf_uart_configure(priv->uartbase, priv->baud, priv->parity,
                               priv->bits, priv->stopbits2, priv->hwflow,
                               true);
  if (ret == OK)
    {
      priv->ier_hold = 0;
      priv->ier      = um324xf_serialin(priv, UM324XF_UART_IER_OFFSET);
    }

  return ret;
}

static void um324xf_shutdown(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  um324xf_disableuartint(priv);
}

static int um324xf_attach(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  int ret;

  ret = irq_attach(priv->irq, um324xf_interrupt, dev);
  if (ret == OK)
    {
      up_enable_irq(priv->irq);
    }

  return ret;
}

static void um324xf_detach(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  up_disable_irq(priv->irq);
  irq_detach(priv->irq);
}

static int um324xf_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct uart_dev_s *dev = (FAR struct uart_dev_s *)arg;
  FAR struct um324xf_uart_s *priv;
  uint32_t iid;
  int passes;

  UNUSED(irq);
  UNUSED(context);
  DEBUGASSERT(dev != NULL && dev->priv != NULL);
  priv = (FAR struct um324xf_uart_s *)dev->priv;

  for (passes = 0; passes < 16; passes++)
    {
      iid = um324xf_serialin(priv, UM324XF_UART_IIR_OFFSET) &
            UART_IIR_IID_MASK;

      if (iid == UART_IIR_IID_NONE)
        {
          break;
        }

      switch (iid)
        {
          case UART_IIR_IID_RXNE:
            uart_recvchars(dev);
            break;

          case UART_IIR_IID_TIMEOUT:
            if ((um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET) &
                 UART_LSR_DR) != 0)
              {
                uart_recvchars(dev);
              }
            else
              {
                /* Dummy read of RBR clears stale character-timeout IRQ */

                (void)um324xf_serialin(priv, UM324XF_UART_RBR_OFFSET);
              }
            break;

          case UART_IIR_IID_TXE:
            uart_xmitchars(dev);
            break;

          case UART_IIR_IID_LINE:
            (void)um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET);
            break;

          case UART_IIR_IID_BUSY:

            /* DesignWare 16550 busy-detect IRQ is cleared by reading USR */

            (void)um324xf_serialin(priv, UM324XF_UART_USR_OFFSET);
            break;

          default:
            (void)um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET);
            (void)um324xf_serialin(priv, UM324XF_UART_USR_OFFSET);
            break;
        }
    }

  return OK;
}

static int um324xf_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct uart_dev_s *dev = inode->i_private;
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  int ret = OK;

#if !defined(CONFIG_SERIAL_TERMIOS) && !defined(CONFIG_SERIAL_TIOCSERGSTRUCT)
  UNUSED(arg);
#endif

  switch (cmd)
    {
#ifdef CONFIG_SERIAL_TIOCSERGSTRUCT
      case TIOCSERGSTRUCT:
        {
          FAR struct um324xf_uart_s *user =
            (FAR struct um324xf_uart_s *)arg;

          if (user == NULL)
            {
              ret = -EINVAL;
            }
          else
            {
              memcpy(user, priv, sizeof(struct um324xf_uart_s));
            }
        }
        break;
#endif

#ifdef CONFIG_SERIAL_TERMIOS
      case TCGETS:
        {
          FAR struct termios *termiosp = (FAR struct termios *)arg;

          if (termiosp == NULL)
            {
              ret = -EINVAL;
              break;
            }

          ret = nxmutex_lock(&priv->cfglock);
          if (ret < 0)
            {
              break;
            }

          termiosp->c_cflag = 0;

          if (priv->parity == 1)
            {
              termiosp->c_cflag |= (PARENB | PARODD);
            }
          else if (priv->parity == 2)
            {
              termiosp->c_cflag |= PARENB;
            }

          if (priv->stopbits2)
            {
              termiosp->c_cflag |= CSTOPB;
            }

          if (priv->hwflow)
            {
              termiosp->c_cflag |= CRTSCTS;
            }

          switch (priv->bits)
            {
              case 5:
                termiosp->c_cflag |= CS5;
                break;
              case 6:
                termiosp->c_cflag |= CS6;
                break;
              case 7:
                termiosp->c_cflag |= CS7;
                break;
              case 8:
              default:
                termiosp->c_cflag |= CS8;
                break;
            }

          cfsetispeed(termiosp, priv->baud);
          nxmutex_unlock(&priv->cfglock);
        }
        break;

      case TCSETS:
        {
          FAR struct termios *termiosp = (FAR struct termios *)arg;
          uint32_t baud;
          uint8_t parity;
          uint8_t nbits;
          bool stop2;
          bool hwflow;

          if (termiosp == NULL)
            {
              ret = -EINVAL;
              break;
            }

          baud = cfgetispeed(termiosp);

          switch (termiosp->c_cflag & CSIZE)
            {
              case CS5:
                nbits = 5;
                break;
              case CS6:
                nbits = 6;
                break;
              case CS7:
                nbits = 7;
                break;
              case CS8:
              default:
                nbits = 8;
                break;
            }

          if ((termiosp->c_cflag & PARENB) != 0)
            {
              parity = ((termiosp->c_cflag & PARODD) != 0) ? 1 : 2;
            }
          else
            {
              parity = 0;
            }

          stop2  = (termiosp->c_cflag & CSTOPB) != 0;
          hwflow = (termiosp->c_cflag & CRTSCTS) != 0;

          /* Serialize concurrent termios calls on this port without
           * waiting on dev->xmit.lock (which a flow-stalled writer may
           * hold) and keep global interrupts enabled during BUSY polling.
           */

          ret = nxmutex_lock(&priv->cfglock);
          if (ret < 0)
            {
              break;
            }

          um324xf_holduartint(priv);

          ret = um324xf_uart_configure(priv->uartbase, baud, parity,
                                       nbits, stop2, hwflow, false);
          if (ret == OK)
            {
              priv->baud      = baud;
              priv->parity    = parity;
              priv->bits      = nbits;
              priv->stopbits2 = stop2;
              priv->hwflow    = hwflow;
            }

          um324xf_releaseuartint(dev, true);
          nxmutex_unlock(&priv->cfglock);
        }
        break;
#endif /* CONFIG_SERIAL_TERMIOS */

      case TIOCSBRK:
        {
          irqstate_t flags = enter_critical_section();
          uint32_t lcr = um324xf_serialin(priv, UM324XF_UART_LCR_OFFSET);

          um324xf_serialout(priv, UM324XF_UART_LCR_OFFSET,
                            lcr | UART_LCR_BC);
          leave_critical_section(flags);
        }
        break;

      case TIOCCBRK:
        {
          irqstate_t flags = enter_critical_section();
          uint32_t lcr = um324xf_serialin(priv, UM324XF_UART_LCR_OFFSET);

          um324xf_serialout(priv, UM324XF_UART_LCR_OFFSET,
                            lcr & ~UART_LCR_BC);
          leave_critical_section(flags);
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

static int um324xf_receive(FAR struct uart_dev_s *dev,
                           FAR unsigned int *status)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  uint32_t rbr;

  *status = um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET);
  rbr     = um324xf_serialin(priv, UM324XF_UART_RBR_OFFSET);
  return (int)(rbr & 0xffu);
}

static void um324xf_rxint(FAR struct uart_dev_s *dev, bool enable)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  irqstate_t flags = enter_critical_section();

  if (enable)
    {
      priv->ier |= (UART_IER_ERBFI | UART_IER_ELSI);
    }
  else
    {
      priv->ier &= ~(UART_IER_ERBFI | UART_IER_ELSI);
    }

  if (priv->ier_hold == 0)
    {
      um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, priv->ier);
    }

  leave_critical_section(flags);
}

static bool um324xf_rxavailable(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  return (um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET) &
          UART_LSR_DR) != 0;
}

static void um324xf_send(FAR struct uart_dev_s *dev, int ch)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  um324xf_serialout(priv, UM324XF_UART_THR_OFFSET, (uint32_t)ch & 0xffu);
}

static void um324xf_txint(FAR struct uart_dev_s *dev, bool enable)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;
  irqstate_t flags = enter_critical_section();

  if (enable)
    {
      priv->ier |= UART_IER_ETBEI;
      if (priv->ier_hold == 0)
        {
          um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, priv->ier);
          uart_xmitchars(dev);
        }
    }
  else
    {
      priv->ier &= ~UART_IER_ETBEI;
      if (priv->ier_hold == 0)
        {
          um324xf_serialout(priv, UM324XF_UART_IER_OFFSET, priv->ier);
        }
    }

  leave_critical_section(flags);
}

static bool um324xf_txready(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  return (um324xf_serialin(priv, UM324XF_UART_USR_OFFSET) &
          UART_USR_TFNF) != 0;
}

static bool um324xf_txempty(FAR struct uart_dev_s *dev)
{
  FAR struct um324xf_uart_s *priv = (FAR struct um324xf_uart_s *)dev->priv;

  return (um324xf_serialin(priv, UM324XF_UART_LSR_OFFSET) &
          UART_LSR_TEMT) != 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_earlyserialinit
 ****************************************************************************/

#ifdef USE_EARLYSERIALINIT
void arm_earlyserialinit(void)
{
  /* Non-console UARTs remain clock-gated until um324xf_setup() enables
   * their APB clock; only touch the active early console UART here.
   */

#ifdef CONSOLE_DEV
  um324xf_disableuartint((FAR struct um324xf_uart_s *)CONSOLE_DEV.priv);
  CONSOLE_DEV.isconsole = true;
  um324xf_setup(&CONSOLE_DEV);
#endif
}
#endif

/****************************************************************************
 * Name: arm_serialinit
 *
 * Description:
 *   Register /dev/console and deterministic 1:1 /dev/ttyS0..ttyS5 devices
 *   corresponding to hardware UART0..UART5 (schematic UART1..UART6).
 *
 ****************************************************************************/

void arm_serialinit(void)
{
#ifdef CONSOLE_DEV
  uart_register("/dev/console", &CONSOLE_DEV);
#endif

#ifdef CONFIG_UM324XF_UART0
  uart_register("/dev/ttyS0", &g_uart0port);
#endif
#ifdef CONFIG_UM324XF_UART1
  uart_register("/dev/ttyS1", &g_uart1port);
#endif
#ifdef CONFIG_UM324XF_UART2
  uart_register("/dev/ttyS2", &g_uart2port);
#endif
#ifdef CONFIG_UM324XF_UART3
  uart_register("/dev/ttyS3", &g_uart3port);
#endif
#ifdef CONFIG_UM324XF_UART4
  uart_register("/dev/ttyS4", &g_uart4port);
#endif
#ifdef CONFIG_UM324XF_UART5
  uart_register("/dev/ttyS5", &g_uart5port);
#endif
}

/****************************************************************************
 * Name: up_putc
 ****************************************************************************/

void up_putc(int ch)
{
#ifdef CONSOLE_DEV
  FAR struct um324xf_uart_s *priv =
    (FAR struct um324xf_uart_s *)CONSOLE_DEV.priv;

  um324xf_holduartint(priv);
  arm_lowputc(ch);
  um324xf_releaseuartint(&CONSOLE_DEV, false);
#else
  UNUSED(ch);
#endif
}

#else /* !USE_SERIALDRIVER */

void up_putc(int ch)
{
  arm_lowputc(ch);
}

#endif /* USE_SERIALDRIVER */
