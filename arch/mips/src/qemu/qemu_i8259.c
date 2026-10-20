/****************************************************************************
 * arch/mips/src/qemu/qemu_i8259.c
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

#include <stdint.h>

#include <arch/irq.h>

#include "mips_internal.h"
#include "qemu_i8259.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* QEMU Malta gathers the ISA peripherals (the 16550 UARTs included) behind a
 * pair of cascaded i8259 PICs inside the PIIX4 south bridge.  The ISA I/O
 * window is at physical 0x18000000; the standard PC port numbers are reached
 * uncached through KSEG1.  The slave PIC is cascaded onto master line 2.
 */

#define ISA_IO_KSEG1          0xb8000000

#define PIC_MASTER_CMD        (ISA_IO_KSEG1 + 0x20)
#define PIC_MASTER_DATA       (ISA_IO_KSEG1 + 0x21)
#define PIC_SLAVE_CMD         (ISA_IO_KSEG1 + 0xa0)
#define PIC_SLAVE_DATA        (ISA_IO_KSEG1 + 0xa1)

#define PIC_CASCADE_IRQ       2       /* Slave is wired to master IRQ2 */

#define ICW1_ICW4             0x01    /* ICW4 will follow */
#define ICW1_INIT             0x10    /* Start init sequence */
#define ICW4_8086             0x01    /* 8086/88 mode */

#define OCW3_POLL             0x0c    /* Poll command: acknowledge + read level */
#define PIC_EOI               0x20    /* Non-specific end-of-interrupt */

#define POLL_PENDING          0x80    /* Poll word bit 7: an interrupt is pending */
#define POLL_LEVEL_MASK       0x07    /* Poll word bits 2:0: the pending level */

/* The vectors programmed into ICW2 only matter for an x86 CPU that reads the
 * i8259 vector from the bus; on MIPS the PIC just asserts the cascade line
 * and we issue a poll command to find the source, so any non-reserved base
 * works.
 */

#define PIC_MASTER_VECBASE    0x20
#define PIC_SLAVE_VECBASE     0x28

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline void pic_outb(uintptr_t port, uint8_t val)
{
  *(volatile uint8_t *)port = val;
}

static inline uint8_t pic_inb(uintptr_t port)
{
  return *(volatile uint8_t *)port;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qemu_i8259_initialize
 *
 * Description:
 *   Program both PICs into 8086 mode with every ISA line masked.  Individual
 *   lines are unmasked later through up_enable_irq().  The slave's cascade
 *   path (master IRQ2) is unmasked here so that any unmasked slave line can
 *   reach the CPU.
 *
 ****************************************************************************/

void qemu_i8259_initialize(void)
{
  /* ICW1: begin initialisation, ICW4 needed */

  pic_outb(PIC_MASTER_CMD, ICW1_INIT | ICW1_ICW4);
  pic_outb(PIC_SLAVE_CMD, ICW1_INIT | ICW1_ICW4);

  /* ICW2: vector base for each PIC */

  pic_outb(PIC_MASTER_DATA, PIC_MASTER_VECBASE);
  pic_outb(PIC_SLAVE_DATA, PIC_SLAVE_VECBASE);

  /* ICW3: tell master the slave is on IRQ2; tell slave its cascade
   * identity
   */

  pic_outb(PIC_MASTER_DATA, 1 << PIC_CASCADE_IRQ);
  pic_outb(PIC_SLAVE_DATA, PIC_CASCADE_IRQ);

  /* ICW4: 8086 mode */

  pic_outb(PIC_MASTER_DATA, ICW4_8086);
  pic_outb(PIC_SLAVE_DATA, ICW4_8086);

  /* OCW1: mask every line except the cascade, which must stay open for the
   * slave lines to propagate.
   */

  pic_outb(PIC_MASTER_DATA, (uint8_t)~(1 << PIC_CASCADE_IRQ));
  pic_outb(PIC_SLAVE_DATA, 0xff);
}

/****************************************************************************
 * Name: qemu_i8259_enable
 *
 * Description:
 *   Unmask one ISA line (0-15) at its PIC.
 *
 ****************************************************************************/

void qemu_i8259_enable(int isairq)
{
  uintptr_t port;
  uint8_t mask;

  if (isairq < 8)
    {
      port = PIC_MASTER_DATA;
    }
  else
    {
      port = PIC_SLAVE_DATA;
      isairq -= 8;
    }

  mask = pic_inb(port) & ~(1 << isairq);
  pic_outb(port, mask);
}

/****************************************************************************
 * Name: qemu_i8259_disable
 *
 * Description:
 *   Mask one ISA line (0-15) at its PIC.
 *
 ****************************************************************************/

void qemu_i8259_disable(int isairq)
{
  uintptr_t port;
  uint8_t mask;

  if (isairq < 8)
    {
      port = PIC_MASTER_DATA;
    }
  else
    {
      port = PIC_SLAVE_DATA;
      isairq -= 8;
    }

  mask = pic_inb(port) | (1 << isairq);
  pic_outb(port, mask);
}

/****************************************************************************
 * Name: qemu_i8259_poll
 *
 * Description:
 *   Return the highest-priority pending ISA line (0-15), or -1 if the
 *   cascade asserted with nothing latched (spurious).
 *
 *   A MIPS CPU never runs the INTA bus cycle that an x86 uses to make the
 *   PIC move a request from the IRR into the ISR, so reading the ISR here
 *   always comes back empty and the line is never acknowledged.  The OCW3
 *   poll command does that acknowledge in software: writing it latches the
 *   highest-priority pending request into the ISR and the following read
 *   returns a poll word (bit7 = pending, bits2:0 = level).
 *
 ****************************************************************************/

int qemu_i8259_poll(void)
{
  uint8_t poll;

  pic_outb(PIC_MASTER_CMD, OCW3_POLL);
  poll = pic_inb(PIC_MASTER_CMD);

  if ((poll & POLL_PENDING) == 0)
    {
      return -1;
    }

  if ((poll & POLL_LEVEL_MASK) == PIC_CASCADE_IRQ)
    {
      /* The master acknowledged its cascade line; the real source is on the
       * slave PIC, which needs its own poll to acknowledge and identify it.
       */

      pic_outb(PIC_SLAVE_CMD, OCW3_POLL);
      poll = pic_inb(PIC_SLAVE_CMD);

      if ((poll & POLL_PENDING) == 0)
        {
          return -1;
        }

      return 8 + (poll & POLL_LEVEL_MASK);
    }

  return poll & POLL_LEVEL_MASK;
}

/****************************************************************************
 * Name: qemu_i8259_eoi
 *
 * Description:
 *   Issue end-of-interrupt for one ISA line.  A slave line needs an EOI on
 *   both the slave and the master cascade line.
 *
 ****************************************************************************/

void qemu_i8259_eoi(int isairq)
{
  if (isairq >= 8)
    {
      pic_outb(PIC_SLAVE_CMD, PIC_EOI);
    }

  pic_outb(PIC_MASTER_CMD, PIC_EOI);
}
