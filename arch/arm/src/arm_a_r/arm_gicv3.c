/***************************************************************************
 * arch/arm/src/arm_a_r/arm_gicv3.c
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
 ***************************************************************************/

/***************************************************************************
 * Included Files
 ***************************************************************************/

#include <nuttx/config.h>
#include <nuttx/debug.h>
#include <assert.h>
#include <errno.h>
#include <stdlib.h>

#include <nuttx/arch.h>
#include <arch/arm_a_r/cp15.h>
#include <nuttx/pci/pci.h>
#include <arch/barriers.h>
#include <arch/irq.h>
#include <arch/chip/chip.h>
#include <arch/syscall.h>
#include <nuttx/bits.h>
#include <sched/sched.h>

#include "arm.h"
#include "arm_internal.h"
#include "arm.h"
#include "gic.h"

/***************************************************************************
 * Pre-processor Definitions
 ***************************************************************************/

#define MIN(_x,_y) ((_x<_y) ? _x : _y)

#define GICR_TYPER_NR_PPIS(r)                   \
  ({                                            \
    unsigned int __ppinum = ((r) >> 27) & 0x1f; \
    unsigned int __nr_ppis = 16;                \
    if (__ppinum == 1 || __ppinum == 2)         \
        {  __nr_ppis +=  __ppinum * 32;  }      \
    __nr_ppis;                                  \
  })

/* selects redistributor SGI_base for current core for PPI and SGI
 * selects distributor base for SPI
 * The macro translates to distributor base for GICv2 and GICv1
 */
#define GET_DIST_BASE(intid)  ((intid < GIC_SPI_INT_BASE) ?          \
                               (gic_get_rdist() + GICR_SGI_BASE_OFF) \
                               : GIC_DIST_BASE)

#define IGROUPR_VAL      0xFFFFFFFFU
#define IGROUPR_SGI_VAL  0xFFFFFFFFU

/* SGI group assignment bitmask:
 *   IGROUPR_SGI_SECURE_VAL bit=1 -> G1NS (non-secure)
 *   IGROUPR_SGI_SECURE_VAL bit=0 -> G1S  (secure)
 * Default: SGI0-11 are G1NS (0xFFF), SGI12-15 are G1S.
 *
 * Linux owns SGI0-7 for its architectural SMP IPIs, so an SGI raised
 * towards Linux must come from SGI8-11; hence the group boundary sits at
 * 12 rather than at 8.
 */

#define IGROUPR_SGI_SECURE_VAL 0x00000FFFU

#define INTBITS_ALL  GENMASK(GIC_NUM_INTR_PER_REG - 1, 0)

/***************************************************************************
 * Private Data
 ***************************************************************************/

/* Redistributor base addresses for each core */

static unsigned long g_gic_rdists[CPU_SETSIZE];
static volatile spinlock_t g_gic_lock = SP_UNLOCKED;

/***************************************************************************
 * Private Functions
 ***************************************************************************/

static inline void sys_clear_bit(unsigned long addr, unsigned int bit)
{
  uint32_t temp;

  temp = getreg32(addr);
  temp = temp & ~(BIT(bit));
  putreg32(temp, addr);
}

static inline unsigned long gic_get_rdist(void)
{
  return g_gic_rdists[this_cpu()];
}

/* Wait for register write pending
 * TODO: add timed wait
 */

static int gic_wait_rwp(uint32_t intid)
{
  uint32_t      rwp_mask;
  unsigned long base;

  if (intid < GIC_SPI_INT_BASE)
    {
      base        = (gic_get_rdist() + GICR_CTLR);
      rwp_mask    = BIT(GICR_CTLR_RWP);
    }
  else
    {
      base        = GICD_CTLR;
      rwp_mask    = BIT(GICD_CTLR_RWP);
    }

  while (getreg32(base) & rwp_mask)
    {
    }

  return 0;
}

static inline void arm_gic_write_irouter(uint64_t val, unsigned int intid)
{
  unsigned long addr = IROUTER(GET_DIST_BASE(intid), intid);

  /* Use two putreg32 instead of one putreg64, because when the neon option
   * is enabled, the compiler may optimize putreg64 to the neon vstr
   * instruction, which will cause a data abort.
   */

  putreg32((uint32_t)val, addr);
  putreg32((uint32_t)(val >> 32) , addr + 4);
}

void arm_gic_irq_set_priority(unsigned int intid, unsigned int prio,
                                uint32_t flags)
{
  uint32_t      mask  = BIT(intid & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t      idx   = intid / GIC_NUM_INTR_PER_REG;
  uint32_t      shift;
  uint32_t      val;
  unsigned long base = GET_DIST_BASE(intid);
  irqstate_t    irq_flags;

  /* Disable the interrupt */

  putreg32(mask, ICENABLER(base, idx));
  gic_wait_rwp(intid);

  /* PRIORITYR registers provide byte access */

  putreg8(prio & GIC_PRI_MASK, IPRIORITYR(base, intid));

  /* Interrupt type config */

  if (!GIC_IS_SGI(intid))
    {
      idx     = intid / GIC_NUM_CFG_PER_REG;
      shift   = (intid & (GIC_NUM_CFG_PER_REG - 1)) * 2;

      /* GICD_ICFGR requires full 32-bit RMW operations.
       * Each interrupt uses 2 bits; thus updates must be synchronized
       * to avoid losing configuration in concurrent environments.
       */

      irq_flags = spin_lock_irqsave(&g_gic_lock);

      val = getreg32(ICFGR(base, idx));
      val &= ~(GICD_ICFGR_MASK << shift);
      if (flags & IRQ_TYPE_EDGE)
        {
          val |= (GICD_ICFGR_TYPE << shift);
        }

      putreg32(val, ICFGR(base, idx));
      spin_unlock_irqrestore(&g_gic_lock, irq_flags);
    }
}

/***************************************************************************
 * Name: up_set_irq_type
 *
 * Description:
 *   Set the trigger type for the specified IRQ source and the current CPU.
 *
 *   Since this API is not supported on all architectures, it should be
 *   avoided in common implementations where possible.
 *
 * Input Parameters:
 *   irq  - The interrupt request to modify.
 *   mode - Level sensitive or edge sensitive
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value is returned on any failure.
 *
 ***************************************************************************/

int up_set_irq_type(int irq, int mode)
{
  uint32_t      idx  = irq / GIC_NUM_INTR_PER_REG;
  uint32_t      shift;
  uint32_t      val;
  unsigned long base = GET_DIST_BASE(irq);
  irqstate_t    irq_flags;

  if (!GIC_IS_SGI(irq))
    {
      idx   = irq / GIC_NUM_CFG_PER_REG;
      shift = (irq & (GIC_NUM_CFG_PER_REG - 1)) * 2;

      /* GICD_ICFGR requires full 32-bit RMW operations.
       * Each interrupt uses 2 bits; thus updates must be synchronized
       * to avoid losing configuration in concurrent environments.
       */

      irq_flags = spin_lock_irqsave(&g_gic_lock);
      val = getreg32(ICFGR(base, idx));
      val &= ~(GICD_ICFGR_MASK << shift);
      if (mode != IRQ_HIGH_LEVEL && mode != IRQ_LOW_LEVEL)
        {
          val |= (GICD_ICFGR_TYPE << shift);
        }

      putreg32(val, ICFGR(base, idx));
      spin_unlock_irqrestore(&g_gic_lock, irq_flags);
      return OK;
    }

  return -EINVAL;
}

void arm_gic_irq_enable(unsigned int intid)
{
  uint32_t mask = BIT(intid & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t idx  = intid / GIC_NUM_INTR_PER_REG;

  /* Re-enabling resets the route to this CPU.  Set a custom affinity only
   * after up_enable_irq().
   */

  if (GIC_IS_SPI(intid))
    {
      up_affinity_irq(intid, 1u << up_cpu_index());
    }

  putreg32(mask, ISENABLER(GET_DIST_BASE(intid), idx));
}

void arm_gic_irq_disable(unsigned int intid)
{
  uint32_t mask = BIT(intid & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t idx  = intid / GIC_NUM_INTR_PER_REG;

  putreg32(mask, ICENABLER(GET_DIST_BASE(intid), idx));

  /* poll to ensure write is complete */

  gic_wait_rwp(intid);
}

bool arm_gic_irq_is_enabled(unsigned int intid)
{
  uint32_t mask = BIT(intid & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t idx  = intid / GIC_NUM_INTR_PER_REG;
  uint32_t val;

  val = getreg32(ISENABLER(GET_DIST_BASE(intid), idx));

  return (val & mask) != 0;
}

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
void arm_gic_set_group(unsigned int intid, unsigned int group)
{
  uint32_t mask = BIT(intid & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t idx  = intid / GIC_NUM_INTR_PER_REG;
  unsigned long base = GET_DIST_BASE(intid);
  uint32_t igroupr_val;
  uint32_t igroupmodr_val;

  igroupr_val = getreg32(IGROUPR(base, idx));
  igroupmodr_val = getreg32(IGROUPMODR(base, idx));
  if (group == 0)
    {
      igroupr_val &= ~mask;
      igroupmodr_val &= ~mask;
    }
  else
    {
      igroupr_val |= mask;
      igroupmodr_val |= mask;
    }

  putreg32(igroupr_val, IGROUPR(base, idx));
  putreg32(igroupmodr_val, IGROUPMODR(base, idx));
}
#endif

#if defined(CONFIG_ARCH_TRUSTZONE_SECURE) || defined(CONFIG_ARCH_HIPRI_INTERRUPT)
static unsigned int arm_gic_get_active_group0(void)
{
  int intid;

  /* (Pending -> Active / AP) or (AP -> AP)
   * Read a Group 0 INTID on an interrupt acknowledge.
   */

  intid = CP15_GET(ICC_IAR0);

  return intid;
}

static void arm_gic_eoi_group0(unsigned int intid)
{
  /* Interrupt request deassertion from peripheral to GIC happens
   * by clearing interrupt condition by a write to the peripheral
   * register. It is desired that the write transfer is complete
   * before the core tries to change GIC state from 'AP/Active' to
   * a new state on seeing 'EOI write'.
   * Since ICC interface writes are not ordered against Device
   * memory writes, a barrier is required to ensure the ordering.
   * The dsb will also ensure *completion* of previous writes with
   * DEVICE nGnRnE attribute.
   */

  UP_DSB();

  /* (AP -> Pending) Or (Active -> Inactive) or (AP to AP) nested case
   * Write a Group 0 interrupt completion
   */

  CP15_SET(ICC_EOIR0, intid);
}
#endif

unsigned int arm_gic_get_active(void)
{
  int intid;

  /* (Pending -> Active / AP) or (AP -> AP) */

  intid = CP15_GET(ICC_IAR1);

  return intid;
}

void arm_gic_eoi(unsigned int intid)
{
  /* Interrupt request deassertion from peripheral to GIC happens
   * by clearing interrupt condition by a write to the peripheral
   * register. It is desired that the write transfer is complete
   * before the core tries to change GIC state from 'AP/Active' to
   * a new state on seeing 'EOI write'.
   * Since ICC interface writes are not ordered against Device
   * memory writes, a barrier is required to ensure the ordering.
   * The dsb will also ensure *completion* of previous writes with
   * DEVICE nGnRnE attribute.
   */

  UP_DSB();

  /* (AP -> Pending) Or (Active -> Inactive) or (AP to AP) nested case */

  CP15_SET(ICC_EOIR1, intid);
}

static int arm_gic_send_sgi(unsigned int sgi_id, uint64_t target_aff,
                              uint16_t target_list)
{
  uint32_t aff3;
  uint32_t aff2;
  uint32_t aff1;
  uint64_t sgi_val;
  uint32_t regval;

  ASSERT(GIC_IS_SGI(sgi_id));

  /* Extract affinity fields from target */

  aff1 = MPIDR_AFFLVL(target_aff, 1);
  aff2 = MPIDR_AFFLVL(target_aff, 2);
  aff3 = 0;

  sgi_val = GICV3_SGIR_VALUE(aff3, aff2, aff1, sgi_id, SGIR_IRM_TO_AFF,
                             target_list);

  UP_DSB();

  /* Read the IGROUPR0 value we set in `gicv3_cpuif_init` */

  regval = IGROUPR_SGI_VAL;

  if (regval & BIT(sgi_id))
    {
#ifdef CONFIG_ARCH_TRUSTZONE_SECURE
      /* In Secure state, ICC_SGI1R generates G1S (Secure Group 1).
       * To send G1NS from Secure, use ICC_ASGI1R instead.
       * Check IGROUPR_SGI_SECURE_VAL: bit=1 means G1NS for that SGI.
       */

      if (IGROUPR_SGI_SECURE_VAL & BIT(sgi_id))
        {
          CP15_SET64(ICC_ASGI1R, sgi_val); /* G1NS from Secure */
        }
      else
        {
          CP15_SET64(ICC_SGI1R, sgi_val);  /* G1S */
        }
#else
      CP15_SET64(ICC_SGI1R, sgi_val);     /* Group 1 */
#endif
    }
  else
    {
      CP15_SET64(ICC_SGI0R, sgi_val);     /* Group 0 */
    }

  UP_ISB();

  return 0;
}

int arm_gic_raise_sgi(unsigned int sgi_id, uint16_t target_list)
{
  uint64_t pre_cluster_id = UINT64_MAX;
  uint64_t curr_cluster_id;
  uint64_t curr_mpidr;
  uint16_t tlist = 0;
  uint16_t cpu = 0;
  uint16_t i;

  while ((i = ffs(target_list)))
    {
      target_list >>= i;

      curr_mpidr = arm_get_mpid(cpu + (i - 1));
      curr_cluster_id = MPID_TO_CLUSTER_ID(curr_mpidr);

      if (pre_cluster_id != UINT64_MAX &&
          pre_cluster_id != curr_cluster_id)
        {
          arm_gic_send_sgi(sgi_id, pre_cluster_id, tlist);
        }

      tlist |= 1U << (curr_mpidr & MPIDR_AFFLVL_MASK);

      cpu += i;
      pre_cluster_id = curr_cluster_id;
    }

  arm_gic_send_sgi(sgi_id, pre_cluster_id, tlist);

  return 0;
}

/* Wake up GIC redistributor.
 * clear ProcessorSleep and wait till ChildAsleep is cleared.
 * ProcessSleep to be cleared only when ChildAsleep is set
 * Check if redistributor is not powered already.
 */

static void gicv3_rdist_enable(unsigned long rdist)
{
  if (!(getreg32(rdist + GICR_WAKER) & BIT(GICR_WAKER_CA)))
    {
      return;
    }

  /* Power up sequence of the Redistributors for GIC600/GIC700
   * please check GICR_PWRR define at trm of GIC600/GIC700
   */

  putreg32(0x2, rdist + GICR_PWRR);

  sys_clear_bit(rdist + GICR_WAKER, GICR_WAKER_PS);

  while (getreg32(rdist + GICR_WAKER) & BIT(GICR_WAKER_CA))
    {
    }
}

/* Initialize the cpu interface. This should be called by each core. */

static void gicv3_cpuif_init(void)
{
  uint32_t      icc_sre;
  uint32_t      intid;
  unsigned long base = gic_get_rdist() + GICR_SGI_BASE_OFF;

  /* Disable all sgi ppi */

  putreg32(INTBITS_ALL, ICENABLER(base, 0));

  /* Any sgi/ppi intid ie. 0-31 will select GICR_CTRL */

  gic_wait_rwp(0);

  /* Configure all SGIs/PPIs as G1S or G1NS depending on
   * is run in EL1S or EL1NS respectively.
   * All interrupts will be delivered as irq
   */

#ifdef CONFIG_ARCH_TRUSTZONE_SECURE
  /* Secure state SGI/PPI group configuration:
   *   IGROUPR_SGI_SECURE_VAL bit=1 -> G1NS (non-secure)
   *   IGROUPR_SGI_SECURE_VAL bit=0 -> G1S  (secure, IRQ in S-EL1)
   * Default: SGI0-11 G1NS, SGI12-15 G1S, all PPIs G1S. SGI0-7 of the G1NS
   * range are Linux's architectural SMP IPIs.
   *
   * Per-interrupt overrides (e.g. PPI14 for NS timer) are handled
   * separately via up_secure_irq() after init.
   */

  putreg32(IGROUPR_SGI_SECURE_VAL, IGROUPR(base, 0));
  putreg32(~IGROUPR_SGI_SECURE_VAL, IGROUPMODR(base, 0));
#else
  putreg32(IGROUPR_SGI_VAL, IGROUPR(base, 0));
  putreg32(INTBITS_ALL, IGROUPMODR(base, 0));
#endif

  /* Configure default priorities for SGI 0:15 and PPI 0:15. */

  for (intid = 0; intid < GIC_SPI_INT_BASE;
       intid += GIC_NUM_PRI_PER_REG)
    {
      putreg32(GIC_INT_DEF_PRI_X4, IPRIORITYR(base, intid));
    }

  /* SGI12-15 are Secure Group 1 (G1S); give them the highest priority so
   * a secure interrupt can always preempt an active non-secure one.
   */

  putreg32(0x00000000, IPRIORITYR(base, 12));

  /* Configure PPIs as level triggered */

  putreg32(0, ICFGR(base, 1));

  /* Check if system interface can be enabled.
   * 'icc_sre_el3' needs to be configured at 'EL3'
   * to allow access to 'icc_sre_el1' at 'EL1'
   * eg: z_arch_el3_plat_init can be used by platform.
   */

  icc_sre = CP15_GET(ICC_SRE);

  if (!(icc_sre & ICC_SRE_ELX_SRE_BIT))
    {
      icc_sre =
        (icc_sre | ICC_SRE_ELX_SRE_BIT | ICC_SRE_ELX_DIB_BIT |
         ICC_SRE_ELX_DFB_BIT);
      CP15_SET(ICC_SRE, icc_sre);
      icc_sre = CP15_GET(ICC_SRE);

      ASSERT(icc_sre & ICC_SRE_ELX_SRE_BIT);
    }

  CP15_SET(ICC_PMR, GIC_IDLE_PRIO);

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  /* Allow group0 interrupts */

  CP15_SET(ICC_IGRPEN0, 1);
#endif

  /* Allow group1 interrupts */

  CP15_SET(ICC_IGRPEN1, 1);
}

static void gicv3_dist_init(void)
{
  unsigned int  num_ints;
  unsigned int  intid;
  unsigned int  idx;
  unsigned long base = GIC_DIST_BASE;
  uint32_t      regval;

  num_ints  = getreg32(GICD_TYPER);
  num_ints  &= GICD_TYPER_ITLINESNUM_MASK;
  num_ints  = (num_ints + 1) << 5;

  /* Disable the distributor */

  putreg32(0, GICD_CTLR);
  gic_wait_rwp(GIC_SPI_INT_BASE);

  /* The SPIs may be shared with other images, so only their group is set
   * here; each SPI is set up by its user through up_enable_irq(),
   * up_set_irq_type(), up_prioritize_irq() and up_secure_irq().
   */

  for (intid = GIC_SPI_INT_BASE; intid < num_ints;
       intid += GIC_NUM_INTR_PER_REG)
    {
      idx = intid / GIC_NUM_INTR_PER_REG;
      putreg32(IGROUPR_VAL, IGROUPR(base, idx));

#ifdef CONFIG_ARCH_TRUSTZONE_SECURE
      /* Secure state: default all SPIs to Group 1 Non-Secure
       * (IGROUPR=1, IGROUPMODR=0) so that normal world can receive
       * them. TEE-owned interrupts will be reconfigured to secure
       * group when they are attached via up_secure_irq().
       */

      putreg32(0x00000000, IGROUPMODR(base, idx));
#else
      putreg32(INTBITS_ALL, IGROUPMODR(base, idx));
#endif
    }

  /* wait for rwp on GICD */

  gic_wait_rwp(GIC_SPI_INT_BASE);

#if defined(CONFIG_ARCH_TRUSTZONE_SECURE) || \
    defined(CONFIG_ARCH_TRUSTZONE_NONSECURE)
  /* Reset priority 0 is the highest; a non-secure SPI left there would
   * outrank the secure interrupts, so give every SPI the default priority.
   */

  for (intid = GIC_SPI_INT_BASE; intid < num_ints;
       intid += GIC_NUM_PRI_PER_REG)
    {
      putreg32(GIC_INT_DEF_PRI_X4, IPRIORITYR(base, intid));
    }
#endif

  /* TODO: Some arrch64 Cortex-A core maybe without security state
   * it has different GIC configure with standard arrch64 A or R core
   */

#ifndef CONFIG_ARCH_HAVE_TRUSTZONE
  /* For GIC single security state(ARMv8-R), the config means
   * the GIC is under single security state which has
   * only two groups:
   *  group 0 and group 1.
   * Since the GICD_CTLR_ARE and GICD_CTRL_ARE_S share BIT(4), and
   * similarly the GICD_CTLR_ENABLE_G1 and GICD_CTLR_ENABLE_G1NS share
   * BIT(1), we can reuse them.
   */

  regval = BIT(GICD_CTRL_ARE_S) | BIT(GICD_CTLR_ENABLE_G1NS);

#  ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  regval |= BIT(GICD_CTLR_ENABLE_G0);
#  endif

#elif defined(CONFIG_ARCH_TRUSTZONE_SECURE)
  /* Secure state: enable ARE_S, Secure Group 1.
   * Also enable non-secure group1 forwarding so that
   * non-secure interrupts can be routed to normal world.
   */

  regval = BIT(GICD_CTRL_ARE_S) | BIT(GICD_CTLR_ENABLE_G1S) |
           BIT(GICD_CTRL_ARE_NS) | BIT(GICD_CTLR_ENABLE_G1NS);
#else
  /* Enable distributor with ARE */

  regval = BIT(GICD_CTRL_ARE_NS) | BIT(GICD_CTLR_ENABLE_G1NS);

#  ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  regval |= BIT(GICD_CTLR_ENABLE_G0);
#  endif
#endif

  putreg32(regval, GICD_CTLR);
#ifdef CONFIG_SMP
  /* Attach SGI interrupt handlers. This attaches the handler to all CPUs. */

  DEBUGVERIFY(irq_attach(GIC_SMP_SCHED, arm_smp_sched_handler, NULL));
  DEBUGVERIFY(irq_attach(GIC_CPU_CALL, nxsched_cpu_call_handler, NULL));
#endif
}

void up_enable_irq(int irq)
{
  arm_gic_irq_enable(irq);
}

void up_disable_irq(int irq)
{
  arm_gic_irq_disable(irq);
}

/***************************************************************************
 * Name: up_prioritize_irq
 *
 * Description:
 *   Set the priority of an IRQ.
 *
 *   Since this API is not supported on all architectures, it should be
 *   avoided in common implementations where possible.
 *
 ***************************************************************************/

int up_prioritize_irq(int irq, int priority)
{
  unsigned long base = GET_DIST_BASE(irq);

  DEBUGASSERT(irq >= 0 && irq < NR_IRQS &&
              priority >= 0 && priority <= 255);

  /* Ignore invalid interrupt IDs */

  if (irq >= 0 && irq < NR_IRQS)
    {
      /* PRIORITYR registers provide byte access */

      putreg8(priority & GIC_PRI_MASK, IPRIORITYR(base, irq));
      return OK;
    }

  return -EINVAL;
}

/***************************************************************************
 * Name: up_affinity_irq
 *
 * Description:
 *   Set an IRQ affinity by software.
 *
 ***************************************************************************/

void up_affinity_irq(int irq, cpu_set_t cpuset)
{
  if (GIC_IS_SPI(irq) && cpuset != 0)
    {
      /* Only support interrupt routing mode 0,
       * so routing to the first cpu in cpuset.
       */

      uint32_t mpid = arm_get_mpid(ffs(cpuset) - 1);

      arm_gic_write_irouter(mpid & MPIDR_ID_MASK, irq);
    }
}

/***************************************************************************
 * Name: up_trigger_irq
 *
 * Description:
 *   Perform a Software Generated Interrupt (SGI).  If CONFIG_SMP is
 *   selected, then the SGI is sent to all CPUs specified in the CPU set.
 *   That set may include the current CPU.
 *
 *   If CONFIG_SMP is not selected, the cpuset is ignored and SGI is sent
 *   only to the current CPU.
 *
 * Input Parameters
 *   irq    - The SGI interrupt ID (0-15)
 *   cpuset - The set of CPUs to receive the SGI
 *
 ***************************************************************************/

void up_trigger_irq(int irq, cpu_set_t cpuset)
{
  uint32_t  mask  = BIT(irq & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t  idx   = irq / GIC_NUM_INTR_PER_REG;

  if (GIC_IS_SGI(irq))
    {
#ifdef CONFIG_ARCH_TRUSTZONE_NONSECURE
      /* If this SGI is configured as secure (bit=0 in
       * IGROUPR_SGI_SECURE_VAL), REE cannot send it directly.
       * Use SMC to request the secure world to trigger it.
       */

      if (!(IGROUPR_SGI_SECURE_VAL & BIT(irq)))
        {
          struct arm_smccc_res res;

          arm_smccc_smc(ARM_SMCCC_NUTTX_SEND_SECURE_SGI,
                        irq, cpuset,
                        0, 0, 0, 0, 0, &res);
        }
      else
#endif
        {
          arm_gic_raise_sgi(irq, cpuset);
        }
    }
  else if (irq >= 0 && irq < NR_IRQS)
    {
      /* Write '1' to the corresponding bit in the distributor Interrupt
       * Set-Pending (ISPENDR)
       * GICD_ISPENDRn: Interrupt Set-Pending Registers
       */

      putreg32(mask, ISPENDR(GET_DIST_BASE(irq), idx));
    }
}

/***************************************************************************
 * Name: up_get_legacy_irq
 *
 * Description:
 *   Reserve vector for legacy PCI interrupts.
 *
 ***************************************************************************/

int up_get_legacy_irq(uint32_t devfn, uint8_t line, uint8_t pin)
{
#ifdef CONFIG_ARM_GICV3_LEGACY_IRQ
  uint8_t slot;
  uint8_t tmp;
  uint16_t domain;
  const char *ptr = CONFIG_ARM_GICV3_LEGACY_IRQ;
  int i = 0;

  /* Bare-metal has no firmware to program PCI_INTERRUPT_LINE, so the line
   * argument is unused; derive the IRQ from the interrupt pin and the INTx
   * swizzle instead.  A pin of 0 means the device does not use INTx, and
   * pin - 1 would underflow.
   */

  UNUSED(line);

  if (pin < 1 || pin > 4)
    {
      return -ENOTSUP;
    }

  slot = PCI_SLOT(devfn);
  tmp = (pin - 1 + slot) % 4;
  domain = PCI_DOMAIN(devfn);

  while (i != domain && ptr[0])
    {
      ptr++;
      if (':' == ptr[0])
        {
          ptr++;
          i++;
        }
    }

  if (ptr[0])
    {
      i = strtol(ptr, NULL, 0);
      return i >= 0 ? i + tmp : -ENOTSUP;
    }
#endif

  return -ENOTSUP;
}

/***************************************************************************
 * Name: arm_decodeirq
 *
 * Description:
 *   This function is called from the IRQ vector handler in arm_vectors.S.
 *   At this point, the interrupt has been taken and the registers have
 *   been saved on the stack.  This function simply needs to determine the
 *   the irq number of the interrupt and then to call arm_doirq to dispatch
 *   the interrupt.
 *
 *  Input Parameters:
 *   regs - A pointer to the register save area on the stack.
 ***************************************************************************/

uint32_t *arm_decodeirq(uint32_t *regs)
{
  int irq;

  /* Read the interrupt acknowledge register and get the interrupt ID */

  irq = arm_gic_get_active();

  /* Ignore spurions IRQs.  ICCIAR will report 1023 if there is no pending
   * interrupt.
   */

  DEBUGASSERT(irq < NR_IRQS || irq == 1023);
  if (irq < NR_IRQS)
    {
      /* Dispatch the interrupt */

      regs = arm_doirq(irq, regs);
    }

  /* Write to the end-of-interrupt register */

  arm_gic_eoi(irq);

  return regs;
}

static int gic_validate_dist_version(void)
{
  uint32_t typer;
  bool     has_rss;
  uint32_t reg = getreg32(GICD_PIDR2) & GICD_PIDR2_ARCH_MASK;
  int      spis;
  int      espis;

  if (reg == GICD_PIDR2_ARCH_GICV3)
    {
      sinfo("GICv3 version detect\n");
    }
  else if (reg == GICD_PIDR2_ARCH_GICV4)
    {
      sinfo("GICv4 version detect\n");
    }
  else
    {
      sinfo("No GIC version detect\n");
      return -ENODEV;
    }

  /* Find out how many interrupts are supported. */

  typer = getreg32(GICD_TYPER);
  spis  = MIN(GICD_TYPER_SPIS(typer), 1020U) - 32;
  espis = GICD_TYPER_ESPIS(typer);

  sinfo("GICD_TYPER = 0x%" PRIu32 "\n", typer);
  sinfo("%d SPIs implemented\n", spis);
  sinfo("%d Extended SPIs implemented\n", espis);

  has_rss = !!(typer & GICD_TYPER_RSS);
  sinfo("Distributor has %sRange Selector support\n", has_rss ? "" : "no ");

  if (typer & GICD_TYPER_MBIS)
    {
      sinfo("MBIs is present, But No support\n");
    }

  return 0;
}

static int gic_validate_redist_version(void)
{
  uint64_t      typer;
  unsigned int  ppi_nr;
  bool          has_vlpis       = true;
  bool          has_direct_lpi  = true;
  uint32_t      reg;
  unsigned long redist_base = gic_get_rdist();

  ppi_nr    = (~0U);
  reg       = getreg32(redist_base +
             GICR_PIDR2) & GICR_PIDR2_ARCH_MASK;
  if (reg != GICR_PIDR2_ARCH_GICV3 &&
             reg != GICR_PIDR2_ARCH_GICV4)
    {
      sinfo("No redistributor present 0x%lx\n", redist_base);
      return -ENODEV;
    }

  /* In AArch32, use 32bits accesses GICR_TYPER, in case that nuttx
   * run as vm, and hypervisor doesn't emulation strd.
   * Just like linux and zephyr.
   */

  typer           = getreg32(redist_base + GICR_TYPER);
  typer          |= (uint64_t)getreg32(redist_base + GICR_TYPER + 4) << 32;
  has_vlpis      &= !!(typer & GICR_TYPER_VLPIS);
  has_direct_lpi &= !!(typer & GICR_TYPER_DIRECTLPIS);
  ppi_nr          = MIN(GICR_TYPER_NR_PPIS(typer), ppi_nr);

  if (ppi_nr == (~0U))
    {
      ppi_nr = 0;
    }

  sinfo("GICR_TYPER = 0x%"PRIx64"\n", typer);
  sinfo("%d PPIs implemented\n", ppi_nr);
  sinfo("%sVLPI support, %sdirect LPI support\n", !has_vlpis ? "no " : "",
        !has_direct_lpi ? "no " : "");

  return 0;
}

static void arm_gic_init(void)
{
  uint8_t   cpu;
  int       err;

  cpu               = this_cpu();
  g_gic_rdists[cpu] = GIC_RDIST_BASE +
                      up_cpu_index() * CONFIG_GICR_OFFSET;

  err = gic_validate_redist_version();
  if (err)
    {
      sinfo("no redistributor detected, giving up ret=%d\n", err);
      return;
    }

  gicv3_rdist_enable(gic_get_rdist());

  gicv3_cpuif_init();

#ifdef CONFIG_SMP
  up_enable_irq(GIC_CPU_CALL);
  up_enable_irq(GIC_SMP_SCHED);
#endif
}

/***************************************************************************
 * Name: arm_gic_disable_irqs
 *
 * Description:
 *   Disable the secure or the non-secure interrupts by clearing the
 *   distributor control register enable bits of their groups.
 *
 * Input Parameters:
 *   secure - True to disable the secure interrupts (Group0 and Group1
 *            Secure), false to disable the non-secure ones.
 *
 * Returned Value:
 *   None
 *
 ***************************************************************************/

void arm_gic_disable_irqs(bool secure)
{
  uint32_t regval;
  uint32_t groups;

  if (secure)
    {
      groups = BIT(GICD_CTLR_ENABLE_G0) | BIT(GICD_CTLR_ENABLE_G1S);
    }
  else
    {
      groups = BIT(GICD_CTLR_ENABLE_G1NS);
    }

  regval  = getreg32(GICD_CTLR);
  regval &= ~groups;
  putreg32(regval, GICD_CTLR);
}

void arm_gic0_initialize(void)
{
  DEBUGASSERT(gic_validate_dist_version() == 0);

  gicv3_dist_init();
}

void arm_gic_initialize(void)
{
  arm_gic_init();
}

#ifdef CONFIG_ARM_HAVE_EL3_MONITOR
uint32_t *arm_decodefiq(uint32_t *regs)
{
  struct arm_smccc_res res;

  arm_smccc_smc(ARM_SMCCC_NUTTX_FOREIGN_INTR,
                0, 0, 0, 0, 0, 0, 0, &res);
  return regs;
}
#elif defined(CONFIG_ARCH_TRUSTZONE_SECURE) || defined(CONFIG_ARCH_HIPRI_INTERRUPT)
uint32_t *arm_decodefiq(uint32_t *regs)
{
  int irq;

  /* Read the Group 0 interrupt acknowledge register (ICC_IAR0)
   * for FIQ/Group 0 interrupts on GICv3.
   */

  irq = arm_gic_get_active_group0();

  /* Ignore spurious IRQs.  IAR will report 1023 if there is no pending
   * interrupt.
   */

  DEBUGASSERT(irq < NR_IRQS || irq >= 1022);

  if (irq < NR_IRQS)
    {
      /* Dispatch the interrupt */

#  ifdef CONFIG_ARCH_HIPRI_INTERRUPT
      regs = arm_dofiq(irq, regs);
#  else
      regs = arm_doirq(irq, regs);
#  endif
    }

  /* Write to the Group 0 end-of-interrupt register (ICC_EOIR0) */

  arm_gic_eoi_group0(irq);

  return regs;
}
#endif

#if defined(CONFIG_ARCH_TRUSTZONE_SECURE) || defined(CONFIG_ARCH_HIPRI_INTERRUPT)

/***************************************************************************
 * Name: up_set_secure_irq
 *
 * Description:
 *   Secure an IRQ
 *
 ***************************************************************************/

void up_secure_irq(int irq, bool secure)
{
  uint32_t mask      = BIT(irq & (GIC_NUM_INTR_PER_REG - 1));
  uint32_t idx       = irq / GIC_NUM_INTR_PER_REG;
  unsigned long base = GET_DIST_BASE(irq);
  unsigned int val;

  val = getreg32(IGROUPR(base, idx));

  if (secure)
    {
      val &= ~mask;   /* IGROUPR=0 */
    }
  else
    {
      val |= mask;    /* IGROUPR=1 */
    }

  putreg32(val, IGROUPR(base, idx));

#if defined(CONFIG_ARCH_TRUSTZONE_SECURE)
  /* In dual security state, IGROUPMODR selects between:
   *   secure:     IGROUPR=0, IGROUPMODR=1 -> Group 1 Secure (IRQ)
   *   non-secure: IGROUPR=1, IGROUPMODR=1 -> Group 1 Non-secure
   * Keep IGROUPMODR=1 for both cases so secure interrupts are
   * delivered as IRQ (Group 1 Secure) rather than FIQ (Group 0).
   */

  val = getreg32(IGROUPMODR(base, idx));
  val |= mask;
  putreg32(val, IGROUPMODR(base, idx));
#endif
}
#endif
