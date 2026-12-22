/****************************************************************************
 * arch/x86_64/src/common/x86_64_addrenv.c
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
 * Address Environment Interfaces
 *
 * Low-level interfaces used in binfmt/ to instantiate tasks with address
 * environments.  These interfaces all operate on type arch_addrenv_t which
 * is an abstract representation of a task group's address environment and
 * must be defined in arch/arch.h if CONFIG_ARCH_ADDRENV is defined.
 *
 *   up_addrenv_create   - Create an address environment
 *   up_addrenv_destroy  - Destroy an address environment.
 *   up_addrenv_rss      - Count the pages in memory of an address
 *                         environment
 *   up_addrenv_vtext    - Returns the virtual base address of the .text
 *                         address environment
 *   up_addrenv_vdata    - Returns the virtual base address of the .bss/.data
 *                         address environment
 *   up_addrenv_heapsize - Returns the size of the initial heap allocation.
 *   up_addrenv_select   - Instantiate an address environment
 *   up_addrenv_clone    - Copy an address environment from one location to
 *                        another.
 *
 * Higher-level interfaces used by the tasking logic.  These interfaces are
 * used by the functions in sched/ and all operate on the thread which whose
 * group been assigned an address environment by up_addrenv_clone().
 *
 *   up_addrenv_attach   - Clone the address environment assigned to one TCB
 *                         to another.  This operation is done when a pthread
 *                         is created that share's the same address
 *                         environment.
 *   up_addrenv_detach   - Release the threads reference to an address
 *                         environment when a task/thread exits.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/compiler.h>
#include <nuttx/irq.h>
#include <nuttx/pgalloc.h>

#include <nuttx/spinlock.h>

#include <arch/arch.h>

#include "addrenv.h"
#include "pgalloc.h"
#include "x86_64_mmu.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* CONFIG_RAM_VSTART must be properly configured */

#if CONFIG_RAM_VSTART != 0x100000000
#  error CONFIG_RAM_VSTART != 0x100000000
#endif

/* For now we support mapping on PT level, so PD, PDT and PML4 are static.
 * Bit mask for PT is 0x001ff000.
 */

#if (CONFIG_ARCH_TEXT_VBASE != 0x0) && (CONFIG_ARCH_HEAP_VBASE != 0x0) && \
    (((CONFIG_ARCH_TEXT_VBASE & 0xffffffffffe00000) !=  \
      (CONFIG_ARCH_DATA_VBASE & 0xffffffffffe00000)) || \
     ((CONFIG_ARCH_TEXT_VBASE & 0xffffffffffe00000) !=  \
      (CONFIG_ARCH_HEAP_VBASE & 0xffffffffffe00000)))
#  error VBASE address must use the same PML4, PDT and PD
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: map_spgtables
 *
 * Description:
 *   Map vaddr to the static page tables.
 *
 * Input Parameters:
 *   addrenv - Describes the address environment
 *
 ****************************************************************************/

static void map_spgtables(arch_addrenv_t *addrenv, uintptr_t vaddr)
{
  int       i;
  uintptr_t prev;

  /* Start from PML4 */

  prev = x86_64_pgvaddr(addrenv->spgtables[0]);

  /* No mapping yet, create it */

  for (i = 0; i < (ARCH_SPGTS - 1); i++)
    {
      uintptr_t next = addrenv->spgtables[i + 1];

      mmu_ln_setentry(i, prev, next, vaddr, MMU_UPGT_FLAGS);
      prev = x86_64_pgvaddr(next);
    }
}

/****************************************************************************
 * Name: create_spgtables
 *
 * Description:
 *   Create the static page tables. Allocate memory for them and connect them
 *   together.
 *
 * Input Parameters:
 *   addrenv - Describes the address environment
 *
 * Returned value:
 *   Amount of pages created on success; a negated errno value on failure
 *
 ****************************************************************************/

static int create_spgtables(arch_addrenv_t *addrenv)
{
  int       i;
  uintptr_t paddr;

  for (i = 0; i < ARCH_SPGTS; i++)
    {
      paddr = mm_pgalloc(1);
      if (!paddr)
        {
          return -ENOMEM;
        }

      /* Wipe the memory and assign it */

      x86_64_pgwipe(paddr);
      addrenv->spgtables[i] = paddr;
    }

  /* Flush the data cache, so the changes are committed to memory */

  UP_DMB();
  return i;
}

/****************************************************************************
 * Name: copy_kernel_mappings
 *
 * Description:
 *   Copy kernel mappings to address environment. Expects that the user page
 *   table does not contain any mappings yet (as they will be wiped).
 *
 * Input Parameters:
 *   addrenv - Describes the address environment. The page tables must exist
 *      at this point.
 *
 * Returned value:
 *   None
 *
 ****************************************************************************/

static void copy_kernel_mappings(arch_addrenv_t *addrenv)
{
  uintptr_t *pdpt = (uintptr_t *)x86_64_pgvaddr(addrenv->spgtables[1]);
  int        i;

  /* Kernel mapping - lower 1GB maps to 4GB-5GB */

  pdpt[4] = X86_PDPT_KERNEL_MAP;

  /* Inherit the boot identity mapping of the low 4GB. */

  for (i = 0; i < X86_MMU_LOWMEM_PDPTS; i++)
    {
      pdpt[i] = g_pdpt[i];
    }
}

/****************************************************************************
 * Name: create_region
 *
 * Description:
 *   Map a single region of memory to MMU. Assumes that the static page
 *   tables exist. Allocates the final level page tables and commits the
 *   region memory to physical memory.
 *
 * Input Parameters:
 *   addrenv - Describes the address environment
 *   vaddr - Base virtual address for the mapping
 *   size - Size of the region in bytes
 *   mmuflags - MMU flags to use
 *
 * Returned value:
 *   Amount of pages created on success; a negated errno value on failure
 *
 ****************************************************************************/

static int x86_64_create_region(arch_addrenv_t *addrenv, uintptr_t vaddr,
                                size_t size, uint32_t mmuflags)
{
  uintptr_t ptlast;
  uintptr_t ptprev;
  uintptr_t paddr;
  uint32_t  ptlevel;
  int       npages;
  int       nmapped;

  /* Only one entry in PML4 supported now */

  DEBUGASSERT(vaddr + size < 0x8000000000);

  nmapped = 0;
  npages  = MM_NPAGES(size);

  /* The last static page level is PD */

  ptprev  = x86_64_pgvaddr(addrenv->spgtables[ARCH_SPGTS - 1]);
  ptlevel = ARCH_SPGTS - 1;

  if (npages == 0)
    {
      return 0;
    }

  /* Create mappings for the lower level tables */

  map_spgtables(addrenv, vaddr);

  /* Begin allocating memory for the page tables.  Each PT is filled from
   * the index of vaddr in it.
   */

  while (nmapped < size)
    {
      /* Get the current final level entry (PT) corresponding to this vaddr */

      paddr = mmu_pte_to_paddr(mmu_ln_getentry(ptlevel, ptprev, vaddr));
      if (!paddr)
        {
          /* Nothing yet, allocate one page for final level page table */

          paddr = mm_pgalloc(1);
          if (!paddr)
            {
              return -ENOMEM;
            }

          /* Map the page table to the prior level */

          mmu_ln_setentry(ptlevel, ptprev, paddr, vaddr, MMU_UPGT_FLAGS);

          /* This is then used to map the final level */

          x86_64_pgwipe(paddr);
        }

      ptlast = x86_64_pgvaddr(paddr);

      /* Then allocate memory for the region data, up to the end of this
       * PT
       */

      do
        {
          paddr = mm_pgalloc(1);
          if (!paddr)
            {
              return -ENOMEM;
            }

          /* Wipe the physical page memory */

          x86_64_pgwipe(paddr);

          /* Then map the virtual address to the physical address (12 bit) */

          mmu_ln_setentry(ptlevel + 1, ptlast, paddr, vaddr, mmuflags);
          nmapped += MM_PGSIZE;
          vaddr   += MM_PGSIZE;
        }
      while (nmapped < size && X86_MMU_VADDR_INDEX(vaddr, ptlevel + 1) != 0);
    }

  /* Flush the data cache, so the changes are committed to memory */

  UP_DMB();
  return npages;
}

/****************************************************************************
 * Name: vaddr_is_shm
 *
 * Description:
 *   Check if a vaddr is part of the SHM area
 *
 * Input Parameters:
 *   vaddr - Virtual address to check
 *
 * Returned value:
 *   true if it is; false if not
 *
 ****************************************************************************/

static inline bool vaddr_is_shm(uintptr_t vaddr)
{
  /* Not supported yet */

  UNUSED(vaddr);
  return false;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_addrenv_create
 *
 * Description:
 *   This function is called when a new task is created in order to
 *   instantiate an address environment for the new task group.
 *   up_addrenv_create() is essentially the allocator of the physical
 *   memory for the new task.
 *
 * Input Parameters:
 *   textsize - The size (in bytes) of the .text address environment needed
 *     by the task.  This region may be read/execute only.
 *   datasize - The size (in bytes) of the .data/.bss address environment
 *     needed by the task.  This region may be read/write only.  NOTE: The
 *     actual size of the data region that is allocated will include a
 *     OS private reserved region at the beginning.  The size of the
 *     private, reserved region is give by ARCH_DATA_RESERVE_SIZE.
 *   heapsize - The initial size (in bytes) of the heap address environment
 *     needed by the task.  This region may be read/write only.
 *   addrenv - The location to return the representation of the task address
 *     environment.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_create(size_t textsize, size_t datasize, size_t heapsize,
                      arch_addrenv_t *addrenv)
{
  uintptr_t resvbase;
  uintptr_t resvsize;
  uintptr_t textbase;
  uintptr_t database;
  uintptr_t heapbase;
  int       ret;

  DEBUGASSERT(addrenv);

  /* Initialize the address environment structure to all zeroes */

  memset(addrenv, 0, sizeof(arch_addrenv_t));

  /* Create the static page tables */

  ret = create_spgtables(addrenv);
  if (ret < 0)
    {
      serr("ERROR: Failed to create static page tables\n");
      goto errout;
    }

  /* Map the kernel memory for the user */

  copy_kernel_mappings(addrenv);

  /* Calculate the base addresses for convenience */

#if (CONFIG_ARCH_TEXT_VBASE != 0x0) && (CONFIG_ARCH_HEAP_VBASE != 0x0)
  resvbase = CONFIG_ARCH_DATA_VBASE;
  resvsize = ARCH_DATA_RESERVE_SIZE;
  textbase = CONFIG_ARCH_TEXT_VBASE;
  database = resvbase + MM_PGALIGNUP(resvsize);
  heapbase = CONFIG_ARCH_HEAP_VBASE;
#else
  resvbase = ARCH_ADDRENV_VBASE;
  resvsize = ARCH_DATA_RESERVE_SIZE;
  textbase = resvbase + MM_PGALIGNUP(resvsize);
  database = textbase + MM_PGALIGNUP(textsize);
  heapbase = database + MM_PGALIGNUP(datasize);
#endif

#if (CONFIG_ARCH_TEXT_VBASE != 0x0) && (CONFIG_ARCH_HEAP_VBASE != 0x0) && \
    (CONFIG_ARCH_TEXT_VBASE < CONFIG_ARCH_DATA_VBASE) && \
    (CONFIG_ARCH_DATA_VBASE < CONFIG_ARCH_HEAP_VBASE)
  /* The regions have fixed windows: the text up to the data, the data up to
   * the heap.  A region past its window would be mapped over the next one,
   * so a program that does not fit cannot run.
   */

  if (textbase + MM_PGALIGNUP(textsize) > CONFIG_ARCH_DATA_VBASE ||
      database + MM_PGALIGNUP(datasize) > CONFIG_ARCH_HEAP_VBASE)
    {
      berr("ERROR: text %zu or data %zu bytes do not fit\n",
           textsize, datasize);
      ret = -ENOMEM;
      goto errout;
    }
#endif

  /* Map the reserved area */

  ret = x86_64_create_region(addrenv, resvbase, resvsize, MMU_UDATA_FLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create reserved region: %d\n", ret);
      goto errout;
    }

  /* Map each region in turn */

  ret = x86_64_create_region(addrenv, textbase, textsize, MMU_UTEXT_FLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create .text region: %d\n", ret);
      goto errout;
    }

  ret = x86_64_create_region(addrenv, database, datasize, MMU_UDATA_FLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create .bss/.data region: %d\n", ret);
      goto errout;
    }

  ret = x86_64_create_region(addrenv, heapbase, heapsize, MMU_UDATA_FLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create heap region: %d\n", ret);
      goto errout;
    }

  /* Save the heap base and initial size allocated. These will be needed when
   * the heap data structures are initialized.
   */

  addrenv->heapvbase = heapbase;
  addrenv->heapsize = (size_t)ret << MM_PGSHIFT;

  /* Save the text base */

  addrenv->textvbase = textbase;

  /* Save the data base */

  addrenv->datavbase = database;

  /* Provide the cr3 value for context switch - point to PLT4 table */

  addrenv->cr3 = mmu_cr3_reg(addrenv->spgtables[0], 0);

  /* When all is set and done, flush the data caches */

  UP_DSB();
  UP_DMB();

#ifdef CONFIG_SMP
  x86_64_tlb_shootdown();
#endif

  return OK;

errout:
  up_addrenv_destroy(addrenv);
  return ret;
}

#ifdef CONFIG_ARCH_HAVE_FORK
/****************************************************************************
 * Name: vaddr_is_text
 *
 * Description:
 *   Check if a vaddr is part of the .text area, which is mapped read/execute
 *   while everything else is mapped read/write.  The two arms mirror exactly
 *   the two layouts up_addrenv_create() builds.
 *
 ****************************************************************************/

static inline bool vaddr_is_text(const arch_addrenv_t *addrenv,
                                 uintptr_t vaddr)
{
#if (CONFIG_ARCH_TEXT_VBASE != 0x0) && (CONFIG_ARCH_HEAP_VBASE != 0x0)
  UNUSED(addrenv);
  return vaddr >= CONFIG_ARCH_TEXT_VBASE && vaddr < ARCH_TEXT_VEND;
#else
  /* Contiguous layout:  the reserve sits below .text, and .data begins where
   * .text ends.
   */

  return vaddr >= addrenv->textvbase && vaddr < addrenv->datavbase;
#endif
}

/****************************************************************************
 * Name: up_addrenv_fork
 *
 * Description:
 *   Duplicate an address environment for POSIX fork().  The destination gets
 *   its own page tables and its own physical pages, holding a copy of the
 *   source's contents and mapped at the same virtual addresses.
 *
 *   The walk mirrors up_addrenv_destroy():  every page table (PT) the source
 *   has under its page directory is visited, and every page it maps is
 *   duplicated.  The copy is eager -- there is no copy-on-write -- so this
 *   needs as much free page memory as the parent occupies.
 *
 * Input Parameters:
 *   src  - The address environment to be duplicated.
 *   dest - The location to receive the duplicate.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_fork(const arch_addrenv_t *src, arch_addrenv_t *dest)
{
  uintptr_t *sptprev;
  uintptr_t *sptlast;
  uintptr_t  dptprev;
  uintptr_t *dptlast;
  uintptr_t  paddr;
  uintptr_t  vaddr;
  uintptr_t  pgvaddr;
  size_t     pdsize;
  int        i;
  int        j;
  int        ret;

  DEBUGASSERT(src && dest);

  memset(dest, 0, sizeof(arch_addrenv_t));

  /* Give the child its own static page tables and kernel mappings */

  ret = create_spgtables(dest);
  if (ret < 0)
    {
      berr("ERROR: Failed to create static page tables\n");
      goto errout;
    }

  copy_kernel_mappings(dest);

  /* The duplicate lives at the same virtual addresses as the original */

  dest->textvbase = src->textvbase;
  dest->datavbase = src->datavbase;
  dest->heapvbase = src->heapvbase;
  dest->heapsize  = src->heapsize;
  dest->cr3       = mmu_cr3_reg(dest->spgtables[0], 0);

  /* Make sure the source's page tables are visible before walking them */

  UP_DSB();
  UP_DMB();

  /* Each entry of the page directory -- the last static level -- covers one
   * page table's worth of address space.
   */

  vaddr   = ARCH_ADDRENV_VBASE;
  pdsize  = (size_t)X86_MMU_ENTRIES_PER_PGT * X86_MMU_PAGE_SIZE;
  sptprev = (uintptr_t *)x86_64_pgvaddr(src->spgtables[ARCH_SPGTS - 1]);
  dptprev = x86_64_pgvaddr(dest->spgtables[ARCH_SPGTS - 1]);

  if (sptprev == NULL || dptprev == 0)
    {
      ret = -EINVAL;
      goto errout;
    }

  for (i = 0; i < X86_MMU_ENTRIES_PER_PGT; i++, vaddr += pdsize)
    {
      sptlast = (uintptr_t *)x86_64_pgvaddr(mmu_pte_to_paddr(sptprev[i]));
      if (sptlast == NULL)
        {
          continue;
        }

      /* Hook the static tables up for this address, then give the child its
       * own page table here.
       */

      map_spgtables(dest, vaddr);

      paddr = mm_pgalloc(1);
      if (!paddr)
        {
          ret = -ENOMEM;
          goto errout;
        }

      x86_64_pgwipe(paddr);
      mmu_ln_setentry(ARCH_SPGTS - 1, dptprev, paddr, vaddr, MMU_UPGT_FLAGS);
      dptlast = (uintptr_t *)x86_64_pgvaddr(paddr);

      for (j = 0; j < X86_MMU_ENTRIES_PER_PGT; j++)
        {
          uintptr_t srcpage;
          uintptr_t destpage;

          srcpage = mmu_pte_to_paddr(sptlast[j]);
          if (!srcpage)
            {
              continue;
            }

          pgvaddr = vaddr + (uintptr_t)j * X86_MMU_PAGE_SIZE;

          if (vaddr_is_shm(pgvaddr))
            {
              /* Shared memory stays shared across fork().  Map the very same
               * page; up_addrenv_destroy() knows not to free SHM pages.
               */

              dptlast[j] = sptlast[j];
              continue;
            }

          destpage = mm_pgalloc(1);
          if (!destpage)
            {
              ret = -ENOMEM;
              goto errout;
            }

          memcpy((void *)x86_64_pgvaddr(destpage),
                 (const void *)x86_64_pgvaddr(srcpage), X86_MMU_PAGE_SIZE);

          mmu_ln_setentry(ARCH_SPGTS, (uintptr_t)dptlast, destpage, pgvaddr,
                          vaddr_is_text(src, pgvaddr) ? MMU_UTEXT_FLAGS
                                                      : MMU_UDATA_FLAGS);
        }
    }

  UP_DSB();
  UP_DMB();

#ifdef CONFIG_SMP
  x86_64_tlb_shootdown();
#endif

  return OK;

errout:
  up_addrenv_destroy(dest);
  return ret;
}
#endif /* CONFIG_ARCH_HAVE_FORK */

/****************************************************************************
 * Name: up_addrenv_destroy
 *
 * Description:
 *   This function is called when a final thread leaves the task group and
 *   the task group is destroyed.  This function then destroys the defunct
 *   address environment, releasing the underlying physical memory.
 *
 * Input Parameters:
 *   addrenv - The address environment to be destroyed.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_destroy(arch_addrenv_t *addrenv)
{
  /* Recursively destroy it all, need to table walk */

  uintptr_t *ptprev;
  uintptr_t *ptlast;
  uintptr_t  paddr;
  uintptr_t  vaddr;
  size_t     pgsize;
  int        i;
  int        j;

  DEBUGASSERT(addrenv);

  /* Make sure the caches are flushed before doing this */

  UP_DSB();
  UP_DMB();

  /* Things start from the beginning of the user virtual memory */

  vaddr  = ARCH_ADDRENV_VBASE;
  pgsize = X86_MMU_PAGE_SIZE;

  /* First destroy the allocated memory and the final level page table */

  ptprev = (uintptr_t *)x86_64_pgvaddr(addrenv->spgtables[ARCH_SPGTS - 1]);
  if (ptprev)
    {
      for (i = 0; i < X86_MMU_ENTRIES_PER_PGT; i++, vaddr += pgsize)
        {
          ptlast = (uintptr_t *)x86_64_pgvaddr(mmu_pte_to_paddr(ptprev[i]));
          if (ptlast)
            {
              if (!vaddr_is_shm(vaddr))
                {
                  /* Free the allocated pages, but not from SHM area */

                  for (j = 0; j < X86_MMU_ENTRIES_PER_PGT; j++)
                    {
                      paddr = mmu_pte_to_paddr(ptlast[j]);
                      if (paddr)
                        {
                          mm_pgfree(paddr, 1);
                        }
                    }
                }

              /* Regardless, free the page table itself */

              mm_pgfree(x86_64_pgpaddr((uintptr_t)ptlast), 1);
            }
        }
    }

  /* Then destroy the static tables */

  for (i = 0; i < ARCH_SPGTS; i++)
    {
      paddr = addrenv->spgtables[i];
      if (paddr)
        {
          mm_pgfree(paddr, 1);
        }
    }

  /* When all is set and done, flush the caches */

  UP_DSB();
  UP_DMB();

#ifdef CONFIG_SMP
  x86_64_tlb_shootdown();
#endif

  memset(addrenv, 0, sizeof(arch_addrenv_t));
  return OK;
}

/****************************************************************************
 * Name: up_addrenv_rss
 *
 * Description:
 *   See include/nuttx/arch.h.  The same tables as up_addrenv_destroy().
 *
 ****************************************************************************/

size_t up_addrenv_rss(arch_addrenv_t *addrenv)
{
  uintptr_t *ptprev;
  uintptr_t *ptlast;
  size_t     count = 0;
  int        i;
  int        j;

  DEBUGASSERT(addrenv);

  ptprev = (uintptr_t *)x86_64_pgvaddr(addrenv->spgtables[ARCH_SPGTS - 1]);
  if (ptprev)
    {
      for (i = 0; i < X86_MMU_ENTRIES_PER_PGT; i++)
        {
          ptlast = (uintptr_t *)x86_64_pgvaddr(mmu_pte_to_paddr(ptprev[i]));
          if (ptlast)
            {
              for (j = 0; j < X86_MMU_ENTRIES_PER_PGT; j++)
                {
                  if (mmu_pte_to_paddr(ptlast[j]) != 0)
                    {
                      count++;
                    }
                }
            }
        }
    }

  return count;
}

/****************************************************************************
 * Name: up_addrenv_vtext
 *
 * Description:
 *   Return the virtual address associated with the newly create .text
 *   address environment.  This function is used by the binary loaders in
 *   order get an address that can be used to initialize the new task.
 *
 * Input Parameters:
 *   addrenv - The representation of the task address environment previously
 *      returned by up_addrenv_create.
 *   vtext - The location to return the virtual address.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_vtext(arch_addrenv_t *addrenv, void **vtext)
{
  DEBUGASSERT(addrenv && vtext);
  *vtext = (void *)addrenv->textvbase;
  return OK;
}

/****************************************************************************
 * Name: up_addrenv_vdata
 *
 * Description:
 *   Return the virtual address associated with the newly create .text
 *   address environment.  This function is used by the binary loaders in
 *   order get an address that can be used to initialize the new task.
 *
 * Input Parameters:
 *   addrenv - The representation of the task address environment previously
 *      returned by up_addrenv_create.
 *   textsize - For some implementations, the text and data will be saved
 *      in the same memory region (read/write/execute) and, in this case,
 *      the virtual address of the data just lies at this offset into the
 *      common region.
 *   vdata - The location to return the virtual address.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_vdata(arch_addrenv_t *addrenv, uintptr_t textsize,
                     void **vdata)
{
  DEBUGASSERT(addrenv && vdata);
  *vdata = (void *)addrenv->datavbase;
  return OK;
}

/****************************************************************************
 * Name: up_addrenv_vheap
 *
 * Description:
 *   Return the heap virtual address associated with the newly created
 *   address environment.  This function is used by the binary loaders in
 *   order get an address that can be used to initialize the new task.
 *
 * Input Parameters:
 *   addrenv - The representation of the task address environment previously
 *      returned by up_addrenv_create.
 *   vheap - The location to return the virtual address.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
int up_addrenv_vheap(const arch_addrenv_t *addrenv, void **vheap)
{
  DEBUGASSERT(addrenv && vheap);
  *vheap = (void *)addrenv->heapvbase;
  return OK;
}
#endif

/****************************************************************************
 * Name: up_addrenv_heapsize
 *
 * Description:
 *   Return the initial heap allocation size.  That is the amount of memory
 *   allocated by up_addrenv_create() when the heap memory region was first
 *   created.  This may or may not differ from the heapsize parameter that
 *   was passed to up_addrenv_create()
 *
 * Input Parameters:
 *   addrenv - The representation of the task address environment previously
 *     returned by up_addrenv_create.
 *
 * Returned Value:
 *   The initial heap size allocated is returned on success; a negated
 *   errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
ssize_t up_addrenv_heapsize(const arch_addrenv_t *addrenv)
{
  DEBUGASSERT(addrenv);
  return (ssize_t)addrenv->heapsize;
}
#endif

/****************************************************************************
 * Name: up_addrenv_select
 *
 * Description:
 *   After an address environment has been established for a task (via
 *   up_addrenv_create()), this function may be called to instantiate
 *   that address environment in the virtual address space.  This might be
 *   necessary, for example, to load the code for the task from a file or
 *   to access address environment private data.
 *
 * Input Parameters:
 *   addrenv - The representation of the task address environment previously
 *     returned by up_addrenv_create.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_select(const arch_addrenv_t *addrenv)
{
  DEBUGASSERT(addrenv && addrenv->cr3);
  set_cr3(addrenv->cr3);
  return OK;
}

/****************************************************************************
 * Name: up_addrenv_select_kernel
 *
 * Description:
 *   Select the page tables of the kernel alone on this CPU: after the call
 *   the CPU uses no address environment of a process, and the address
 *   environment that it used before can be destroyed.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
int up_addrenv_select_kernel(void)
{
  /* The PML4 of the kernel: the processes have copies of it */

  set_cr3(mmu_cr3_reg((uintptr_t)&g_pml4_low, 0));
  return OK;
}
#endif

/****************************************************************************
 * Name: up_addrenv_coherent
 *
 * Description:
 *   Flush D-Cache and invalidate I-Cache in preparation for a change in
 *   address environments.  This should immediately precede a call to
 *   up_addrenv_select();
 *
 * Input Parameters:
 *   addrenv - Describes the address environment to be made coherent.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_coherent(const arch_addrenv_t *addrenv)
{
  /* Nothing needs to be done */

  return OK;
}

/****************************************************************************
 * Name: up_addrenv_clone
 *
 * Description:
 *   Duplicate an address environment.  This does not copy the underlying
 *   memory, only the representation that can be used to instantiate that
 *   memory as an address environment.
 *
 * Input Parameters:
 *   src - The address environment to be copied.
 *   dest - The location to receive the copied address environment.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_clone(const arch_addrenv_t *src, arch_addrenv_t *dest)
{
  DEBUGASSERT(src && dest);
  memcpy(dest, src, sizeof(arch_addrenv_t));
  return OK;
}

/****************************************************************************
 * Name: up_addrenv_attach
 *
 * Description:
 *   This function is called from the core scheduler logic when a thread
 *   is created that needs to share the address environment of its task
 *   group.
 *
 * Input Parameters:
 *   ptcb  - The tcb of the parent task.
 *   tcb   - The tcb of the thread needing the address environment.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_attach(struct tcb_s *ptcb, struct tcb_s *tcb)
{
  /* There is nothing that needs to be done */

  return OK;
}

/****************************************************************************
 * Name: up_addrenv_detach
 *
 * Description:
 *   This function is called when a task or thread exits in order to release
 *   its reference to an address environment.  The address environment,
 *   however, should persist until up_addrenv_destroy() is called when the
 *   task group is itself destroyed.  Any resources unique to this thread
 *   may be destroyed now.
 *
 * Input Parameters:
 *   tcb - The TCB of the task or thread whose the address environment will
 *     be released.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_detach(struct tcb_s *tcb)
{
  /* There is nothing that needs to be done */

  return OK;
}

/****************************************************************************
 * Name: up_addrenv_find_page
 *
 * Description:
 *   Find physical page mapped to user virtual address from the address
 *   environment page directory.
 *
 * Input Parameters:
 *   addrenv - The user address environment.
 *   vaddr   - The user virtual address
 *
 * Returned Value:
 *   Page physical address on success; NULL on failure.
 *
 ****************************************************************************/

uintptr_t up_addrenv_find_page(arch_addrenv_t *addrenv, uintptr_t vaddr)
{
  uintptr_t lnvaddr;
  uintptr_t paddr;
  uint32_t  ptlevel;

  /* If vaddr is not user space, get out */

  if (!up_addrenv_user_vaddr(vaddr))
    {
      return 0;
    }

  /* Walk the tables as the MMU does, from the PML4 (level 0) to the PT
   * (level 3).  An entry that is not used is zero.
   */

  lnvaddr = x86_64_pgvaddr(addrenv->spgtables[0]);
  if (!lnvaddr)
    {
      return 0;
    }

  for (ptlevel = 0; ptlevel < X86_MMU_PT_LEVELS - 1; ptlevel++)
    {
      paddr = mmu_pte_to_paddr(mmu_ln_getentry(ptlevel, lnvaddr, vaddr));
      lnvaddr = x86_64_pgvaddr(paddr);
      if (!lnvaddr)
        {
          return 0;
        }
    }

  /* Got it, now convert it to physical page */

  return mmu_pte_to_paddr(mmu_ln_getentry(ptlevel, lnvaddr, vaddr));
}

/****************************************************************************
 * Name: up_addrenv_user_vaddr
 *
 * Description:
 *   Check if a virtual address is in user virtual address space.
 *
 ****************************************************************************/

bool up_addrenv_user_vaddr(uintptr_t vaddr)
{
  return (vaddr >= ARCH_ADDRENV_VBASE && vaddr <= ARCH_ADDRENV_VEND)
#ifdef CONFIG_ARCH_VMA_MAPPING
         || (vaddr >= CONFIG_ARCH_SHM_VBASE && vaddr <= ARCH_SHM_VEND)
#endif
         ;
}

/****************************************************************************
 * Name: up_addrenv_va_to_pa
 *
 * Description:
 *   Translate a virtual address through the active page tables; 0 when it
 *   is not mapped.
 *
 ****************************************************************************/

uintptr_t up_addrenv_va_to_pa(FAR void *va)
{
  uintptr_t vaddr   = (uintptr_t)va;
  uintptr_t lnvaddr = x86_64_pgvaddr(get_pml4());
  uintptr_t mask;
  uintptr_t pte;
  uint32_t  ptlevel;

  for (ptlevel = 0; ptlevel < X86_MMU_PT_LEVELS && lnvaddr; ptlevel++)
    {
      pte = mmu_ln_getentry(ptlevel, lnvaddr, vaddr);
      if ((pte & X86_PAGE_PRESENT) == 0)
        {
          break;
        }

      if (ptlevel == X86_MMU_PT_LEVELS - 1 ||
          (ptlevel > 0 && (pte & X86_PAGE_HUGE) != 0))
        {
          mask = ((uintptr_t)1 << X86_MMU_VADDR_SHIFT(ptlevel)) - 1;
          return (mmu_pte_to_paddr(pte) & ~mask) | (vaddr & mask);
        }

      lnvaddr = x86_64_pgvaddr(mmu_pte_to_paddr(pte));
    }

  return 0;
}
