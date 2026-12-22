/****************************************************************************
 * arch/arm/src/arm_a_r/arm_addrenv_mmu.c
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
 *                         another.
 *
 * Higher-level interfaces used by the tasking logic.  These interfaces are
 * used by the functions in sched/ and all operate on the thread which whose
 * group been assigned an address environment by up_addrenv_clone().
 *
 *   up_addrenv_attach   - Clone the address environment assigned to one TCB
 *                         to another.  This operation is done when a pthread
 *                         is created that share's the same group address
 *                         environment.
 *   up_addrenv_detach   - Release the thread's reference to an address
 *                         environment when a task/thread exits.
 *
 * CONFIG_ARCH_STACK_DYNAMIC=y indicates that the user process stack resides
 * in its own address space.  This options is also *required* if
 * CONFIG_BUILD_KERNEL and CONFIG_LIBC_EXECFUNCS are selected.  Why?
 * Because the caller's stack must be preserved in its own address space
 * when we instantiate the environment of the new process in order to
 * initialize it.
 *
 * NOTE: The naming of the CONFIG_ARCH_STACK_DYNAMIC selection implies that
 * dynamic stack allocation is supported.  Certainly this option must be set
 * if dynamic stack allocation is supported by a platform.  But the more
 * general meaning of this configuration environment is simply that the
 * stack has its own address space.
 *
 * If CONFIG_ARCH_STACK_DYNAMIC=y is selected then the platform specific
 * code must export these additional interfaces:
 *
 *   up_addrenv_ustackalloc  - Create a stack address environment
 *   up_addrenv_ustackfree   - Destroy a stack address environment.
 *   up_addrenv_vustack      - Returns the virtual base address of the stack
 *   up_addrenv_ustackselect - Instantiate a stack address environment
 *
 * If CONFIG_ARCH_KERNEL_STACK is selected, then each user process will have
 * two stacks:  (1) a large (and possibly dynamic) user stack and (2) a
 * smaller kernel stack.  However, this option is *required* if both
 * CONFIG_BUILD_KERNEL and CONFIG_LIBC_EXECFUNCS are selected.  Why?  Because
 * when we instantiate and initialize the address environment of the new
 * user process, we will temporarily lose the address environment of the old
 * user process, including its stack contents.  The kernel C logic will crash
 * immediately with no valid stack in place.
 *
 * If CONFIG_ARCH_KERNEL_STACK=y is selected then the platform specific
 * code must export these additional interfaces:
 *
 *   up_addrenv_kstackalloc  - Create a stack in the kernel address
 *                             environment
 *   up_addrenv_kstackfree   - Destroy the kernel stack.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <string.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/pgalloc.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>

#include "pgalloc.h"
#include "mmu.h"
#include "cp15_cacheops.h"
#include "addrenv.h"

#ifdef CONFIG_ARCH_ADDRENV

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration */

#if (CONFIG_ARCH_TEXT_VBASE & SECTION_MASK) != 0
#  error CONFIG_ARCH_TEXT_VBASE not aligned to section boundary
#endif

#if (CONFIG_ARCH_DATA_VBASE & SECTION_MASK) != 0
#  error CONFIG_ARCH_DATA_VBASE not aligned to section boundary
#endif

#if (CONFIG_ARCH_HEAP_VBASE & SECTION_MASK) != 0
#  error CONFIG_ARCH_HEAP_VBASE not aligned to section boundary
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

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
  size_t npage = MM_NPAGES(PGTABLE_SIZE);
  int ret;

  binfo("addrenv=%p textsize=%lu datasize=%lu heapsize=%lu\n",
        addrenv,
        (unsigned long)textsize,
        (unsigned long)datasize,
        (unsigned long)heapsize);

  DEBUGASSERT(addrenv);

  /* Initialize the address environment structure to all zeroes */

  memset(addrenv, 0, sizeof(arch_addrenv_t));

  addrenv->l1table = (uintptr_t *)mm_pgalloc_align(npage, npage);
  if (addrenv->l1table == NULL)
    {
      ret = -ENOMEM;
      goto errout;
    }

  memcpy(addrenv->l1table, (void *)PGTABLE_BASE_VADDR, PGTABLE_SIZE);

  /* Back the allocation up with physical pages and set up the level 2
   * mapping (which of course does nothing until the L2 page table is hooked
   * into the L1 page table).
   */

  /* Allocate .text space pages */

  addrenv->textvbase = CONFIG_ARCH_TEXT_VBASE;
  addrenv->datavbase = CONFIG_ARCH_DATA_VBASE;
  addrenv->heapvbase = CONFIG_ARCH_HEAP_VBASE;
#ifdef CONFIG_ARCH_VMA_MAPPING
  addrenv->shmvbase  = CONFIG_ARCH_SHM_VBASE;
#endif

  ret = arm_addrenv_create_region(addrenv->l1table, ARCH_TEXT_NSECTS,
                                  CONFIG_ARCH_TEXT_VBASE, textsize,
                                  MMU_L2_UTEXTFLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create .text region: %d\n", ret);
      goto errout;
    }

  /* Allocate .bss/.data space pages.  NOTE that a configurable offset is
   * added to the allocated size.  This is matched by the offset that is
   * used when reporting the virtual data address in up_addrenv_vdata().
   */

  ret = arm_addrenv_create_region(addrenv->l1table, ARCH_DATA_NSECTS,
                                  CONFIG_ARCH_DATA_VBASE,
                                  datasize + ARCH_DATA_RESERVE_SIZE,
                                  MMU_L2_UDATAFLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create .bss/.data region: %d\n", ret);
      goto errout;
    }

#ifdef CONFIG_BUILD_KERNEL
  /* Allocate heap space pages */

  ret = arm_addrenv_create_region(addrenv->l1table, ARCH_HEAP_NSECTS,
                                  CONFIG_ARCH_HEAP_VBASE, heapsize,
                                  MMU_L2_UDATAFLAGS);
  if (ret < 0)
    {
      berr("ERROR: Failed to create heap region: %d\n", ret);
      goto errout;
    }

  /* Save the initial heap size allocated.  This will be needed when
   * the heap data structures are initialized.
   */

  addrenv->heapsize = (size_t)ret << MM_PGSHIFT;
  binfo("addrenv->heapsize=%d\n", addrenv->heapsize);
#endif
  return OK;

errout:
  up_addrenv_destroy(addrenv);
  return ret;
}

#ifdef CONFIG_ARCH_HAVE_FORK
/****************************************************************************
 * Name: up_addrenv_fork
 *
 * Description:
 *   Duplicate an address environment for POSIX fork().  The destination is
 *   backed by fresh pages holding a copy of the source's contents, mapped at
 *   the same virtual addresses.
 *
 *   Only the pages the source actually has mapped are duplicated, so the
 *   cost is the size of the process, not the size of its address space.
 *   There is no copy-on-write, so this needs as much free page memory as
 *   the parent occupies and returns -ENOMEM when that is not available.
 *
 * Input Parameters:
 *   src  - The address environment to be duplicated.
 *   dest - The location to receive the duplicate.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_fork(FAR const arch_addrenv_t *src, FAR arch_addrenv_t *dest)
{
  size_t npage = MM_NPAGES(PGTABLE_SIZE);
  int ret;

  binfo("src=%p dest=%p\n", src, dest);

  DEBUGASSERT(src && dest && src->l1table);

  memset(dest, 0, sizeof(arch_addrenv_t));

  /* Give the child its own L1 page table, seeded from the kernel's, exactly
   * as up_addrenv_create() does.
   */

  dest->l1table = (uintptr_t *)mm_pgalloc_align(npage, npage);
  if (dest->l1table == NULL)
    {
      ret = -ENOMEM;
      goto errout;
    }

  memcpy(dest->l1table, (void *)PGTABLE_BASE_VADDR, PGTABLE_SIZE);

  /* The duplicate lives at the same virtual addresses as the original --
   * that is the whole point -- so the bases are simply carried over.
   */

  dest->textvbase = src->textvbase;
  dest->datavbase = src->datavbase;
  dest->heapvbase = src->heapvbase;
  dest->heapsize  = src->heapsize;
#ifdef CONFIG_ARCH_VMA_MAPPING
  dest->shmvbase  = src->shmvbase;
#endif

  ret = arm_addrenv_fork_region(src->l1table, dest->l1table,
                                ARCH_TEXT_NSECTS, CONFIG_ARCH_TEXT_VBASE,
                                MMU_L2_UTEXTFLAGS, false);
  if (ret < 0)
    {
      berr("ERROR: Failed to duplicate .text region: %d\n", ret);
      goto errout;
    }

  ret = arm_addrenv_fork_region(src->l1table, dest->l1table,
                                ARCH_DATA_NSECTS, CONFIG_ARCH_DATA_VBASE,
                                MMU_L2_UDATAFLAGS, false);
  if (ret < 0)
    {
      berr("ERROR: Failed to duplicate .bss/.data region: %d\n", ret);
      goto errout;
    }

#ifdef CONFIG_BUILD_KERNEL
  ret = arm_addrenv_fork_region(src->l1table, dest->l1table,
                                ARCH_HEAP_NSECTS, CONFIG_ARCH_HEAP_VBASE,
                                MMU_L2_UDATAFLAGS, false);
  if (ret < 0)
    {
      berr("ERROR: Failed to duplicate heap region: %d\n", ret);
      goto errout;
    }

  /* Note that the stack region is deliberately not duplicated here.  The
   * child's stack is allocated separately by nxtask_setup_fork() and filled
   * in by arm_fork(), and up_addrenv_destroy() does not own the stack region
   * either -- up_addrenv_ustackfree() does.  Duplicating it here would leak
   * it.  CONFIG_ARCH_HAVE_FORK therefore depends on
   * !CONFIG_ARCH_STACK_DYNAMIC.
   */

#ifdef CONFIG_ARCH_VMA_MAPPING
  /* Shared memory stays shared across fork(), so the child is given the
   * parent's own pages rather than copies of them.
   */

  ret = arm_addrenv_fork_region(src->l1table, dest->l1table,
                                ARCH_SHM_NSECTS, CONFIG_ARCH_SHM_VBASE,
                                MMU_L2_UDATAFLAGS, true);
  if (ret < 0)
    {
      berr("ERROR: Failed to share SHM region: %d\n", ret);
      goto errout;
    }
#endif
#endif /* CONFIG_BUILD_KERNEL */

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
  binfo("addrenv=%p\n", addrenv);
  DEBUGASSERT(addrenv);

  /* Destroy the .text region */

  if (addrenv->l1table == NULL)
    {
      memset(addrenv, 0, sizeof(arch_addrenv_t));
      return OK;
    }

  arm_addrenv_destroy_region(addrenv->l1table, ARCH_TEXT_NSECTS,
                             CONFIG_ARCH_TEXT_VBASE, false);

  /* Destroy the .bss/.data region */

  arm_addrenv_destroy_region(addrenv->l1table, ARCH_DATA_NSECTS,
                             CONFIG_ARCH_DATA_VBASE, false);

#ifdef CONFIG_BUILD_KERNEL
  /* Destroy the heap region */

  arm_addrenv_destroy_region(addrenv->l1table, ARCH_HEAP_NSECTS,
                             CONFIG_ARCH_HEAP_VBASE, false);
#ifdef CONFIG_ARCH_VMA_MAPPING
  /* Destroy the shared memory region (without freeing the physical page
   * data).
   */

  arm_addrenv_destroy_region(addrenv->l1table, ARCH_SHM_NSECTS,
                             CONFIG_ARCH_SHM_VBASE, true);
#endif
#endif

  mm_pgfree((uintptr_t)addrenv->l1table, MM_NPAGES(PGTABLE_SIZE));

  memset(addrenv, 0, sizeof(arch_addrenv_t));
  return OK;
}

/****************************************************************************
 * Name: rss_region
 *
 * Description:
 *   Count the pages in memory of one region (the pages of
 *   arm_addrenv_destroy_region()).
 *
 ****************************************************************************/

static size_t rss_region(uintptr_t *l1table, unsigned int listlen,
                         uintptr_t vaddr)
{
  uintptr_t l1entry;
  uintptr_t *l2table;
  size_t count = 0;
  int i;
  int j;

  for (i = 0; i < listlen; vaddr += SECTION_SIZE, i++)
    {
      l1entry = mmu_l1table_getentry(l1table, vaddr);
      if (l1entry != 0)
        {
          l2table = (uintptr_t *)arm_pgvaddr(l1entry & PTE_SMALL_PADDR_MASK);
          for (j = 0; j < ENTRIES_PER_L2TABLE; j++)
            {
              if (l2table[j] != 0)
                {
                  count++;
                }
            }
        }
    }

  return count;
}

/****************************************************************************
 * Name: up_addrenv_rss
 *
 * Description:
 *   See include/nuttx/arch.h.  The regions of up_addrenv_destroy().
 *
 ****************************************************************************/

size_t up_addrenv_rss(arch_addrenv_t *addrenv)
{
  size_t count;

  DEBUGASSERT(addrenv);

  if (addrenv->l1table == NULL)
    {
      return 0;
    }

  count  = rss_region(addrenv->l1table, ARCH_TEXT_NSECTS,
                      CONFIG_ARCH_TEXT_VBASE);
  count += rss_region(addrenv->l1table, ARCH_DATA_NSECTS,
                      CONFIG_ARCH_DATA_VBASE);
#ifdef CONFIG_BUILD_KERNEL
  count += rss_region(addrenv->l1table, ARCH_HEAP_NSECTS,
                      CONFIG_ARCH_HEAP_VBASE);
#ifdef CONFIG_ARCH_VMA_MAPPING
  count += rss_region(addrenv->l1table, ARCH_SHM_NSECTS,
                      CONFIG_ARCH_SHM_VBASE);
#endif
#endif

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
  binfo("return=%p\n", (void *)CONFIG_ARCH_TEXT_VBASE);

  /* Not much to do in this case */

  DEBUGASSERT(addrenv && vtext);
  *vtext = (void *)CONFIG_ARCH_TEXT_VBASE;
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
  binfo("return=%p\n",
        (void *)(CONFIG_ARCH_DATA_VBASE + ARCH_DATA_RESERVE_SIZE));

  /* Not much to do in this case */

  DEBUGASSERT(addrenv && vdata);
  *vdata = (void *)(CONFIG_ARCH_DATA_VBASE + ARCH_DATA_RESERVE_SIZE);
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
  *vheap = (void *)CONFIG_ARCH_HEAP_VBASE;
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
 *   After an address environment has been established for a task group (via
 *   up_addrenv_create().  This function may be called to instantiate
 *   that address environment in the virtual address space.  this might be
 *   necessary, for example, to load the code for the task group from a file
 *   or to access address environment private data.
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
  binfo("addrenv=%p\n", addrenv);
  DEBUGASSERT(addrenv);

  mmu_l1_setpgtable(addrenv->l1table);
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
  /* Each CPU has its own copy of the boot L1 page table */

  mmu_l1_setpgtable((uintptr_t *)(PGTABLE_BASE_PADDR +
                                  PGTABLE_SIZE * this_cpu()));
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
  DEBUGASSERT(addrenv);

  /* Invalidate I-Cache */

  up_invalidate_icache_all();

  /* Flush D-Cache */

  up_flush_dcache_all();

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

int up_addrenv_clone(const arch_addrenv_t *src,
                     arch_addrenv_t *dest)
{
  binfo("src=%p dest=%p\n", src, dest);
  DEBUGASSERT(src && dest);

  /* Just copy the address environment from the source to the destination */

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
  binfo("parent=%p tcb=%p\n", ptcb, tcb);

  /* Nothing needs to be done in this implementation */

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
  binfo("tcb=%p\n", tcb);

  /* Nothing needs to be done in this implementation */

  return OK;
}

#endif /* CONFIG_ARCH_ADDRENV */
