/****************************************************************************
 * sched/misc/coredump.c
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

#include <sys/stat.h>
#include <sys/param.h>

#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <nuttx/debug.h>
#include <fcntl.h>

#include <nuttx/arch.h>
#include <nuttx/atomic.h>
#include <nuttx/coredump.h>
#include <nuttx/elf.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/syslog/syslog.h>
#include <nuttx/percpu.h>
#include <nuttx/fs/procfs.h>

#include "sched/sched.h"
#include "coredump.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef PAGESIZE
#  define ELF_PAGESIZE              PAGESIZE
#else
#  define ELF_PAGESIZE              1024
#endif

#define PROGRAM_ALIGNMENT           64

/* Architecture can overwrite the default XCPTCONTEXT alignment */

#ifndef XCPTCONTEXT_ALIGN
#  define XCPTCONTEXT_ALIGN         16
#endif

#define PID0_REPLACE                INT32_MAX

#define COREDUMP_NAME_MAX           64
#define COREDUMP_DEVPATH_MAX        64

#ifdef CONFIG_BOARD_COREDUMP_CURRENT
#  define COREDUMP_LEVEL_DEFAULT    COREDUMP_LEVEL_CURRENT
#elif defined(CONFIG_BOARD_COREDUMP_THREADS)
#  define COREDUMP_LEVEL_DEFAULT    COREDUMP_LEVEL_THREADS
#else
#  define COREDUMP_LEVEL_DEFAULT    COREDUMP_LEVEL_FULL
#endif

#define COREDUMP_KEEP_REGION(r, level) \
        (PF_COREDUMP_LEVEL((r)->flags) >= (level))

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_FS_PROCFS_REGISTER
struct coredump_procfs_s
{
  struct procfs_entry_s  entry;
  struct coredump_info_s info;
  off_t                  offset;
  atomic_t               refs;
  char                   name[COREDUMP_NAME_MAX];
  char                   path[COREDUMP_DEVPATH_MAX];
};

struct coredump_procfs_file_s
{
  struct procfs_file_s base;
  FAR struct coredump_procfs_s *ctx;
  struct file file;
};
#endif

/* This struct provides a description of the dump information of
 * memory regions.
 */

struct elf_dumpinfo_s
{
  FAR const struct memory_region_s *regions;
  FAR struct lib_outstream_s *stream;
  FAR struct tcb_s           *tcb;
  uint32_t                    level;
  int                         stksegs;
  int                         memsegs;
  off_t                       written;
};

/* Per-CPU coredump context — all mutable per-cpu state in one struct */

struct coredump_context_s
{
#ifdef CONFIG_BOARD_COREDUMP_SYSLOG
  struct lib_syslogstream_s syslogstream;
#  ifdef CONFIG_BOARD_COREDUMP_BASE64STREAM
  struct lib_base64outstream_s base64stream;
#  else
  struct lib_hexdumpstream_s hexstream;
#  endif
#endif

#ifdef CONFIG_BOARD_COREDUMP_BLKDEV
  struct lib_blkoutstream_s devstream;
#elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  struct lib_mtdoutstream_s devstream;
#elif defined(CONFIG_BOARD_COREDUMP_MEMDEV)
  struct lib_fileoutstream_s devstream;
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
  struct lib_netpolloutstream_s netpollstream;
#endif

#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  uint32_t seqno;
  off_t    next;
#endif

  FAR struct memory_region_s *regions;
  mutex_t regions_lock;
  uint32_t level;
  bool enabled;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_FS_PROCFS_REGISTER
static int coredump_procfs_open(FAR struct file *filep,
                                FAR const char *relpath,
                                int oflags, mode_t mode);
static int coredump_procfs_close(FAR struct file *filep);
static ssize_t coredump_procfs_read(FAR struct file *filep,
                                    FAR char *buffer, size_t buflen);
static int coredump_procfs_unlink(FAR struct procfs_entry_s *entry,
                                  FAR const char *relpath);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BSS_BMP(struct coredump_context_s, g_coredump);
#define g_coredump this_cpu_var_bmp(g_coredump)

#ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
static union
{
  struct lib_lzfoutstream_s o;
  struct lib_lzfsistream_s  i;
} g_lzfstream;
#endif

#ifdef CONFIG_BOARD_MEMORY_RANGE
static const struct memory_region_s g_memory_region[] =
  {
    CONFIG_BOARD_MEMORY_RANGE
  };
#  define COREDUMP_BOARD_REGIONS   g_memory_region
#else
#  define COREDUMP_BOARD_REGIONS   NULL
#endif

#ifdef CONFIG_SMP
#  define COREDUMP_NINTSTACKS      CONFIG_NCPUS
#  define COREDUMP_INTSTACK_CPU(i) (i)
#else
#  define COREDUMP_NINTSTACKS      1
#  define COREDUMP_INTSTACK_CPU(i) this_cpu()
#endif

#ifdef CONFIG_FS_PROCFS_REGISTER
static FAR const char * const g_coredump_levelname[] =
{
  "full",
  "threads",
  "current"
};

static const struct procfs_operations g_coredump_procfs_ops =
{
  coredump_procfs_open,
  coredump_procfs_close,
  coredump_procfs_read,
  NULL,                      /* write */
  NULL,                      /* poll */
  NULL,                      /* opendir */
  NULL,                      /* closedir */
  NULL,                      /* readdir */
  NULL,                      /* rewinddir */
  NULL,                      /* stat */
  coredump_procfs_unlink,    /* unlink */
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: elf_flush
 *
 * Description:
 *   Flush the out stream
 *
 ****************************************************************************/

static int elf_flush(FAR struct elf_dumpinfo_s *cinfo)
{
  return lib_stream_flush(cinfo->stream);
}

/****************************************************************************
 * Name: elf_emit
 *
 * Description:
 *   Send the dump data to binfmt_outstream_s
 *
 ****************************************************************************/

noinline_function
static int elf_emit(FAR struct elf_dumpinfo_s *cinfo,
                    FAR const void *buf, size_t len)
{
  FAR const uint8_t *ptr = buf;
  size_t total = 0;
  int ret = 0;

  while (total < len)
    {
      ret = lib_stream_puts(cinfo->stream, ptr, len - total);
      if (ret < 0)
        {
          break;
        }

      total += ret;
      ptr   += ret;
    }

  cinfo->written += total;
  return ret < 0 ? ret : total;
}

/****************************************************************************
 * Name: elf_emit_align
 *
 * Description:
 *   Align the filled data according to the current offset
 *
 ****************************************************************************/

noinline_function
static int elf_emit_align(FAR struct elf_dumpinfo_s *cinfo)
{
  off_t pos = cinfo->written;
  off_t align = ALIGN_UP(pos, ELF_PAGESIZE) - pos;
  unsigned char null[256];
  off_t total = align;
  off_t ret = 0;

  memset(null, 0, sizeof(null));

  while (total > 0)
    {
      ret = elf_emit(cinfo, null, total > sizeof(null) ?
                                 sizeof(null) : total);
      if (ret <= 0)
        {
          break;
        }

      total -= ret;
    }

  return ret < 0 ? ret : align;
}

/****************************************************************************
 * Name: elf_emit_hdr
 *
 * Description:
 *   Fill the elf header
 *
 ****************************************************************************/

static int elf_emit_hdr(FAR struct elf_dumpinfo_s *cinfo)
{
  Elf_Ehdr ehdr;

  memset(&ehdr, 0, sizeof(ehdr));
  memcpy(ehdr.e_ident, ELFMAG, EI_MAGIC_SIZE);

  ehdr.e_ident[EI_CLASS]   = ELF_CLASS;
  ehdr.e_ident[EI_DATA]    = ELF_DATA;
  ehdr.e_ident[EI_VERSION] = EV_CURRENT;
  ehdr.e_ident[EI_OSABI]   = ELF_OSABI;

  ehdr.e_type              = ET_CORE;
  ehdr.e_machine           = EM_ARCH;
  ehdr.e_version           = EV_CURRENT;
  ehdr.e_phoff             = sizeof(Elf_Ehdr);
  ehdr.e_flags             = EF_FLAG;
  ehdr.e_ehsize            = sizeof(Elf_Ehdr);
  ehdr.e_phentsize         = sizeof(Elf_Phdr);
  ehdr.e_phnum             = cinfo->stksegs + cinfo->memsegs + 1 + 1;

  return elf_emit(cinfo, &ehdr, sizeof(ehdr));
}

/****************************************************************************
 * Name: elf_get_ntcb
 *
 * Description:
 *   Calculate the note segment size
 *
 ****************************************************************************/

static int elf_get_ntcb(void)
{
  FAR struct tcb_s *tcb;
  int count = 0;
  int i;

  for (i = 0; i < g_npidhash; i++)
    {
      tcb = nxsched_get_tcb_by_index(i);
      if (tcb)
        {
          nxsched_put_tcb(tcb);
          count++;
        }
    }

  return count;
}

/****************************************************************************
 * Name: elf_get_note_size
 *
 * Description:
 *   Calculate the note segment size
 *
 ****************************************************************************/

static int elf_get_note_size(FAR struct elf_dumpinfo_s *cinfo)
{
  int total;

  total  = cinfo->stksegs * (sizeof(Elf_Nhdr) + COREDUMP_INFONAME_SIZE +
                             sizeof(elf_prstatus_t));
  total += cinfo->stksegs * (sizeof(Elf_Nhdr) + COREDUMP_INFONAME_SIZE +
                             sizeof(elf_prpsinfo_t));
  return total;
}

static int elf_get_info_note_size(void)
{
  return sizeof(Elf_Nhdr) + COREDUMP_INFONAME_SIZE +
         sizeof(struct coredump_info_s);
}

/****************************************************************************
 * Name: elf_emit_tcb_note
 *
 * Description:
 *   Fill the note segment information from tcb
 *
 ****************************************************************************/

noinline_function
static void elf_emit_tcb_note(FAR struct elf_dumpinfo_s *cinfo,
                              FAR struct tcb_s *tcb)
{
  char name[COREDUMP_INFONAME_SIZE];
  elf_prstatus_t status;
  elf_prpsinfo_t info;
  FAR uintptr_t *regs;
  Elf_Nhdr nhdr;
  int i;

  memset(&info,   0x0, sizeof(info));
  memset(&status, 0x0, sizeof(status));

  /* Fill Process info */

  nhdr.n_namesz = sizeof(name);
  nhdr.n_descsz = sizeof(info);
  nhdr.n_type   = NT_PRPSINFO;

  elf_emit(cinfo, &nhdr, sizeof(nhdr));

#if CONFIG_TASK_NAME_SIZE > 0
  strlcpy(name, tcb->name, sizeof(name));
#else
  name[0] = '\0';
#endif
  elf_emit(cinfo, name, sizeof(name));

  info.pr_pid   = tcb->pid;
#if CONFIG_TASK_NAME_SIZE > 0
  strlcpy(info.pr_fname, tcb->name, sizeof(info.pr_fname));
#endif
  elf_emit(cinfo, &info, sizeof(info));

  /* Fill Process status */

  nhdr.n_descsz = sizeof(status);
  nhdr.n_type   = NT_PRSTATUS;

  elf_emit(cinfo, &nhdr, sizeof(nhdr));
  elf_emit(cinfo, name, sizeof(name));

  /* PID 0 means special to GDB, in both GDB stub and core file, replace 0
   * with a special value.
   * For core file, if process ID is zero, GDB assign a not used id to it.
   * For GDB stub, 0 is used to indicate ANY thread, thus also not available.
   *
   * Unify the value to PID0_REPLACE to make python script post analysis
   * easier.
   */

  status.pr_pid = tcb->pid == 0 ? PID0_REPLACE : tcb->pid;

  if (running_task() == tcb)
    {
      if (up_interrupt_context())
        {
          regs = (FAR uintptr_t *)running_regs();
        }
      else
        {
          up_saveusercontext(this_cpu_var(g_last_regs));
          regs = (FAR uintptr_t *)this_cpu_var(g_last_regs);
        }
    }
  else
    {
      regs = (FAR uintptr_t *)tcb->xcp.regs;
    }

  if (regs != NULL)
    {
      ssize_t offset = 0;

      memset(status.pr_regs, 0, sizeof(status.pr_regs));
      for (i = 0; i < g_tcbinfo.regs_num; i++)
        {
          FAR const struct reginfo_s *reg = &g_tcbinfo.u.reginfo[i];

          if (reg->coffset != REGINFO_OFFSET_AUTO)
            {
              offset = reg->coffset;
            }

          if (reg->toffset != REGINFO_OFFSET_INVALID)
            {
              memcpy((FAR char *)status.pr_regs + offset,
                     (uint8_t *)regs + reg->toffset, reg->size);
            }

          offset += reg->size;
        }
    }

  elf_emit(cinfo, &status, sizeof(status));
}

/****************************************************************************
 * Name: elf_emit_note
 *
 * Description:
 *   Fill the note segment information
 *
 ****************************************************************************/

static void elf_emit_note(FAR struct elf_dumpinfo_s *cinfo)
{
  FAR struct tcb_s *tcb;
  int i;

  if (cinfo->tcb == NULL)
    {
      FAR struct tcb_s *rtcb = running_task();

      /* Emit the current (typically crashing) task first so that GDB's
       * default thread selection shows the crashing backtrace on the initial
       * `bt`.
       */

      if (rtcb != NULL)
        {
          elf_emit_tcb_note(cinfo, rtcb);
        }

      for (i = 0; i < g_npidhash; i++)
        {
          tcb = nxsched_get_tcb_by_index(i);
          if (tcb)
            {
              if (tcb != rtcb)
                {
                  elf_emit_tcb_note(cinfo, tcb);
                }

              nxsched_put_tcb(tcb);
            }
        }
    }
  else
    {
      elf_emit_tcb_note(cinfo, cinfo->tcb);
    }
}

/****************************************************************************
 * Name: elf_emit_tcb_stack
 *
 * Description:
 *   Fill the task stack information from tcb
 *
 ****************************************************************************/

noinline_function
static void elf_emit_tcb_stack(FAR struct elf_dumpinfo_s *cinfo,
                               FAR struct tcb_s *tcb)
{
  uintptr_t buf = 0;
  uintptr_t sp;
  size_t len;

  if (running_task() != tcb)
    {
      sp = up_getusrsp(tcb->xcp.regs);

      if (sp > (uintptr_t)tcb->stack_base_ptr &&
          sp < (uintptr_t)tcb->stack_base_ptr + tcb->adj_stack_size)
        {
          len = ((uintptr_t)tcb->stack_base_ptr +
                            tcb->adj_stack_size) - sp;
          buf = sp;
        }
#ifdef CONFIG_STACK_COLORATION
      else
        {
          len = up_check_tcbstack(tcb, tcb->adj_stack_size);
          buf = (uintptr_t)tcb->stack_base_ptr +
                           (tcb->adj_stack_size - len);
        }
#endif
    }

  if (buf == 0)
    {
      buf = (uintptr_t)tcb->stack_alloc_ptr;
      len = tcb->adj_stack_size +
            (tcb->stack_base_ptr - tcb->stack_alloc_ptr);
    }

  sp  = ALIGN_DOWN(buf, PROGRAM_ALIGNMENT);
  len = ALIGN_UP(len + (buf - sp), PROGRAM_ALIGNMENT);
  buf = sp;

  /* Avoid out-of-bounds access */

  if (buf + len > (uintptr_t)tcb->stack_base_ptr + tcb->adj_stack_size)
    {
      len = (uintptr_t)tcb->stack_base_ptr + tcb->adj_stack_size - buf;
    }

  elf_emit(cinfo, (FAR void *)buf, len);

  /* Align to page */

  elf_emit_align(cinfo);
}

/****************************************************************************
 * Name: elf_emit_stack
 *
 * Description:
 *   Fill the task stack information
 *
 ****************************************************************************/

static void elf_emit_stack(FAR struct elf_dumpinfo_s *cinfo)
{
  FAR struct tcb_s *tcb;
  int i;

  if (cinfo->tcb == NULL)
    {
      FAR struct tcb_s *rtcb = running_task();

      if (rtcb != NULL)
        {
          elf_emit_tcb_stack(cinfo, rtcb);
        }

      for (i = 0; i < g_npidhash; i++)
        {
          tcb = nxsched_get_tcb_by_index(i);
          if (tcb)
            {
              if (tcb != rtcb)
                {
                  elf_emit_tcb_stack(cinfo, tcb);
                }

              nxsched_put_tcb(tcb);
            }
        }
    }
  else
    {
      elf_emit_tcb_stack(cinfo, cinfo->tcb);
    }
}

/****************************************************************************
 * Name: elf_get_memory
 *
 * Description:
 *   Describe the memory region of the given segment index.  A caller
 *   supplied table is used as is; otherwise the register context, the
 *   interrupt stacks, the regions registered at run time and the board
 *   table follow in that order.  A region the active dump level leaves out
 *   consumes no index, which keeps the program header and the payload loops
 *   in lockstep.
 *
 * Returned Value:
 *   true when the index names a region, false once past the last one.
 *
 ****************************************************************************/

static bool elf_get_memory(FAR struct elf_dumpinfo_s *cinfo, int index,
                           FAR struct memory_region_s *region)
{
  size_t t;
  int i;
  FAR const struct memory_region_s * const tables[] =
    {
      g_coredump.regions,
      COREDUMP_BOARD_REGIONS
    };

  if (cinfo->regions != NULL)
    {
      for (i = 0; cinfo->regions[i].start < cinfo->regions[i].end; i++)
        {
          if (COREDUMP_KEEP_REGION(&cinfo->regions[i], cinfo->level) &&
              index-- == 0)
            {
              *region = cinfo->regions[i];
              return true;
            }
        }

      return false;
    }

  if (index-- == 0)
    {
      region->start = (uintptr_t)this_cpu_var(g_last_regs);
      region->end   = region->start + sizeof(last_regs_t);
      region->flags = PF_R | PF_COREDUMP_CURRENT;
      return true;
    }

#if CONFIG_ARCH_INTERRUPTSTACK > 0
  if (index < COREDUMP_NINTSTACKS)
    {
      region->start = up_get_intstackbase(COREDUMP_INTSTACK_CPU(index));
      region->end   = region->start + CONFIG_ARCH_INTERRUPTSTACK;
      region->flags = PF_R | PF_COREDUMP_CURRENT;
      return true;
    }

  index -= COREDUMP_NINTSTACKS;
#endif

  for (t = 0; t < nitems(tables); t++)
    {
      for (i = 0; tables[t] != NULL &&
           tables[t][i].start < tables[t][i].end; i++)
        {
          if (COREDUMP_KEEP_REGION(&tables[t][i], cinfo->level) &&
              index-- == 0)
            {
              *region = tables[t][i];
              return true;
            }
        }
    }

  return false;
}

/****************************************************************************
 * Name: elf_emit_memory
 *
 * Description:
 *   Fill the note segment information
 *
 ****************************************************************************/

static void elf_emit_memory(FAR struct elf_dumpinfo_s *cinfo)
{
  struct memory_region_s region;
  int i;

  for (i = 0; elf_get_memory(cinfo, i, &region); i++)
    {
      if (region.flags & PF_REGISTER)
        {
          FAR uintptr_t *start = (FAR uintptr_t *)region.start;
          FAR uintptr_t *end = (FAR uintptr_t *)region.end;
          uintptr_t buf[64];
          size_t offset = 0;

          while (start < end)
            {
              buf[offset++] = *start++;

              if (offset % (sizeof(buf) / sizeof(uintptr_t)) == 0)
                {
                  elf_emit(cinfo, buf, sizeof(buf));
                  offset = 0;
                }
            }

          if (offset != 0)
            {
              elf_emit(cinfo, buf, offset * sizeof(uintptr_t));
            }
        }
      else
        {
          elf_emit(cinfo, (FAR void *)region.start,
                   region.end - region.start);
        }

      /* Align to page */

      elf_emit_align(cinfo);
    }
}

/****************************************************************************
 * Name: elf_emit_info_note
 *
 * Description:
 *   Fill the core info note
 *
 ****************************************************************************/

static void elf_emit_info_note(FAR struct elf_dumpinfo_s *cinfo)
{
  struct coredump_info_s info;
  Elf_Nhdr nhdr;
  char name[COREDUMP_INFONAME_SIZE];

  memset(&info, 0x0, sizeof(info));
  memset(name, 0x0, sizeof(name));

  nhdr.n_namesz = sizeof(name);
  nhdr.n_descsz = sizeof(info);
  nhdr.n_type   = COREDUMP_MAGIC;

  elf_emit(cinfo, &nhdr, sizeof(nhdr));

  strlcpy(name, "NuttX", sizeof(name));
  elf_emit(cinfo, name, sizeof(name));

  info.size = cinfo->written + sizeof(info);
  clock_gettime(CLOCK_REALTIME, &info.time);
  uname(&info.name);

  elf_emit(cinfo, &info, sizeof(info));
}

/****************************************************************************
 * Name: elf_emit_tcb_phdr
 *
 * Description:
 *   Fill the program segment header from tcb
 *
 ****************************************************************************/

noinline_function
static void elf_emit_tcb_phdr(FAR struct elf_dumpinfo_s *cinfo,
                              FAR struct tcb_s *tcb,
                              FAR Elf_Phdr *phdr, off_t *offset)
{
  uintptr_t sp;

  phdr->p_vaddr = 0;

  if (running_task() != tcb)
    {
      sp = up_getusrsp(tcb->xcp.regs);

      if (sp > (uintptr_t)tcb->stack_base_ptr &&
          sp < (uintptr_t)tcb->stack_base_ptr + tcb->adj_stack_size)
        {
          phdr->p_filesz = ((uintptr_t)tcb->stack_base_ptr +
                           tcb->adj_stack_size) - sp;
          phdr->p_vaddr  = sp;
        }
#ifdef CONFIG_STACK_COLORATION
      else
        {
          phdr->p_filesz = up_check_tcbstack(tcb, tcb->adj_stack_size);
          phdr->p_vaddr  = (uintptr_t)tcb->stack_base_ptr +
                           (tcb->adj_stack_size - phdr->p_filesz);
        }
#endif
    }

  if (phdr->p_vaddr == 0)
    {
      phdr->p_vaddr  = (uintptr_t)tcb->stack_alloc_ptr;
      phdr->p_filesz = tcb->adj_stack_size +
                      (tcb->stack_base_ptr - tcb->stack_alloc_ptr);
    }

  sp = ALIGN_DOWN(phdr->p_vaddr, PROGRAM_ALIGNMENT);
  phdr->p_filesz = ALIGN_UP(phdr->p_filesz +
                            (phdr->p_vaddr - sp), PROGRAM_ALIGNMENT);
  phdr->p_vaddr  = sp;

  phdr->p_type   = PT_LOAD;
  phdr->p_offset = ALIGN_UP(*offset, ELF_PAGESIZE);
  phdr->p_paddr  = phdr->p_vaddr;
  phdr->p_memsz  = phdr->p_filesz;
  phdr->p_flags  = PF_X | PF_W | PF_R;
  *offset       += ALIGN_UP(phdr->p_memsz, ELF_PAGESIZE);

  elf_emit(cinfo, phdr, sizeof(*phdr));
}

/****************************************************************************
 * Name: elf_emit_phdr
 *
 * Description:
 *   Fill the program segment header
 *
 ****************************************************************************/

static void elf_emit_phdr(FAR struct elf_dumpinfo_s *cinfo)
{
  off_t offset = cinfo->written + sizeof(Elf_Phdr) *
                 (cinfo->stksegs + cinfo->memsegs + 1 + 1);
  struct memory_region_s region;
  FAR struct tcb_s *tcb;
  Elf_Phdr phdr;
  int i;

  memset(&phdr, 0, sizeof(Elf_Phdr));

  phdr.p_type   = PT_NOTE;
  phdr.p_offset = offset;
  phdr.p_filesz = elf_get_note_size(cinfo);
  offset       += phdr.p_filesz;

  elf_emit(cinfo, &phdr, sizeof(phdr));

  phdr.p_align  = ELF_PAGESIZE;
  if (cinfo->tcb == NULL)
    {
      FAR struct tcb_s *rtcb = running_task();

      if (rtcb != NULL)
        {
          elf_emit_tcb_phdr(cinfo, rtcb, &phdr, &offset);
        }

      for (i = 0; i < g_npidhash; i++)
        {
          tcb = nxsched_get_tcb_by_index(i);
          if (tcb)
            {
              if (tcb != rtcb)
                {
                  elf_emit_tcb_phdr(cinfo, tcb, &phdr, &offset);
                }

              nxsched_put_tcb(tcb);
            }
        }
    }
  else
    {
      elf_emit_tcb_phdr(cinfo, cinfo->tcb, &phdr, &offset);
    }

  /* Write program headers for segments dump */

  for (i = 0; elf_get_memory(cinfo, i, &region); i++)
    {
      phdr.p_type   = PT_LOAD;
      phdr.p_offset = ALIGN_UP(offset, ELF_PAGESIZE);
      phdr.p_vaddr  = region.start;
      phdr.p_paddr  = phdr.p_vaddr;
      phdr.p_filesz = region.end - region.start;
      phdr.p_memsz  = phdr.p_filesz;
      phdr.p_flags  = region.flags;
      offset       += ALIGN_UP(phdr.p_memsz, ELF_PAGESIZE);
      elf_emit(cinfo, &phdr, sizeof(phdr));
    }

  memset(&phdr, 0, sizeof(Elf_Phdr));
  phdr.p_type   = PT_NOTE;
  phdr.p_offset = ALIGN_UP(offset, ELF_PAGESIZE);
  phdr.p_filesz = elf_get_info_note_size();
  offset       += phdr.p_filesz;

  elf_emit(cinfo, &phdr, sizeof(phdr));
}

/****************************************************************************
 * Name: coredump_print_memory_regions
 *
 * Description:
 *   Print out the memory range when coredump is generated.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_COREDUMP_PRINT_REGIONS
static void coredump_print_memory_regions(void)
{
  struct elf_dumpinfo_s cinfo;
  struct memory_region_s region;
  int i;

  memset(&cinfo, 0, sizeof(cinfo));
  cinfo.level = g_coredump.level;

  _emerg("Memory regions will be printed:\n");
  for (i = 0; elf_get_memory(&cinfo, i, &region); i++)
    {
      _emerg("Region[%d] start=0x%" PRIxPTR ", end=0x%" PRIxPTR,
             i, region.start, region.end);
      *(volatile int *)region.start;
      *(volatile int *)(region.end - sizeof(int));
    }
}
#endif

/****************************************************************************
 * Name: elf_setup_dumpinfo
 *
 * Description:
 *   Initialize dump info structure.
 *
 ****************************************************************************/

static int elf_setup_dumpinfo(FAR struct elf_dumpinfo_s *cinfo,
                              FAR const struct memory_region_s *regions,
                              FAR struct lib_outstream_s *stream,
                              FAR struct tcb_s *tcb, uint32_t level)
{
  struct memory_region_s region;

  cinfo->regions = regions;
  cinfo->stream  = stream;
  cinfo->tcb     = tcb;
  cinfo->level   = level;
  cinfo->written = 0;

  if (cinfo->tcb != NULL)
    {
      cinfo->stksegs = 1;
    }
  else
    {
      cinfo->stksegs = elf_get_ntcb();
    }

  for (cinfo->memsegs = 0;
       elf_get_memory(cinfo, cinfo->memsegs, &region);
       cinfo->memsegs++);

  return OK;
}

/****************************************************************************
 * Name: coredump_with_tcb
 *
 * Description:
 *   This function for generating core dump stream.
 *
 ****************************************************************************/

static int coredump_with_tcb(FAR const struct memory_region_s *regions,
                             FAR struct lib_outstream_s *stream,
                             FAR struct tcb_s *tcb, uint32_t level)
{
  struct elf_dumpinfo_s cinfo;
  int ret;

  ret = elf_setup_dumpinfo(&cinfo, regions, stream, tcb, level);
  if (ret < 0)
    {
      return ret;
    }

  /* Fill notes section, with additional one for program header,
   * and one for the core file info defined by NuttX.
   */

  elf_emit_hdr(&cinfo);

  /* Fill all the program information about the process for the
   * notes.  This also sets up the file header.
   */

  elf_emit_phdr(&cinfo);

  /* Fill note information */

  elf_emit_note(&cinfo);

  /* Align to page */

  elf_emit_align(&cinfo);

  /* Dump stack */

  elf_emit_stack(&cinfo);

  /* Dump memory segments */

  elf_emit_memory(&cinfo);

  /* Emit core info note */

  elf_emit_info_note(&cinfo);

  /* Flush the dump */

  ret = elf_flush(&cinfo);
  if (ret < 0)
    {
      return ret;
    }

  return OK;
}

#ifdef CONFIG_BOARD_COREDUMP_NETPOLL
/****************************************************************************
 * Name: coredump_dump_netpoll
 *
 * Description:
 *   Send coredump to netpoll.
 *
 ****************************************************************************/

static void coredump_dump_netpoll(FAR struct tcb_s *tcb)
{
  FAR struct lib_netpolloutstream_s *netstream = &g_coredump.netpollstream;
  FAR struct lib_outstream_s *stream;
  int ret;

  stream = &netstream->common;

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = (FAR struct lib_outstream_s *)&g_lzfstream.o;
#  endif

  ret = coredump_with_tcb(NULL, stream, tcb, g_coredump.level);
  if (ret < 0)
    {
      _emerg("Coredump fail %d\n", ret);
      return;
    }

  _emerg("Finish coredump, send %" PRIuOFF " bytes over netpoll\n",
         netstream->common.nput);
}
#endif

/****************************************************************************
 * Name: coredump_dump_syslog
 *
 * Description:
 *   Put coredump to block device.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_COREDUMP_SYSLOG
static void coredump_dump_syslog(FAR struct tcb_s *tcb)
{
  FAR void *stream;
  FAR const char *streamname;
  int logmask;

  logmask = nx_setlogmask(LOG_UPTO(LOG_ALERT));

  _emerg("Start coredump:\n");

  /* Initialize hex output stream */

  lib_syslogstream(&g_coredump.syslogstream, LOG_EMERG);
  stream = &g_coredump.syslogstream;
#  ifdef CONFIG_BOARD_COREDUMP_BASE64STREAM
  lib_base64outstream(&g_coredump.base64stream, stream);
  stream = &g_coredump.base64stream;
  streamname = "base64";
#  else
  lib_hexdumpstream(&g_coredump.hexstream, stream);
  stream = &g_coredump.hexstream;
  streamname = "hex";
#  endif

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION

  /* Initialize LZF compression stream */

  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = &g_lzfstream.o;
#  endif

  /* Do core dump */

  coredump_with_tcb(NULL, stream, tcb, g_coredump.level);

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  _emerg("Coredump finish (Compression Enabled). %s formatted\n",
         streamname);
#  else
  _emerg("Coredump finish. %s formatted\n", streamname);
#  endif

  nx_setlogmask(logmask);
}
#endif

/****************************************************************************
 * Name: coredump_dump_dev
 *
 * Description:
 *   Save coredump to storage device.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_COREDUMP_DEVPATH
static void coredump_dump_dev(FAR struct tcb_s *tcb)
{
  FAR struct lib_outstream_s *stream;
#  ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  off_t devsize;
  off_t slotsize;
#  endif
  off_t written;
  int ret;

#  ifdef CONFIG_BOARD_COREDUMP_MEMDEV
  uint8_t magic[EI_MAGIC_SIZE];

  lib_stream_seek(&g_coredump.devstream, 0, SEEK_SET);
  ret = file_read(&g_coredump.devstream.file, magic, sizeof(magic));
#    ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  if (ret >= 2 && magic[0] == 'Z' && magic[1] == 'V')
#    else
  if (ret == sizeof(magic) && memcmp(magic, ELFMAG, EI_MAGIC_SIZE) == 0)
#    endif
    {
      _alert("Coredump: memdev already written, skip.\n");
      return;
    }

  lib_stream_seek(&g_coredump.devstream, 0, SEEK_SET);
  stream = (FAR struct lib_outstream_s *)&g_coredump.devstream;
#  else
  struct lib_wrapsostream_s wrapstream;
  struct coredump_head_s head;

  /* Wrap output in a stream that automatically wraps around
   * to the beginning when the device end is reached.
   */

  lib_wrapsostream_init(&wrapstream,
                       (FAR struct lib_sostream_s *)&g_coredump.devstream);
  lib_stream_seek(&wrapstream, g_coredump.next, SEEK_SET);

  stream = (FAR struct lib_outstream_s *)&wrapstream;

  head.magic = COREDUMP_MAGIC;
  head.seqno = g_coredump.seqno++;
  lib_stream_puts(stream, &head, sizeof(head));
#  endif

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = (FAR struct lib_outstream_s *)&g_lzfstream.o;
#  endif

  ret = coredump_with_tcb(NULL, stream, tcb, g_coredump.level);
  if (ret < 0)
    {
      _emerg("Coredump fail %d\n", ret);
      return;
    }

  lib_stream_flush(stream);

  written = lib_stream_nput(stream);

#  ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  devsize  = lib_stream_seek(&g_coredump.devstream, 0, SEEK_END);
  if (devsize <= 0)
    {
      /* Seek failed or device is empty: cannot compute slot boundaries. */

      _emerg("Coredump: failed to seek device end, size %" PRIuOFF "\n",
             devsize);
      return;
    }

  slotsize = devsize / CONFIG_BOARD_COREDUMP_NSLOTS;
  if (slotsize <= 0)
    {
      /* Device too small to hold a single slot. */

      _emerg("Coredump: device %" PRIuOFF " too small for %d slots\n",
             devsize, CONFIG_BOARD_COREDUMP_NSLOTS);
      return;
    }

  /* The wrap stream position is absolute on the device, not a count. */

  written = (lib_stream_nput(&wrapstream) - g_coredump.next + devsize) %
            devsize;
  g_coredump.next = ALIGN_UP(lib_stream_nput(&wrapstream), slotsize) %
                    devsize;
#  endif

  _emerg("Coredump finish, write %" PRIuOFF " bytes (%" PRIuOFF
         " raw) to %s\n", written, lib_stream_nput(stream),
         CONFIG_BOARD_COREDUMP_DEVPATH);
}
#endif

#ifdef CONFIG_FS_PROCFS_REGISTER
/****************************************************************************
 * Name: coredump_procfs_open
 *
 * Description:
 *   Open a coredump procfs entry: allocate the per-open state, open the
 *   backing device and seek past the plaintext head to the ELF image.
 *
 ****************************************************************************/

static int coredump_procfs_open(FAR struct file *filep,
                               FAR const char *relpath,
                               int oflags, mode_t mode)
{
  FAR struct procfs_entry_s *entry =
    (FAR struct procfs_entry_s *)filep->f_priv;
  FAR struct coredump_procfs_s *ctx =
    container_of(entry, struct coredump_procfs_s, entry);
  FAR struct coredump_procfs_file_s *file;
  int ret;

  if ((oflags & O_ACCMODE) != O_RDONLY)
    {
      return -EACCES;
    }

  file = kmm_zalloc(sizeof(*file));
  if (file == NULL)
    {
      return -ENOMEM;
    }

  file->ctx = ctx;

  ret = file_open(&file->file, ctx->path, O_RDONLY | O_CLOEXEC);
  if (ret < 0)
    {
      kmm_free(file);
      return ret;
    }

  /* Take a reference on the entry so a concurrent rescan or unlink cannot
   * free it while this fd is open.
   */

  atomic_add(&ctx->refs, 1);

  filep->f_priv = file;

  return OK;
}

/****************************************************************************
 * Name: coredump_procfs_close
 *
 * Description:
 *   Close a coredump procfs entry: close the backing fd and free the
 *   per-open state.
 *
 ****************************************************************************/

static int coredump_procfs_close(FAR struct file *filep)
{
  FAR struct coredump_procfs_file_s *file = filep->f_priv;

  file_close(&file->file);

  if (atomic_sub(&file->ctx->refs, 1) == 1)
    {
      kmm_free(file->ctx);
    }

  kmm_free(file);

  return OK;
}

/****************************************************************************
 * Name: coredump_procfs_read
 *
 * Description:
 *   Read from a coredump procfs entry, streaming the ELF image out.
 *
 ****************************************************************************/

static ssize_t coredump_procfs_read(FAR struct file *filep,
                                    FAR char *buffer, size_t buflen)
{
  FAR struct coredump_procfs_file_s *file = filep->f_priv;
  FAR struct coredump_procfs_s *ctx = file->ctx;
  off_t offset = filep->f_pos;
  ssize_t nread;

  if (offset >= ctx->entry.size)
    {
      return 0;
    }

  if (buflen > ctx->entry.size - offset)
    {
      buflen = ctx->entry.size - offset;
    }

  nread = file_seek(&file->file,
                    ctx->offset + sizeof(struct coredump_head_s) + offset,
                    SEEK_SET);
  if (nread < 0)
    {
      return nread;
    }

  nread = file_read(&file->file, buffer, buflen);
  if (nread > 0)
    {
      filep->f_pos += nread;
    }

  return nread;
}

/****************************************************************************
 * Name: coredump_procfs_remove
 *
 * Description:
 *   procfs_foreach() callback that drops a coredump entry on rescan.
 *   Detaches the entry from procfs and frees it once no open fd still
 *   references it; the backing device data is left untouched.
 *
 ****************************************************************************/

static void coredump_procfs_remove(FAR struct procfs_entry_s *entry,
                                   FAR void *arg)
{
  FAR struct coredump_procfs_s *ctx;

  if (entry->ops != &g_coredump_procfs_ops)
    {
      return;
    }

  ctx = container_of(entry, struct coredump_procfs_s, entry);
  procfs_unregister(&ctx->entry);
  if (atomic_sub(&ctx->refs, 1) == 1)
    {
      kmm_free(ctx);
    }
}

/****************************************************************************
 * Name: coredump_procfs_unlink
 *
 * Description:
 *   Handle unlink(2): clear the head to invalidate the dump, free entry.
 *   procfs has already removed the entry before invoking this callback.
 *
 ****************************************************************************/

static int coredump_procfs_unlink(FAR struct procfs_entry_s *entry,
                                  FAR const char *relpath)
{
  FAR struct coredump_procfs_s *ctx =
    container_of(entry, struct coredump_procfs_s, entry);
  struct coredump_head_s zero;
  struct file file;
  int ret;

  ret = file_open(&file, ctx->path, O_WRONLY | O_CLOEXEC);
  if (ret < 0)
    {
      goto out;
    }

  memset(&zero, 0, sizeof(zero));
  ret = file_seek(&file, ctx->offset, SEEK_SET);
  if (ret < 0)
    {
      goto errout;
    }

  ret = file_write(&file, &zero, sizeof(zero));
  if (ret != sizeof(zero))
    {
      ret = -EIO;
    }

errout:
  file_close(&file);

out:
  if (atomic_sub(&ctx->refs, 1) == 1)
    {
      kmm_free(ctx);
    }

  return ret;
}

/****************************************************************************
 * Name: coredump_procfs_register
 *
 * Description:
 *   Register a coredump procfs entry for a single valid dump at the given
 *   offset and size.
 *
 ****************************************************************************/

static int coredump_procfs_register(FAR const struct coredump_info_s *info,
                                    FAR const char *devpath, uint32_t seqno,
                                    bool compressed, off_t offset,
                                    off_t size)
{
  FAR struct coredump_procfs_s *ctx;
  FAR const char *ext;
  int i;

  ctx = kmm_zalloc(sizeof(*ctx));
  if (ctx == NULL)
    {
      return -ENOMEM;
    }

  ctx->info   = *info;
  ctx->offset = offset;
  atomic_set(&ctx->refs, 1);
  strlcpy(ctx->path, devpath, sizeof(ctx->path));

  ext = compressed ? "lzf" : "core";

  snprintf(ctx->name, sizeof(ctx->name),
           "coredump/%" PRIu32 "-%.16s-%jx.%s", seqno,
           info->name.version, (intmax_t)info->time.tv_sec, ext);

  /* Replace spaces and colons with dashes in filename */

  for (i = 0; ctx->name[i] != '\0'; i++)
    {
      if (ctx->name[i] == ' ' || ctx->name[i] == ':')
        {
          ctx->name[i] = '-';
        }
    }

  ctx->entry.pathpattern = ctx->name;
  ctx->entry.ops = &g_coredump_procfs_ops;
  ctx->entry.type = PROCFS_FILE_TYPE;
  ctx->entry.mode = 0600;
  ctx->entry.size = size;

  procfs_register(&ctx->entry);

  return OK;
}

/****************************************************************************
 * Name: coredump_scan_stream
 *
 * Description:
 *   Scan all slots for valid coredumps and register them in procfs.
 *
 ****************************************************************************/

static int coredump_scan_stream(FAR struct lib_sistream_s *stream,
                                FAR const char *devpath,
                                size_t nslot)
{
  struct lib_wrapsistream_s wrapstream;
  struct coredump_info_s info;
  struct coredump_head_s head;
  bool compressed;
  ssize_t nread;
  off_t devsize;
  off_t slotsize;
  off_t size;
  off_t end;
  off_t off;
  int ret;

  if (nslot == 0)
    {
      nslot = 1;
    }

  /* Drop stale entries so a rescan rebuilds procfs from the current
   * device contents; the backing data is left intact.
   */

  procfs_foreach(coredump_procfs_remove, NULL);

  devsize = lib_sistream_seek(stream, 0, SEEK_END);
  lib_sistream_seek(stream, 0, SEEK_SET);

  slotsize = devsize / nslot;
  if (slotsize <= 0)
    {
      return -EINVAL;
    }

  lib_wrapsistream_init(&wrapstream, stream);
  stream = (FAR struct lib_sistream_s *)&wrapstream;

  for (off = 0; off < devsize; off += slotsize)
    {
      lib_sistream_seek(stream, off, SEEK_SET);

      nread = lib_sistream_gets(stream, &head, sizeof(head));
      if (nread < (ssize_t)sizeof(head))
        {
          continue;
        }

      if (head.magic != COREDUMP_MAGIC)
        {
          continue;
        }

      if (coredump_get_info(stream, off + sizeof(head),
                            &info, &compressed) < 0)
        {
          continue;
        }

      /* info.size is the ELF size.  The info note closes the dump, so
       * after reading it the stream sits at the end of the last LZF block.
       */

      size = info.size;
      if (compressed)
        {
          end = lib_sistream_seek(stream, 0, SEEK_CUR);
          if (end < 0)
            {
              continue;
            }

          size = end - (off + sizeof(head));
          if (size <= 0)
            {
              size += devsize;
            }
        }

      ret = coredump_procfs_register(&info, devpath, head.seqno, compressed,
                                     off, size);
      if (ret < 0)
        {
          return ret;
        }

      off += ALIGN_UP(sizeof(head) + size, slotsize) - slotsize;

#  ifdef CONFIG_BOARD_COREDUMP_NSLOTS
      /* Track the next write position for the boot scan. */

      if (head.seqno + 1 > g_coredump.seqno)
        {
          g_coredump.seqno = head.seqno + 1;
          g_coredump.next  = (off + slotsize) % devsize;
        }
#  endif
    }

  return OK;
}

/****************************************************************************
 * Name: coredump_scan_path
 *
 * Description:
 *   Scan a runtime path (MTD/block/regular detected via stat) and register
 *   any dumps in procfs.  Triggered through coredump/ctl.
 *
 ****************************************************************************/

static int coredump_scan_path(FAR const char *path, size_t nslot)
{
  struct stat sb;
  int ret;

  ret = nx_stat(path, &sb, 1);
  if (ret < 0)
    {
      return ret;
    }

#  ifdef CONFIG_MTD
  if (S_ISMTD(sb.st_mode))
    {
      struct lib_mtdsistream_s scanstream;

      ret = lib_mtdsistream_open(&scanstream, path);
      if (ret < 0)
        {
          return ret;
        }

      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&scanstream,
                                 path, nslot);
      lib_mtdsistream_close(&scanstream);
      return ret;
    }
#  endif

#  ifdef CONFIG_FS_BLOCK_DRIVER
  if (S_ISBLK(sb.st_mode))
    {
      struct lib_blksistream_s scanstream;

      ret = lib_blksistream_open(&scanstream, path);
      if (ret < 0)
        {
          return ret;
        }

      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&scanstream,
                                 path, nslot);
      lib_blksistream_close(&scanstream);
      return ret;
    }
#  endif

  if (S_ISREG(sb.st_mode))
    {
      struct lib_filesistream_s scanstream;

      ret = lib_filesistream_open(&scanstream, path,
                                  O_RDONLY | O_CLOEXEC, 0);
      if (ret < 0)
        {
          return ret;
        }

      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&scanstream,
                                 path, nslot);
      lib_filesistream_close(&scanstream);
      return ret;
    }

  return -ENOTSUP;
}

/****************************************************************************
 * Name: coredump_ctl_read
 *
 * Description:
 *   procfs read callback for coredump/ctl.  Reports whether the coredump
 *   facility is currently enabled and which content level is selected.
 *
 ****************************************************************************/

static ssize_t coredump_ctl_read(FAR struct file *filep,
                                 FAR char *buffer, size_t buflen,
                                 FAR void *priv)
{
  char line[256];
  size_t linesize;
  off_t offset = filep->f_pos;
  ssize_t ret;

  linesize = procfs_snprintf(line, sizeof(line),
                             "enable: %s\n"
                             "level : %s\n"
                             "usage : echo on|off > /proc/coredump/ctl\n"
                             "        echo level <current|threads|full> > "
                             "/proc/coredump/ctl\n"
                             "        echo <path> <nslot> > "
                             "/proc/coredump/ctl\n",
                             g_coredump.enabled ? "on" : "off",
                             g_coredump_levelname[g_coredump.level]);

  ret = procfs_memcpy(line, linesize, buffer, buflen, &offset);
  if (ret > 0)
    {
      filep->f_pos += ret;
    }

  return ret;
}

/****************************************************************************
 * Name: coredump_ctl_write
 *
 * Description:
 *   procfs write callback for coredump/ctl.  Accepts:
 *     "on" / "off"           - enable / disable the coredump facility,
 *                              "1" and "0" are accepted as well,
 *     "level <name>"         - select the content level, one of "current",
 *                              "threads" or "full", or
 *     "<path> <nslot>"       - scan the device at <path> and register each
 *                              dump in procfs.
 *
 ****************************************************************************/

static ssize_t coredump_ctl_write(FAR struct file *filep,
                                  FAR const char *buffer, size_t buflen,
                                  FAR void *priv)
{
  char cmd[COREDUMP_DEVPATH_MAX];
  FAR char *arg;
  size_t nslot;
  size_t len;
  size_t i;
  int ret;

  if (buffer == NULL || buflen == 0)
    {
      return -EINVAL;
    }

  len = MIN(buflen, sizeof(cmd) - 1);
  memcpy(cmd, buffer, len);
  cmd[len] = '\0';

  cmd[strcspn(cmd, "\r\n")] = '\0';

  if (strcmp(cmd, "on") == 0 || strcmp(cmd, "1") == 0)
    {
      g_coredump.enabled = true;
      return buflen;
    }

  if (strcmp(cmd, "off") == 0 || strcmp(cmd, "0") == 0)
    {
      g_coredump.enabled = false;
      return buflen;
    }

  arg = strchr(cmd, ' ');
  if (arg == NULL)
    {
      return -EINVAL;
    }

  *arg++ = '\0';

  if (strcmp(cmd, "level") == 0)
    {
      for (i = 0; i < nitems(g_coredump_levelname); i++)
        {
          if (strcmp(arg, g_coredump_levelname[i]) == 0)
            {
              g_coredump.level = i;
              return buflen;
            }
        }

      return -EINVAL;
    }

  nslot = strtoul(arg, NULL, 0);

  ret = coredump_scan_path(cmd, nslot);
  return ret < 0 ? ret : buflen;
}
#endif /* CONFIG_FS_PROCFS_REGISTER */

#if defined(CONFIG_FS_PROCFS_REGISTER) && defined(CONFIG_BOARD_COREDUMP_NSLOTS)
/****************************************************************************
 * Name: coredump_boot_scan
 *
 * Description:
 *   Open the configured coredump device and scan it for valid coredumps,
 *   registering them in procfs.
 *
 ****************************************************************************/

static int coredump_boot_scan(void)
{
#  if defined(CONFIG_BOARD_COREDUMP_BLKDEV)
  struct lib_blksistream_s scanstream;
#  elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  struct lib_mtdsistream_s scanstream;
#  endif
  int ret = 0;

#  if defined(CONFIG_BOARD_COREDUMP_BLKDEV)
  ret = lib_blksistream_open(&scanstream, CONFIG_BOARD_COREDUMP_DEVPATH);
#  elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  ret = lib_mtdsistream_open(&scanstream, CONFIG_BOARD_COREDUMP_DEVPATH);
#  endif
  if (ret >= 0)
    {
      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&scanstream,
                                 CONFIG_BOARD_COREDUMP_DEVPATH,
                                 CONFIG_BOARD_COREDUMP_NSLOTS);

#  if defined(CONFIG_BOARD_COREDUMP_BLKDEV)
      lib_blksistream_close(&scanstream);
#  elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
      lib_mtdsistream_close(&scanstream);
#  endif
    }

  return ret;
}
#endif /* CONFIG_FS_PROCFS_REGISTER && CONFIG_BOARD_COREDUMP_NSLOTS */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: coredump_add_memory_region
 *
 * Description:
 *   Use coredump to dump the memory of the specified area.
 *
 ****************************************************************************/

int coredump_add_memory_region(FAR const void *ptr, size_t size,
                               uint32_t flags)
{
  FAR struct memory_region_s *region;
  size_t count = 1; /* 1 for end flag */
  int ret = OK;

  /* Registration starts before coredump_initialize(), and regions only
   * ever goes from NULL to non-NULL, so it marks the lock as live.
   */

  if (g_coredump.regions == NULL)
    {
      nxmutex_init(&g_coredump.regions_lock);
    }

  nxmutex_lock(&g_coredump.regions_lock);

  if (g_coredump.regions != NULL)
    {
      for (region = g_coredump.regions; region->start < region->end;
           region++)
        {
          count++;
        }
    }

  region = kmm_realloc(g_coredump.regions,
                       sizeof(struct memory_region_s) * (count + 1));
  if (region == NULL)
    {
      ret = -ENOMEM;
      goto out;
    }

  region[count - 1].start = (uintptr_t)ptr;
  region[count - 1].end = (uintptr_t)ptr + size;
  region[count - 1].flags = flags;
  region[count].start = 0;
  region[count].end = 0;
  region[count].flags = 0;

  g_coredump.regions = region;

out:
  nxmutex_unlock(&g_coredump.regions_lock);
  return ret;
}

/****************************************************************************
 * Name: coredump_remove_memory_region
 *
 * Description:
 *   Remove a previously registered memory region from the coredump list.
 *
 ****************************************************************************/

int coredump_remove_memory_region(FAR const void *ptr, size_t size)
{
  FAR struct memory_region_s *region;
  size_t i;

  if (g_coredump.regions == NULL)
    {
      return -ENOENT;
    }

  nxmutex_lock(&g_coredump.regions_lock);

  region = g_coredump.regions;

  for (i = 0; region[i].start < region[i].end; i++)
    {
      if (region[i].start == (uintptr_t)ptr &&
          region[i].end == (uintptr_t)ptr + size)
        {
          /* Copy each subsequent entry forward, including terminator */

          do
            {
              region[i] = region[i + 1];
            }
          while (region[i++].start != 0);

          nxmutex_unlock(&g_coredump.regions_lock);
          return 0;
        }
    }

  nxmutex_unlock(&g_coredump.regions_lock);
  return -ENOENT;
}

/****************************************************************************
 * Name: coredump_initialize
 *
 * Description:
 *   Initialize the coredump facility.  Called once and only from
 *   nx_start_application.
 *
 ****************************************************************************/

int coredump_initialize(void)
{
  int ret = OK;

#if defined(CONFIG_FS_PROCFS_REGISTER) && defined(CONFIG_BOARD_COREDUMP_NSLOTS)
  coredump_boot_scan();
#endif

#ifdef CONFIG_BOARD_COREDUMP_BLKDEV
  ret = lib_blkoutstream_open(&g_coredump.devstream,
                              CONFIG_BOARD_COREDUMP_DEVPATH);
#elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  ret = lib_mtdoutstream_open(&g_coredump.devstream,
                              CONFIG_BOARD_COREDUMP_DEVPATH);
#elif defined(CONFIG_BOARD_COREDUMP_MEMDEV)
  ret = lib_fileoutstream_open(&g_coredump.devstream,
                               CONFIG_BOARD_COREDUMP_DEVPATH,
                               O_RDWR, 0666);
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
  ret = lib_netpolloutstream_init(&g_coredump.netpollstream,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_INTF,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_PORT,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_IPADDR,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_MAC);
  if (ret < 0)
    {
      _emerg("%s Coredump netpoll init failed:%d\n",
             CONFIG_BOARD_COREDUMP_NETPOLL_INTF, ret);
      return ret;
    }
#endif

#ifdef CONFIG_BOARD_COREDUMP_DEVPATH
  if (ret < 0)
    {
      _emerg("%s Coredump device init failed:%d\n",
             CONFIG_BOARD_COREDUMP_DEVPATH, ret);
    }
  else
#endif
    {
      g_coredump.enabled = true;
      g_coredump.level   = COREDUMP_LEVEL_DEFAULT;
#ifdef CONFIG_FS_PROCFS_REGISTER
      procfs_create_custom("coredump/ctl", 0644,
                           coredump_ctl_read, coredump_ctl_write, NULL);
#endif
    }

  return ret;
}

/****************************************************************************
 * Name: coredump_dump
 *
 * Description:
 *   Do coredump of the task specified by tcb.
 *
 * Input Parameters:
 *   tcb - The crashing task.  All tasks are dumped unless the level is
 *         CURRENT and tcb is not NULL, in which case only tcb is dumped.
 *
 ****************************************************************************/

void coredump_dump(FAR struct tcb_s *tcb)
{
  if (!g_coredump.enabled)
    {
      _emerg("Coredump is disabled.\n");
      return;
    }

  if (g_coredump.level != COREDUMP_LEVEL_CURRENT)
    {
      tcb = NULL;
    }

#ifdef CONFIG_BOARD_COREDUMP_PRINT_REGIONS
  coredump_print_memory_regions();
#endif
#ifdef CONFIG_BOARD_COREDUMP_SYSLOG
  coredump_dump_syslog(tcb);
#elif defined(CONFIG_BOARD_COREDUMP_DEVPATH)
  coredump_dump_dev(tcb);
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
  coredump_dump_netpoll(tcb);
#endif
}

/****************************************************************************
 * Name: coredump
 *
 * Description:
 *   This function for generating core dump stream.
 *
 * Input Parameters:
 *   regions - The memory regions to dump, or NULL for the register
 *             context, the interrupt stacks, the registered regions and
 *             the board memory range.
 *   stream  - The output stream.
 *   pid     - The task ID to dump, or INVALID_PROCESS_ID to dump every
 *             task.  Independent of level.
 *   level   - How much memory to dump, one of COREDUMP_LEVEL_CURRENT,
 *             COREDUMP_LEVEL_THREADS or COREDUMP_LEVEL_FULL.
 *
 ****************************************************************************/

int coredump(FAR const struct memory_region_s *regions,
             FAR struct lib_outstream_s *stream,
             pid_t pid, uint32_t level)
{
  FAR struct tcb_s *tcb = NULL;
  int ret;

  /* Resolve the pid to a TCB once, holding a reference for the whole dump.
   * INVALID_PROCESS_ID keeps the "dump all tasks" semantics (tcb == NULL).
   */

  if (pid != INVALID_PROCESS_ID)
    {
      tcb = nxsched_get_tcb(pid);
      if (tcb == NULL)
        {
          return -EINVAL;
        }
    }

  ret = coredump_with_tcb(regions, stream, tcb, level);

  nxsched_put_tcb(tcb);

  return ret;
}

/****************************************************************************
 * Name: coredump_get_info
 *
 * Description:
 *   Read a stored coredump's metadata (size/time/uname) from the info
 *   note.  base points at the payload, right after the plaintext head.
 *
 ****************************************************************************/

int coredump_get_info(FAR struct lib_sistream_s *stream,
                      off_t base,
                      FAR struct coredump_info_s *info,
                      FAR bool *compressed)
{
  char name[COREDUMP_INFONAME_SIZE];
  char magic[2];
  Elf_Ehdr ehdr;
  Elf_Phdr phdr;
  Elf_Nhdr nhdr;
  int ret;

  lib_sistream_seek(stream, base, SEEK_SET);
  ret = lib_sistream_gets(stream, magic, sizeof(magic));
  if (ret != sizeof(magic))
    {
      return ret < 0 ? ret : -EIO;
    }

  lib_sistream_seek(stream, base, SEEK_SET);

  *compressed = false;
  if (magic[0] == 'Z' && magic[1] == 'V')
    {
      *compressed = true;
#ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
      lib_lzfsistream(&g_lzfstream.i, stream);
      base = 0;
      stream = (FAR struct lib_sistream_s *)&g_lzfstream.i;
#else
      return -ENOTSUP;
#endif
    }

  ret = lib_sistream_gets(stream, &ehdr, sizeof(ehdr));
  if (ret != sizeof(ehdr))
    {
      return ret < 0 ? ret : -EIO;
    }

  if (memcmp(ehdr.e_ident, ELFMAG, EI_MAGIC_SIZE) != 0)
    {
      return -EINVAL;
    }

  /* The last program header contains the info note. */

  ret = lib_sistream_seek(stream, base + ehdr.e_phoff +
                        ehdr.e_phentsize * (ehdr.e_phnum - 1),
                        SEEK_SET);
  if (ret < 0)
    {
      return ret;
    }

  ret = lib_sistream_gets(stream, &phdr, sizeof(phdr));
  if (ret != sizeof(phdr))
    {
      return ret < 0 ? ret : -EIO;
    }

  ret = lib_sistream_seek(stream, base + phdr.p_offset, SEEK_SET);
  if (ret < 0)
    {
      return ret;
    }

  ret = lib_sistream_gets(stream, &nhdr, sizeof(nhdr));
  if (ret != sizeof(nhdr))
    {
      return ret < 0 ? ret : -EIO;
    }

  if (nhdr.n_type != COREDUMP_MAGIC ||
      nhdr.n_namesz != COREDUMP_INFONAME_SIZE ||
      nhdr.n_descsz != sizeof(struct coredump_info_s))
    {
      return -EINVAL;
    }

  ret = lib_sistream_gets(stream, name, nhdr.n_namesz);
  if (ret != nhdr.n_namesz)
    {
      return ret < 0 ? ret : -EIO;
    }

  if (strncmp(name, "NuttX", 6) != 0)
    {
      return -EINVAL;
    }

  ret = lib_sistream_gets(stream, info, sizeof(*info));
  if (ret != sizeof(*info))
    {
      return ret < 0 ? ret : -EIO;
    }

  if (info->size == 0)
    {
      return -EINVAL;
    }

  return OK;
}
