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

#include <string.h>
#include <syslog.h>
#include <fcntl.h>
#include <unistd.h>

#include <nuttx/config.h>
#include <nuttx/debug.h>

#include <nuttx/coredump.h>
#include <nuttx/elf.h>
#include <nuttx/mm/kasan.h>
#include <nuttx/lib/lib.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/percpu.h>
#include <nuttx/syslog/syslog.h>
#include <nuttx/mutex.h>
#ifdef CONFIG_BOARD_COREDUMP_PROCFS
#  include <nuttx/fs/fs.h>
#  include <nuttx/fs/procfs.h>
#  include <nuttx/kmalloc.h>
#endif

#include "sched/sched.h"
#include "coredump.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Segment alignment only pads the dump to page granularity.  GDB reads
 * segments by p_offset/p_filesz and does not require page alignment, so a
 * smaller power-of-two alignment shrinks the core file (less zero padding
 * between segments).  64 matches the stack segment alignment below.
 */

#define ELF_PAGESIZE    64

#if defined(CONFIG_BOARD_COREDUMP_BLKDEV) || \
    defined(CONFIG_BOARD_COREDUMP_MTDDEV) || \
    defined(CONFIG_BOARD_COREDUMP_MEMDEV)
#  define CONFIG_BOARD_COREDUMP_DEV
#endif

#define PROGRAM_ALIGNMENT 64

/* Architecture can overwrite the default XCPTCONTEXT alignment */

#ifndef XCPTCONTEXT_ALIGN
#  define XCPTCONTEXT_ALIGN 16
#endif

#define PID0_REPLACE  INT32_MAX

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This struct provides a description of the dump information of
 * memory regions.
 */
#ifdef CONFIG_BOARD_COREDUMP_PROCFS

#define COREDUMP_NAME_MAX       64
#define COREDUMP_DEVPATH_MAX    64

/* A stored core dump exposed through /proc/coredump.  The backing data
 * lives on the storage device; the procfs entry only points at it.
 */

struct coredump_procfs_s
{
  struct procfs_entry_s  entry;
  struct coredump_info_s info;
  off_t                  offset;
  atomic_t               refs;
  char                   name[COREDUMP_NAME_MAX];
  char                   path[COREDUMP_DEVPATH_MAX];
};

/* Per-open state of a /proc/coredump/<dump> file. */

struct coredump_procfs_file_s
{
  struct procfs_file_s   base;
  FAR struct coredump_procfs_s *ctx;
  struct file            file;
};

/* Per-open state of /proc/coredump/ctl. */

struct coredump_ctl_file_s
{
  struct procfs_file_s   base;
};

#endif /* CONFIG_BOARD_COREDUMP_PROCFS */
/* A region is emitted when its own level is at least the active one:
 * FULL dumps keep everything, THREADS keeps the per-task data and the
 * regions marked for it, CURRENT keeps only the regions tied to the
 * crashing task.
 */

#define COREDUMP_KEEP_REGION(r, level) \
        (PF_COREDUMP_LEVEL((r)->flags) >= (level))

struct elf_dumpinfo_s
{
  FAR const struct memory_region_s *regions;
  FAR struct lib_outstream_s       *stream;
  pid_t                             pid;
  FAR struct tcb_s                 *tcb;
  uint32_t                          level;
};

typedef uint8_t running_regs_t[XCPTCONTEXT_SIZE]
                aligned_data(XCPTCONTEXT_ALIGN);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BSS_BMP(running_regs_t, g_running_regs);
#define g_running_regs this_cpu_var_bmp(g_running_regs)

/* Runtime content level, changed through /proc/coredump/ctl. */

static uint32_t g_coredump_level;

/* Whether a crash writes a core dump at all. */

static bool g_coredump_enabled = true;

#ifdef CONFIG_BOARD_COREDUMP_DEV
/* Sequence number of the next core dump written to the device. */

static uint32_t g_coredump_seqno;

#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
/* Offset of the slot the next core dump is written to. */

static off_t g_coredump_next;
#endif
#endif

#ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
/* One instance per CPU: the output side compresses the dump, the input
 * side reads a stored dump back for coredump_get_info().
 */

union lzfstream_u
{
  struct lib_lzfoutstream_s o;
  struct lib_lzfsistream_s  i;
};

static DEFINE_PER_CPU_BSS_BMP(union lzfstream_u, g_lzfstream);
#define g_lzfstream this_cpu_var_bmp(g_lzfstream)
#endif

#ifdef CONFIG_BOARD_COREDUMP_SYSLOG
static DEFINE_PER_CPU_BSS_BMP(struct lib_syslogstream_s, g_syslogstream);
#define g_syslogstream this_cpu_var_bmp(g_syslogstream)
#  ifdef CONFIG_BOARD_COREDUMP_BASE64STREAM
static DEFINE_PER_CPU_BSS_BMP(struct lib_base64outstream_s, g_base64stream);
#define g_base64stream this_cpu_var_bmp(g_base64stream)
#  else
static DEFINE_PER_CPU_BSS_BMP(struct lib_hexdumpstream_s, g_hexstream);
#define g_hexstream this_cpu_var_bmp(g_hexstream)
#  endif
#endif

#ifdef CONFIG_BOARD_COREDUMP_BLKDEV
static DEFINE_PER_CPU_BSS_BMP(struct lib_blkoutstream_s, g_devstream);
#define g_devstream this_cpu_var_bmp(g_devstream)
#elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
static DEFINE_PER_CPU_BSS_BMP(struct lib_mtdoutstream_s, g_devstream);
#define g_devstream this_cpu_var_bmp(g_devstream)
#elif defined(CONFIG_BOARD_COREDUMP_MEMDEV)
static DEFINE_PER_CPU_BSS_BMP(struct lib_fileinstream_s, g_devinstream);
#define g_devinstream this_cpu_var_bmp(g_devinstream)
static DEFINE_PER_CPU_BSS_BMP(struct lib_fileoutstream_s, g_devstream);
#define g_devstream this_cpu_var_bmp(g_devstream)
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
static DEFINE_PER_CPU_BSS_BMP(struct lib_netpolloutstream_s,
                                   g_netpollstream);
#define g_netpollstream this_cpu_var_bmp(g_netpollstream)
#endif

#ifdef CONFIG_BOARD_MEMORY_RANGE
static const struct memory_region_s g_memory_region[] =
  {
    CONFIG_BOARD_MEMORY_RANGE
  };
#endif
static DEFINE_PER_CPU_BSS_BMP(const struct memory_region_s *, g_regions);
#define g_regions this_cpu_var_bmp(g_regions)

static mutex_t g_regions_lock = NXMUTEX_INITIALIZER;
static DEFINE_PER_CPU_BSS_BMP(bool, g_stream_initialized);
#define g_stream_initialized this_cpu_var_bmp(g_stream_initialized)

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
  size_t total = len;
  int ret = 0;

  while (total > 0)
    {
      ret = lib_stream_puts(cinfo->stream, ptr, total);
      if (ret <= 0)
        {
          break;
        }

      total -= ret;
      ptr   += ret;
    }

  return ret < 0 ? ret : len - total;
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
  off_t align = ALIGN_UP(cinfo->stream->nput,
                         ELF_PAGESIZE) - cinfo->stream->nput;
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

static int elf_emit_hdr(FAR struct elf_dumpinfo_s *cinfo,
                        int segs)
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
  ehdr.e_phnum             = segs;

  return elf_emit(cinfo, &ehdr, sizeof(ehdr));
}

/****************************************************************************
 * Name: elf_exist_hdr
 *
 * Description:
 *   Determine whether there is an elf header in device.
 *
 ****************************************************************************/

# if defined(CONFIG_BOARD_COREDUMP_MEMDEV) && \
     !defined(CONFIG_BOARD_COREDUMP_OVERWRITE)
static bool elf_exist_hdr(FAR struct lib_instream_s *instream)
{
  int ret;

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  struct lzf_header_s hdr;
# else
  Elf_Ehdr hdr;
#  endif

  ret = lib_stream_gets(instream, &hdr, sizeof(hdr));
  if (ret != sizeof(hdr))
    {
      return false;
    }

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  return memcmp(hdr.lzf_magic, "ZV", 2) == 0;
#  else
  return memcmp(hdr.e_ident, ELFMAG, EI_MAGIC_SIZE) == 0;
#endif
}
#endif

/****************************************************************************
 * Name: elf_get_ntcb
 *
 * Description:
 *   Calculate the note segment size
 *
 ****************************************************************************/

static int elf_get_ntcb(void)
{
  int count = 0;
  int i;

  for (i = 0; i < g_npidhash; i++)
    {
      if (g_pidhash[i] != NULL)
        {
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

static int elf_get_note_size(int stksegs)
{
  int total;

  total  = stksegs * (sizeof(Elf_Nhdr) + COREDUMP_INFONAME_SIZE +
                      sizeof(elf_prstatus_t));
  total += stksegs * (sizeof(Elf_Nhdr) + COREDUMP_INFONAME_SIZE +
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

  /* GDB treats PID 0 as invalid: for a core file it assigns an unused ID,
   * and for the GDB stub 0 means "any thread".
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
          up_saveusercontext(g_running_regs);
          regs = (FAR uintptr_t *)g_running_regs;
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
  int i;

  if (cinfo->pid == INVALID_PROCESS_ID)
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

      if (cinfo->level != COREDUMP_LEVEL_CURRENT)
        {
          for (i = 0; i < g_npidhash; i++)
            {
              if (g_pidhash[i] != NULL && g_pidhash[i] != rtcb)
                {
                  elf_emit_tcb_note(cinfo, g_pidhash[i]);
                }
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
  int i;

  if (cinfo->pid == INVALID_PROCESS_ID)
    {
      FAR struct tcb_s *rtcb = running_task();

      if (rtcb != NULL)
        {
          elf_emit_tcb_stack(cinfo, rtcb);
        }

      if (cinfo->level != COREDUMP_LEVEL_CURRENT)
        {
          for (i = 0; i < g_npidhash; i++)
            {
              if (g_pidhash[i] != NULL && g_pidhash[i] != rtcb)
                {
                  elf_emit_tcb_stack(cinfo, g_pidhash[i]);
                }
            }
        }
    }
  else
    {
      elf_emit_tcb_stack(cinfo, cinfo->tcb);
    }
}

/****************************************************************************
 * Name: elf_emit_memory
 *
 * Description:
 *   Fill the note segment information
 *
 ****************************************************************************/

static void elf_emit_memory(FAR struct elf_dumpinfo_s *cinfo, int memsegs)
{
  int i;

  for (i = 0; cinfo->regions[i].start < cinfo->regions[i].end; i++)
    {
      if (!COREDUMP_KEEP_REGION(&cinfo->regions[i], cinfo->level))
        {
          continue;
        }

      if (cinfo->regions[i].flags & PF_REGISTER)
        {
          FAR uintptr_t *start = (FAR uintptr_t *)cinfo->regions[i].start;
          FAR uintptr_t *end = (FAR uintptr_t *)cinfo->regions[i].end;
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
          /* Skip the Non-Write segment because it's unnecessary. */

          if ((cinfo->regions[i].flags & PF_W) == 0)
            {
              continue;
            }

          elf_emit(cinfo, (FAR void *)cinfo->regions[i].start,
                   cinfo->regions[i].end - cinfo->regions[i].start);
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

  info.size = cinfo->stream->nput + sizeof(info);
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

static void elf_emit_phdr(FAR struct elf_dumpinfo_s *cinfo,
                          int stksegs, int memsegs)
{
  off_t offset = cinfo->stream->nput +
                 (stksegs + memsegs + 1 + 1) * sizeof(Elf_Phdr);
  Elf_Phdr phdr;
  int i;

  memset(&phdr, 0, sizeof(Elf_Phdr));

  phdr.p_type   = PT_NOTE;
  phdr.p_offset = offset;
  phdr.p_filesz = elf_get_note_size(stksegs);
  offset       += phdr.p_filesz;

  elf_emit(cinfo, &phdr, sizeof(phdr));

  phdr.p_align  = ELF_PAGESIZE;
  if (cinfo->pid == INVALID_PROCESS_ID)
    {
      FAR struct tcb_s *rtcb = running_task();

      if (rtcb != NULL)
        {
          elf_emit_tcb_phdr(cinfo, rtcb, &phdr, &offset);
        }

      for (i = 0; i < g_npidhash; i++)
        {
          if (g_pidhash[i] != NULL && g_pidhash[i] != rtcb)
            {
              elf_emit_tcb_phdr(cinfo, g_pidhash[i], &phdr, &offset);
            }
        }
    }
  else
    {
      elf_emit_tcb_phdr(cinfo, cinfo->tcb, &phdr, &offset);
    }

  /* Write program headers for segments dump */

  for (i = 0; i < memsegs; i++)
    {
      phdr.p_type   = PT_LOAD;
      phdr.p_offset = ALIGN_UP(offset, ELF_PAGESIZE);
      phdr.p_vaddr  = cinfo->regions[i].start;
      phdr.p_paddr  = phdr.p_vaddr;
      phdr.p_filesz = cinfo->regions[i].end - cinfo->regions[i].start;
      phdr.p_memsz  = phdr.p_filesz;
      phdr.p_flags  = cinfo->regions[i].flags;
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
static void
coredump_print_memory_regions(FAR const struct memory_region_s *regions)
{
  int i;

  if (regions == NULL)
    {
      _alert("No memory regions defined.\n");
      return;
    }

  _alert("Memory regions will be printed:\n");
  for (i = 0; regions[i].start < regions[i].end; i++)
    {
      _alert("Region[%d] start=0x%" PRIxPTR ", end=0x%" PRIxPTR "\n",
             i, regions[i].start, regions[i].end);
      *(volatile int *)regions[i].start;
      *(volatile int *)(regions[i].end - sizeof(int));
    }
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
static void coredump_dump_syslog(pid_t pid, uint32_t level)
{
  FAR void *stream;
  FAR const char *streamname;
  int logmask;

  logmask = nx_setlogmask(LOG_UPTO(LOG_ALERT));

  _alert("Start coredump:\n");

  /* Initialize hex output stream */

  lib_syslogstream(&g_syslogstream, LOG_EMERG);
  stream = &g_syslogstream;
#ifdef CONFIG_BOARD_COREDUMP_BASE64STREAM
  lib_base64outstream(&g_base64stream, stream);
  stream = &g_base64stream;
  streamname = "base64";
#else
  lib_hexdumpstream(&g_hexstream, stream);
  stream = &g_hexstream;
  streamname = "hex";
#endif

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION

  /* Initialize LZF compression stream */

  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = &g_lzfstream.o;
#  endif

  /* Do core dump */

  coredump(g_regions, stream, pid, level);

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  _alert("Coredump finish (Compression Enabled). %s formatted\n",
         streamname);
#  else
  _alert("Coredump finish. %s formatted\n", streamname);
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

#ifdef CONFIG_BOARD_COREDUMP_DEV
static void coredump_dump_dev(pid_t pid, uint32_t level)
{
#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  struct lib_wrapsostream_s wrapstream;
  off_t devsize;
  off_t slotsize;
#endif
  FAR void *stream = &g_devstream;
  struct coredump_head_s head;
  int ret;

# if defined(CONFIG_BOARD_COREDUMP_BLKDEV) || defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  if (g_devstream.inode == NULL)
# else
  if (g_devstream.file.f_inode == NULL)
# endif
    {
      _alert("Coredump device not found\n");
      return;
    }

# if defined(CONFIG_BOARD_COREDUMP_MEMDEV) && \
     !defined(CONFIG_BOARD_COREDUMP_OVERWRITE)
  if (elf_exist_hdr((FAR struct lib_instream_s *)&g_devinstream))
    {
      _alert("Coredump memory device already exist:%s\n",
             CONFIG_BOARD_COREDUMP_DEVPATH);
      return;
    }
# endif

#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  /* The storage is a ring of slots: write the new dump into the slot
   * after the previous one, wrapping back to the beginning of the
   * device when the end is reached.
   */

  lib_wrapsostream_init(&wrapstream, &g_devstream.common);
  lib_stream_seek(&wrapstream, g_coredump_next, SEEK_SET);
  stream = &wrapstream;
#endif

  /* The head stays outside a compressed payload so a reader can find
   * and compare dumps without inflating them.
   */

  head.magic = COREDUMP_MAGIC;
  head.seqno = g_coredump_seqno++;
  lib_stream_puts(stream, &head, sizeof(head));

# ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = &g_lzfstream.o;
# endif

  ret = coredump(g_regions, stream, pid, level);
  if (ret < 0)
    {
      _alert("Coredump fail %d\n", ret);
      return;
    }

#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
  /* Advance to the next slot boundary for the following dump. */

  devsize  = lib_stream_seek(&g_devstream.common, 0, SEEK_END);
  slotsize = devsize / CONFIG_BOARD_COREDUMP_NSLOTS;
  if (slotsize > 0)
    {
      g_coredump_next =
        ALIGN_UP(lib_stream_nput(&wrapstream), slotsize) % devsize;
    }
#endif

  _alert("Coredump finish, write %" PRIdOFF " bytes to %s\n",
         g_devstream.common.nput, CONFIG_BOARD_COREDUMP_DEVPATH);
}
#endif

#ifdef CONFIG_BOARD_COREDUMP_NETPOLL
/****************************************************************************
 * Name: coredump_dump_netpoll
 *
 * Description:
 *   Send coredump to netpoll.
 *
 ****************************************************************************/

static void coredump_dump_netpoll(pid_t pid, uint32_t level)
{
  FAR void *stream = &g_netpollstream.common;
  int ret;

#  ifdef CONFIG_BOARD_COREDUMP_COMPRESSION
  lib_lzfoutstream(&g_lzfstream.o, stream);
  stream = &g_lzfstream.o;
#  endif

  ret = coredump(g_regions, stream, pid, level);
  if (ret < 0)
    {
      _alert("Coredump fail %d\n", ret);
      return;
    }

  _alert("Coredump finish, send %" PRIuOFF " bytes over netpoll\n",
         g_netpollstream.common.nput);
}
#endif

/****************************************************************************
 * Name: coredump_initialize_memory_region
 *
 * Description:
 *   initialize the memory region with board memory range specified in config
 *
 ****************************************************************************/

noinline_function
static int coredump_initialize_memory_region(void)
{
#ifdef CONFIG_BOARD_MEMORY_RANGE
  if (g_regions == NULL)
    {
      g_regions = g_memory_region;
    }
#endif

  return OK;
}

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
  int ret;

  nxmutex_lock(&g_regions_lock);

  ret = coredump_initialize_memory_region();
  if (ret < 0)
    {
      nxmutex_unlock(&g_regions_lock);
      return ret;
    }

  if (g_regions != NULL)
    {
      region = (FAR struct memory_region_s *)g_regions;

      while (region->start < region->end)
        {
          if ((uintptr_t)ptr >= region->start &&
              (uintptr_t)ptr + size < region->end)
            {
              /* Already watched */

              nxmutex_unlock(&g_regions_lock);
              return 0;
            }
          else if ((uintptr_t)ptr < region->start &&
                   (uintptr_t)ptr + size >= region->end)
            {
              /* start out of region, end out of region */

              region->start = (uintptr_t)ptr;
              region->end = (uintptr_t)ptr + size;
              nxmutex_unlock(&g_regions_lock);
              return 0;
            }
          else if ((uintptr_t)ptr < region->start &&
                   (uintptr_t)ptr + size >= region->start)
            {
              /* start out of region, end in region */

              region->start = (uintptr_t)ptr;
              nxmutex_unlock(&g_regions_lock);
              return 0;
            }
          else if ((uintptr_t)ptr < region->end &&
                   (uintptr_t)ptr + size >= region->end)
            {
              /* start in region, end out of region */

              region->end = (uintptr_t)ptr + size;
              nxmutex_unlock(&g_regions_lock);
              return 0;
            }

          count++;
          region++;
        }

      /* Need a new region */
    }

  region = lib_malloc(sizeof(struct memory_region_s) * (count + 1));
  if (region == NULL)
    {
      nxmutex_unlock(&g_regions_lock);
      return -ENOMEM;
    }

  if (g_regions != NULL)
    {
      memcpy(region, g_regions, sizeof(struct memory_region_s) * count);
    }

  if (g_regions != NULL
#ifdef CONFIG_BOARD_MEMORY_RANGE
    && g_regions != g_memory_region
#endif
    )
    {
      lib_free((FAR void *)g_regions);
    }

  region[count - 1].start = (uintptr_t)ptr;
  region[count - 1].end = (uintptr_t)ptr + size;
  region[count - 1].flags = flags;
  region[count].start = 0;
  region[count].end = 0;
  region[count].flags = 0;

  g_regions = region;
  nxmutex_unlock(&g_regions_lock);
  return 0;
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

  nxmutex_lock(&g_regions_lock);

  if (g_regions == NULL)
    {
      nxmutex_unlock(&g_regions_lock);
      return -ENOENT;
    }

  region = (FAR struct memory_region_s *)g_regions;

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

          nxmutex_unlock(&g_regions_lock);
          return 0;
        }
    }

  nxmutex_unlock(&g_regions_lock);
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
#ifdef CONFIG_BOARD_COREDUMP_PROCFS

/****************************************************************************
 * Private Function Prototypes (procfs)
 ****************************************************************************/

static int coredump_procfs_open(FAR struct file *filep,
                                FAR const char *relpath,
                                int oflags, mode_t mode);
static int coredump_procfs_close(FAR struct file *filep);
static ssize_t coredump_procfs_read(FAR struct file *filep,
                                    FAR char *buffer, size_t buflen);
static int coredump_procfs_unlink(FAR struct procfs_entry_s *entry,
                                  FAR const char *relpath);

/****************************************************************************
 * Private Data (procfs)
 ****************************************************************************/

static FAR const char * const g_coredump_levelname[] =
{
  "full",
  "threads",
  "current"
};

static const struct procfs_operations g_coredump_procfs_ops =
{
  coredump_procfs_open,     /* open */
  coredump_procfs_close,    /* close */
  coredump_procfs_read,     /* read */
  NULL,                     /* write */
  NULL,                     /* poll */
  NULL,                     /* opendir */
  NULL,                     /* closedir */
  NULL,                     /* readdir */
  NULL,                     /* rewinddir */
  NULL,                     /* stat */
  coredump_procfs_unlink,   /* unlink */
};

static int coredump_ctl_open(FAR struct file *filep,
                             FAR const char *relpath,
                             int oflags, mode_t mode);
static int coredump_ctl_close(FAR struct file *filep);
static ssize_t coredump_ctl_read(FAR struct file *filep,
                                 FAR char *buffer, size_t buflen);
static ssize_t coredump_ctl_write(FAR struct file *filep,
                                  FAR const char *buffer, size_t buflen);

static const struct procfs_operations g_coredump_ctl_ops =
{
  coredump_ctl_open,        /* open */
  coredump_ctl_close,       /* close */
  coredump_ctl_read,        /* read */
  coredump_ctl_write,       /* write */
  NULL,                     /* poll */
  NULL,                     /* opendir */
  NULL,                     /* closedir */
  NULL,                     /* readdir */
  NULL,                     /* rewinddir */
  NULL,                     /* stat */
  NULL,                     /* unlink */
};

static struct procfs_entry_s g_coredump_ctl_entry =
{
  .pathpattern = "coredump/ctl",
  .ops         = &g_coredump_ctl_ops,
  .type        = PROCFS_FILE_TYPE,
  .mode        = 0644,
};

/****************************************************************************
 * Name: coredump_procfs_open
 *
 * Description:
 *   Open a stored core dump: allocate the per-open state and open the
 *   backing device, positioned past the plaintext head.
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

  file = kmm_malloc(sizeof(*file));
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
 *   Close a stored core dump: release the backing device and the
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
 *   Stream the ELF image of a stored core dump out.
 *
 ****************************************************************************/

static ssize_t coredump_procfs_read(FAR struct file *filep,
                                    FAR char *buffer, size_t buflen)
{
  FAR struct coredump_procfs_file_s *file = filep->f_priv;
  FAR struct coredump_procfs_s *ctx = file->ctx;
  off_t offset = filep->f_pos;
  ssize_t nread;

  if (offset >= (off_t)ctx->info.size)
    {
      return 0;
    }

  if (buflen > ctx->info.size - offset)
    {
      buflen = ctx->info.size - offset;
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
 *   Handle unlink(2) on a stored core dump: clear the head to invalidate
 *   the dump and release the entry.  procfs has already unregistered the
 *   entry before invoking this callback.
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
  if (ret >= 0)
    {
      memset(&zero, 0, sizeof(zero));
      file_seek(&file, ctx->offset, SEEK_SET);
      file_write(&file, &zero, sizeof(zero));
      file_close(&file);
    }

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
 *   Register one stored core dump found by the scan.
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

  /* Replace spaces and colons with dashes in the file name. */

  for (i = 0; ctx->name[i] != '\0'; i++)
    {
      if (ctx->name[i] == ' ' || ctx->name[i] == ':')
        {
          ctx->name[i] = '-';
        }
    }

  ctx->entry.pathpattern = ctx->name;
  ctx->entry.ops         = &g_coredump_procfs_ops;
  ctx->entry.type        = PROCFS_FILE_TYPE;
  ctx->entry.mode        = 0600;
  ctx->entry.size        = size;

  procfs_register(&ctx->entry);
  return OK;
}

/****************************************************************************
 * Name: coredump_scan_stream
 *
 * Description:
 *   Scan all slots of a seekable input stream for valid core dumps and
 *   register them in procfs.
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
  off_t off;
  int ret;

  if (nslot == 0)
    {
      nslot = 1;
    }

  /* Drop stale entries so a rescan rebuilds /proc/coredump from the
   * current device contents; the backing data is left intact.
   */

  procfs_foreach(coredump_procfs_remove, NULL);

  devsize = lib_stream_seek(stream, 0, SEEK_END);
  if (devsize <= 0)
    {
      return -EINVAL;
    }

  lib_stream_seek(stream, 0, SEEK_SET);

  slotsize = devsize / nslot;
  if (slotsize <= 0)
    {
      return -EINVAL;
    }

  lib_wrapsistream_init(&wrapstream, stream);
  stream = (FAR struct lib_sistream_s *)&wrapstream;

  for (off = 0; off < devsize; off += slotsize)
    {
      lib_stream_seek(stream, off, SEEK_SET);

      nread = lib_stream_gets(stream, &head, sizeof(head));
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

      ret = coredump_procfs_register(&info, devpath, head.seqno, compressed,
                                     off, info.size);
      if (ret < 0)
        {
          return ret;
        }

      off += ALIGN_UP(sizeof(head) + info.size, slotsize) - slotsize;

#ifdef CONFIG_BOARD_COREDUMP_NSLOTS
      /* Remember where the following dump would continue. */

      if (head.seqno + 1 > g_coredump_seqno)
        {
          g_coredump_seqno = head.seqno + 1;
          g_coredump_next  = (off + slotsize) % devsize;
        }
#endif
    }

  return OK;
}

/****************************************************************************
 * Name: coredump_scan_path
 *
 * Description:
 *   Scan the device at path and register every core dump it holds in
 *   procfs.  Triggered through /proc/coredump/ctl.
 *
 ****************************************************************************/

static int coredump_scan_path(FAR const char *path, size_t nslot)
{
  struct lib_blksistream_s blkstream;
  struct lib_rawsistream_s rawstream;
  struct stat sb;
  int ret;

  ret = stat(path, &sb);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_FS_BLOCK_DRIVER
  if (S_ISBLK(sb.st_mode))
    {
      ret = lib_blksistream_open(&blkstream, path);
      if (ret < 0)
        {
          return ret;
        }

      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&blkstream,
                                 path, nslot);
      lib_blksistream_close(&blkstream);
      return ret;
    }
#endif

  if (S_ISREG(sb.st_mode) || S_ISCHR(sb.st_mode))
    {
      int fd = open(path, O_RDONLY | O_CLOEXEC);

      if (fd < 0)
        {
          return fd;
        }

      lib_rawsistream(&rawstream, fd);
      ret = coredump_scan_stream((FAR struct lib_sistream_s *)&rawstream,
                                 path, nslot);
      close(fd);
      return ret;
    }

  return -ENOTSUP;
}

/****************************************************************************
 * Name: coredump_ctl_open
 *
 * Description:
 *   Open /proc/coredump/ctl.
 *
 ****************************************************************************/

static int coredump_ctl_open(FAR struct file *filep,
                             FAR const char *relpath,
                             int oflags, mode_t mode)
{
  FAR struct coredump_ctl_file_s *file;

  file = kmm_malloc(sizeof(*file));
  if (file == NULL)
    {
      return -ENOMEM;
    }

  filep->f_priv = file;
  return OK;
}

/****************************************************************************
 * Name: coredump_ctl_close
 *
 * Description:
 *   Close /proc/coredump/ctl.
 *
 ****************************************************************************/

static int coredump_ctl_close(FAR struct file *filep)
{
  kmm_free(filep->f_priv);
  return OK;
}

/****************************************************************************
 * Name: coredump_ctl_read
 *
 * Description:
 *   Report whether crash dumps are enabled and which level is selected.
 *
 ****************************************************************************/

static ssize_t coredump_ctl_read(FAR struct file *filep,
                                 FAR char *buffer, size_t buflen)
{
  char line[256];
  size_t linesize;
  off_t offset = filep->f_pos;
  ssize_t ret;

  linesize = snprintf(line, sizeof(line),
                      "enable: %s\n"
                      "level : %s\n"
                      "usage : echo on|off > /proc/coredump/ctl\n"
                      "        echo level <current|threads|full> > "
                      "/proc/coredump/ctl\n"
                      "        echo <path> <nslot> > /proc/coredump/ctl\n",
                      g_coredump_enabled ? "on" : "off",
                      g_coredump_levelname[g_coredump_level]);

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
 *   Accepts:
 *     "on" / "off"     - enable / disable the crash dumps,
 *     "level <name>"   - select the content level, one of "current",
 *                        "threads" or "full", or
 *     "<path> <nslot>" - scan the device at <path> and expose every
 *                        core dump it holds in /proc/coredump.
 *
 ****************************************************************************/

static ssize_t coredump_ctl_write(FAR struct file *filep,
                                  FAR const char *buffer, size_t buflen)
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
      g_coredump_enabled = true;
      return buflen;
    }

  if (strcmp(cmd, "off") == 0 || strcmp(cmd, "0") == 0)
    {
      g_coredump_enabled = false;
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
              g_coredump_level = i;
              return buflen;
            }
        }

      return -EINVAL;
    }

  nslot = strtoul(arg, NULL, 0);

  ret = coredump_scan_path(cmd, nslot);
  return ret < 0 ? ret : buflen;
}

/****************************************************************************
 * Name: coredump_boot_scan
 *
 * Description:
 *   Scan the configured coredump device for dumps left by earlier
 *   crashes and expose them through /proc/coredump.
 *
 ****************************************************************************/

static int coredump_boot_scan(void)
{
  struct lib_blksistream_s blkstream;
  struct lib_rawsistream_s rawstream;
  int ret;

  /* The block device variant opens the device through the block driver,
   * the memory device through the file layer.
   */

#ifdef CONFIG_BOARD_COREDUMP_BLKDEV
  ret = lib_blksistream_open(&blkstream, CONFIG_BOARD_COREDUMP_DEVPATH);
  if (ret < 0)
    {
      return ret;
    }

  ret = coredump_scan_stream((FAR struct lib_sistream_s *)&blkstream,
                             CONFIG_BOARD_COREDUMP_DEVPATH,
                             CONFIG_BOARD_COREDUMP_NSLOTS);
  lib_blksistream_close(&blkstream);
  return ret;
#else
  {
    int fd = open(CONFIG_BOARD_COREDUMP_DEVPATH, O_RDONLY | O_CLOEXEC);

    if (fd < 0)
      {
        return fd;
      }

    lib_rawsistream(&rawstream, fd);
    ret = coredump_scan_stream((FAR struct lib_sistream_s *)&rawstream,
                               CONFIG_BOARD_COREDUMP_DEVPATH, 1);
    close(fd);
    return ret;
  }
#endif
}
#endif /* CONFIG_BOARD_COREDUMP_PROCFS */

int coredump_initialize(void)
{
  int ret = 0;

  ret = coredump_initialize_memory_region();
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_BOARD_COREDUMP_BLKDEV
  ret = lib_blkoutstream_open(&g_devstream,
                              CONFIG_BOARD_COREDUMP_DEVPATH);
#elif defined(CONFIG_BOARD_COREDUMP_MTDDEV)
  ret = lib_mtdoutstream_open(&g_devstream,
                              CONFIG_BOARD_COREDUMP_DEVPATH);
#elif defined(CONFIG_BOARD_COREDUMP_MEMDEV)
  ret = lib_fileinstream_open(&g_devinstream,
                              CONFIG_BOARD_COREDUMP_DEVPATH,
                              O_RDONLY, 0666);
  if (ret < 0)
    {
      _alert("%s Coredump instream could not be opened:%d\n",
             CONFIG_BOARD_COREDUMP_DEVPATH, ret);
      return ret;
    }

  ret = lib_fileoutstream_open(&g_devstream,
                               CONFIG_BOARD_COREDUMP_DEVPATH,
                               O_WRONLY, 0666);
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
  ret = lib_netpolloutstream_init(&g_netpollstream,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_INTF,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_PORT,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_IPADDR,
                                  CONFIG_BOARD_COREDUMP_NETPOLL_MAC);
  if (ret < 0)
    {
      _alert("%s Coredump netpoll init failed:%d\n",
             CONFIG_BOARD_COREDUMP_NETPOLL_INTF, ret);
    }
#endif

#ifdef CONFIG_BOARD_COREDUMP_DEV
  if (ret < 0)
    {
# ifdef CONFIG_BOARD_COREDUMP_MEMDEV
      lib_fileinstream_close(&g_devinstream);
# endif
      _alert("%s Coredump device init failed:%d\n",
             CONFIG_BOARD_COREDUMP_DEVPATH, ret);
    }

  g_stream_initialized = true;
#endif

#ifdef CONFIG_BOARD_COREDUMP_PROCFS
  if (ret >= 0)
    {
      procfs_register(&g_coredump_ctl_entry);
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: coredump_dump
 *
 * Description:
 *   Do coredump of the task specified by pid.
 *
 * Input Parameters:
 *   pid - The task/thread ID of the thread to dump
 *
 ****************************************************************************/

void coredump_dump(pid_t pid)
{
  /* Disable KASAN to avoid false positive */

  kasan_stop();

  if (!g_stream_initialized)
    {
      _alert("Coredump device is not initialized.\n");
      return;
    }

  if (!g_coredump_enabled)
    {
      _alert("Coredump is disabled.\n");
      return;
    }

  /* The level decides the scope too: only CURRENT keeps the given task,
   * every other level widens the dump to all of them, as _assert() used
   * to choose between two dump calls before.
   */

  if (g_coredump_level != COREDUMP_LEVEL_CURRENT)
    {
      pid = INVALID_PROCESS_ID;
    }

#ifdef CONFIG_BOARD_COREDUMP_PRINT_REGIONS
  coredump_print_memory_regions(g_regions);
#endif

#ifdef CONFIG_BOARD_COREDUMP_SYSLOG
  coredump_dump_syslog(pid, g_coredump_level);
#elif defined(CONFIG_BOARD_COREDUMP_DEV)
  coredump_dump_dev(pid, g_coredump_level);
#elif defined(CONFIG_BOARD_COREDUMP_NETPOLL)
  coredump_dump_netpoll(pid, g_coredump_level);
#endif
}

/****************************************************************************
 * Name: coredump
 *
 * Description:
 *   This function for generating core dump stream, at a given level.
 *
 ****************************************************************************/

int coredump(FAR const struct memory_region_s *regions,
             FAR struct lib_outstream_s *stream,
             pid_t pid, uint32_t level)
{
  struct elf_dumpinfo_s cinfo;
  irqstate_t flags;
  int memsegs = 0;
  int stksegs;
  int i;

  cinfo.regions = regions;
  cinfo.stream  = stream;
  cinfo.pid     = pid;
  cinfo.tcb     = NULL;
  cinfo.level   = level;

  flags = enter_critical_section();

  if (cinfo.pid != INVALID_PROCESS_ID)
    {
      cinfo.tcb = nxsched_get_tcb(cinfo.pid);
      if (cinfo.tcb == NULL)
        {
          leave_critical_section(flags);
          return -EINVAL;
        }

      stksegs = 1;
    }
  else if (cinfo.level == COREDUMP_LEVEL_CURRENT)
    {
      /* The notes and stacks of the other tasks are skipped at this
       * level.
       */

      stksegs = 1;
    }
  else
    {
      stksegs = elf_get_ntcb();
    }

  /* Check the memory region */

  if (cinfo.regions != NULL)
    {
      for (i = 0; cinfo.regions[i].start < cinfo.regions[i].end; i++)
        {
          if (COREDUMP_KEEP_REGION(&cinfo.regions[i], cinfo.level))
            {
              memsegs++;
            }
        }
    }

  /* Fill notes section, with additional one for program header,
   * and one for the core file info defined by NuttX.
   */

  elf_emit_hdr(&cinfo, stksegs + memsegs + 1 + 1);

  /* Fill all the program information about the process for the
   * notes.  This also sets up the file header.
   */

  elf_emit_phdr(&cinfo, stksegs, memsegs);

  /* Fill note information */

  elf_emit_note(&cinfo);

  /* Align to page */

  elf_emit_align(&cinfo);

  /* Dump stack */

  elf_emit_stack(&cinfo);

  /* Dump memory segments */

  if (memsegs > 0)
    {
      elf_emit_memory(&cinfo, memsegs);
    }

  /* Emit core info note */

  elf_emit_info_note(&cinfo);

  /* Flush the dump */

  elf_flush(&cinfo);

  nxsched_put_tcb(cinfo.tcb);
  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: coredump_get_info
 *
 * Description:
 *   Read a stored coredump's metadata (size/time/uname) from the info
 *   note.  base points at the payload, right after the plaintext head.
 *
 * Input Parameters:
 *   stream     - The stream to read from.
 *   base       - Offset of the payload inside the stream.
 *   info       - Location to return the metadata in.
 *   compressed - Location to report whether the payload is compressed.
 *
 * Returned Value:
 *   Zero on success, negative errno on failure.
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

  lib_stream_seek(stream, base, SEEK_SET);
  ret = lib_stream_gets(stream, magic, sizeof(magic));
  if (ret != sizeof(magic))
    {
      return ret < 0 ? ret : -EIO;
    }

  lib_stream_seek(stream, base, SEEK_SET);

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

  ret = lib_stream_gets(stream, &ehdr, sizeof(ehdr));
  if (ret != sizeof(ehdr))
    {
      return ret < 0 ? ret : -EIO;
    }

  if (memcmp(ehdr.e_ident, ELFMAG, EI_MAGIC_SIZE) != 0)
    {
      return -EINVAL;
    }

  /* The last program header contains the info note. */

  ret = lib_stream_seek(stream, base + ehdr.e_phoff +
                        ehdr.e_phentsize * (ehdr.e_phnum - 1),
                        SEEK_SET);
  if (ret < 0)
    {
      return ret;
    }

  ret = lib_stream_gets(stream, &phdr, sizeof(phdr));
  if (ret != sizeof(phdr))
    {
      return ret < 0 ? ret : -EIO;
    }

  ret = lib_stream_seek(stream, base + phdr.p_offset, SEEK_SET);
  if (ret < 0)
    {
      return ret;
    }

  ret = lib_stream_gets(stream, &nhdr, sizeof(nhdr));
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

  ret = lib_stream_gets(stream, name, nhdr.n_namesz);
  if (ret != nhdr.n_namesz)
    {
      return ret < 0 ? ret : -EIO;
    }

  if (strncmp(name, "NuttX", 6) != 0)
    {
      return -EINVAL;
    }

  ret = lib_stream_gets(stream, info, sizeof(*info));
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

