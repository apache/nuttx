/****************************************************************************
 * libs/libc/machine/risc-v/arch_elf.c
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

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <assert.h>

#include <nuttx/elf.h>
#include <nuttx/lib/lib.h>
#include <arch/barriers.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define OPCODE_AUIPC    0x17
#define OPCODE_LUI      0x37

#define RVI_OPCODE_MASK 0x7F

#define RVI_INSN_NOP    0x00000013  /* addi x0, x0, 0 */

/* Number of entries a table of the arch_data block starts with */

#define PCREL_TABLE_INIT 16

/* ELF32 and ELF64 definitions */

#ifdef CONFIG_ARCH_64BIT
#  define ARCH_ELF_TYP_STR "64"
#else /* !CONFIG_ARCH_64BIT */
#  define ARCH_ELF_TYP_STR "32"
#endif /* CONFIG_ARCH_64BIT */

/****************************************************************************
 * Private Data Types
 ****************************************************************************/

struct rname_code_s
{
  const char *name;
  int type;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct rname_code_s _rname_table[] =
{
  {"RELAX", R_RISCV_RELAX},
  {"RISCV_32", R_RISCV_32},
  {"RISCV_64", R_RISCV_64},
  {"PCREL_LO12_I", R_RISCV_PCREL_LO12_I},
  {"PCREL_LO12_S", R_RISCV_PCREL_LO12_S},
  {"PCREL_HI20", R_RISCV_PCREL_HI20},
  {"HI20", R_RISCV_HI20},
  {"LO12_I", R_RISCV_LO12_I},
  {"LO12_S", R_RISCV_LO12_S},
  {"CALL", R_RISCV_CALL},
  {"CALL_PLT", R_RISCV_CALL_PLT},
  {"BRANCH", R_RISCV_BRANCH},
  {"JAL", R_RISCV_JAL},
  {"RVC_JUMP", R_RISCV_RVC_JUMP},
  {"RVC_BRANCH", R_RISCV_RVC_BRANCH},
  {"32_PCREL", R_RISCV_32_PCREL},
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static const char *_get_rname(int type)
{
  int i = 0;

  for (i = 0; i < sizeof(_rname_table) / sizeof(struct rname_code_s); i++)
    {
      if (_rname_table[i].type == type)
        {
          return _rname_table[i].name;
        }
    }

  /* Not found in the table */

  return "?????";
}

/****************************************************************************
 * Name: _get_val, set_val, _add_val
 *
 * Description:
 *   These functions are used when relocating an instruction because we can
 *   not assume the instruction is word-aligned.
 *
 ****************************************************************************/

static uint32_t _get_val(uint16_t *addr)
{
  uint32_t ret;

  ret = *addr | (*(addr + 1)) << 16;
  return ret;
}

static void _set_val(uint16_t *addr, uint32_t val)
{
  *addr       = (val & 0xffff);
  *(addr + 1) = (val >> 16);

  /* NOTE: Ensure relocation before execution */

  UP_ISB();
}

static void _add_val(uint16_t *addr, uint32_t val)
{
  uint32_t cur = _get_val(addr);

  _set_val(addr, cur + val);
}

/****************************************************************************
 * Name: _load16, _store16, _load32, _store32, _load64, _store64
 *
 * Description:
 *   These functions access the 16-bit, 32-bit and 64-bit data fields
 *   written by the ADD, SUB, SET and PCREL data relocations.  Such a field
 *   can start at any byte offset (for example the operand of
 *   DW_CFA_advance_loc2 and DW_CFA_advance_loc4 in .eh_frame), so it is
 *   accessed a byte at a time instead of through a possibly misaligned
 *   uint16_t, uint32_t or uint64_t pointer.  The fields are little endian.
 *
 ****************************************************************************/

static uint16_t _load16(const uint8_t *addr)
{
  return (uint16_t)(addr[0] | (addr[1] << 8));
}

static void _store16(uint8_t *addr, uint16_t val)
{
  addr[0] = val & 0xff;
  addr[1] = (val >> 8) & 0xff;
}

static uint32_t _load32(const uint8_t *addr)
{
  return (uint32_t)addr[0] | ((uint32_t)addr[1] << 8) |
         ((uint32_t)addr[2] << 16) | ((uint32_t)addr[3] << 24);
}

static void _store32(uint8_t *addr, uint32_t val)
{
  _store16(addr, val & 0xffff);
  _store16(addr + 2, val >> 16);
}

static uint64_t _load64(const uint8_t *addr)
{
  return (uint64_t)_load32(addr) | ((uint64_t)_load32(addr + 4) << 32);
}

static void _store64(uint8_t *addr, uint64_t val)
{
  _store32(addr, (uint32_t)val);
  _store32(addr + 4, (uint32_t)(val >> 32));
}

/****************************************************************************
 * Name: _calc_imm
 *
 * Description:
 *   Given offset and obtain imm_hi (20bit) and imm_lo (12bit)
 *
 * Input Parameters:
 *   offset - signed 32bit
 *   imm_hi - signed 20bit
 *   imm_lo - signed 12bit
 *
 * Returned Value:
 *   none
 *
 ****************************************************************************/

static void _calc_imm(long offset, long *imm_hi, long *imm_lo)
{
  long lo;
  long hi = offset / 4096;
  long r  = offset % 4096;

  if (2047 < r)
    {
      hi++;
    }
  else if (r < -2048)
    {
      hi--;
    }

  lo = offset - (hi * 4096);

  binfo("offset=%ld: hi=%ld lo=%ld\n",
        offset, hi, lo);

  ASSERT(-2048 <= lo && lo <= 2047);

  *imm_lo = lo;
  *imm_hi = hi;
}

/****************************************************************************
 * Name: _grow
 *
 * Description:
 *   Make room for one more entry in a table of the arch_data block.  A
 *   table starts with PCREL_TABLE_INIT entries and then doubles.
 *
 * Input Parameters:
 *   table - The table pointer.
 *   used  - Entries in use.
 *   max   - Entries allocated; updated when the table grows.
 *   size  - Size of an entry.
 *
 * Returned Value:
 *   The table, moved if it had to grow; NULL if it cannot grow (the table
 *   passed in is then still valid and unchanged).
 *
 ****************************************************************************/

static FAR void *_grow(FAR void *table, size_t used, FAR size_t *max,
                       size_t size)
{
  FAR void *tmp;
  size_t newmax;

  if (used < *max)
    {
      return table;
    }

  newmax = *max == 0 ? PCREL_TABLE_INIT : *max * 2;
  if (newmax < *max || newmax > SIZE_MAX / size)
    {
      berr("ERROR: Too many PCREL entries: %zu\n", newmax);
      return NULL;
    }

  tmp = lib_realloc(table, newmax * size);
  if (tmp == NULL)
    {
      berr("ERROR: No memory for %zu PCREL entries\n", newmax);
      return NULL;
    }

  *max = newmax;
  return tmp;
}

/****************************************************************************
 * Name: _search_hi20
 *
 * Description:
 *   Find the first entry of the PCREL_HI20 table whose address is not below
 *   the given one.
 *
 ****************************************************************************/

static size_t _search_hi20(arch_elfdata_t *data, uintptr_t hi20_addr)
{
  size_t lo = 0;
  size_t hi = data->nhi20;

  while (lo < hi)
    {
      size_t mid = lo + (hi - lo) / 2;

      if (data->hi20[mid].hi20_addr < hi20_addr)
        {
          lo = mid + 1;
        }
      else
        {
          hi = mid;
        }
    }

  return lo;
}

/****************************************************************************
 * Name: _add_hi20
 *
 * Description:
 *   Add PCREL_HI20 relocation offset to the LUT. When a PCREL_LO12_I/_S is
 *   encountered, the corresponding PCREL_HI20 value can be found from it.
 *   The entry stays until the end of the relocation section, because any
 *   number of PCREL_LO12_I/_S may name the same PCREL_HI20.
 *
 * Input Parameters:
 *   arch_data   - Where the PCREL_HI20 relocations are listed.
 *   hi20_addr   - The address of the AUIPC the PCREL_HI20 relocates.
 *   hi20_offset - The corresponding offset value.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENOMEM if the LUT cannot grow.
 *
 ****************************************************************************/

static int _add_hi20(void *arch_data, uintptr_t hi20_addr,
                     long hi20_offset)
{
  arch_elfdata_t *data = (arch_elfdata_t *)arch_data;
  struct riscv_hi20_s *tmp;
  size_t pos;

  /* The table is sorted by address, and the relocations of a section come
   * mostly in address order, so this is usually an append.
   */

  pos = data->nhi20;
  if (pos != 0 && data->hi20[pos - 1].hi20_addr >= hi20_addr)
    {
      pos = _search_hi20(data, hi20_addr);
      if (pos < data->nhi20 && data->hi20[pos].hi20_addr == hi20_addr)
        {
          data->hi20[pos].hi20_offset = hi20_offset;
          return OK;
        }
    }

  tmp = _grow(data->hi20, data->nhi20, &data->maxhi20,
              sizeof(struct riscv_hi20_s));
  if (tmp == NULL)
    {
      return -ENOMEM;
    }

  data->hi20 = tmp;

  memmove(&data->hi20[pos + 1], &data->hi20[pos],
          (data->nhi20 - pos) * sizeof(struct riscv_hi20_s));
  data->hi20[pos].hi20_addr   = hi20_addr;
  data->hi20[pos].hi20_offset = hi20_offset;
  data->nhi20++;
  return OK;
}

/****************************************************************************
 * Name: _find_hi20
 *
 * Description:
 *   Find PCREL_HI20 relocation offset from the LUT. When a PCREL_LO12_I/_S
 *   is encountered, the corresponding PCREL_HI20 value is needed to do the
 *   relocation.
 *
 * Input Parameters:
 *   arch_data   - Where the PCREL_HI20 relocations are listed.
 *   hi20_addr   - The address of the AUIPC.
 *   hi20_offset - Where to return the corresponding offset value.
 *
 * Returned Value:
 *   true if the PCREL_HI20 was relocated already; false otherwise.
 *
 ****************************************************************************/

static bool _find_hi20(void *arch_data, uintptr_t hi20_addr,
                       long *hi20_offset)
{
  arch_elfdata_t *data = (arch_elfdata_t *)arch_data;
  size_t pos = _search_hi20(data, hi20_addr);

  if (pos < data->nhi20 && data->hi20[pos].hi20_addr == hi20_addr)
    {
      *hi20_offset = data->hi20[pos].hi20_offset;
      return true;
    }

  return false;
}

/****************************************************************************
 * Name: _apply_lo12
 *
 * Description:
 *   Relocate a PCREL_LO12_I/_S instruction, given the offset its
 *   PCREL_HI20 was relocated with.
 *
 ****************************************************************************/

static void _apply_lo12(uintptr_t addr, bool store, long offset)
{
  uint32_t val;
  long imm_hi;
  long imm_lo;

  _calc_imm(offset, &imm_hi, &imm_lo);

  if (store)
    {
      /* Adjust imm for SW : S-type */

      val = ((uint32_t)((int32_t)imm_lo >> 5) << 25) +
            ((uint32_t)((int32_t)imm_lo & 0x1f) << 7);

      binfo("imm_lo=%ld (%lx), val=%" PRIx32 "\n", imm_lo, imm_lo, val);
    }
  else
    {
      /* Adjust imm for MV(ADDI) / JR (JALR) : I-type */

      val = (uint32_t)imm_lo << 20;
    }

  _add_val((uint16_t *)addr, val);
}

/****************************************************************************
 * Name: _reloc_lo12
 *
 * Description:
 *   Relocate a PCREL_LO12_I/_S, now if its PCREL_HI20 was relocated
 *   already, or at the end of the relocation section if not.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENOMEM if the relocation cannot be deferred.
 *
 ****************************************************************************/

static int _reloc_lo12(void *arch_data, uintptr_t addr, uintptr_t hi20_addr,
                       bool store)
{
  arch_elfdata_t *data = (arch_elfdata_t *)arch_data;
  struct riscv_lo12_s *tmp;
  long offset;

  if (_find_hi20(arch_data, hi20_addr, &offset))
    {
      _apply_lo12(addr, store, offset);
      return OK;
    }

  tmp = _grow(data->lo12, data->nlo12, &data->maxlo12,
              sizeof(struct riscv_lo12_s));
  if (tmp == NULL)
    {
      return -ENOMEM;
    }

  data->lo12 = tmp;

  data->lo12[data->nlo12].lo12_addr  = addr;
  data->lo12[data->nlo12].lo12_hi20  = hi20_addr;
  data->lo12[data->nlo12].lo12_store = store;
  data->nlo12++;
  return OK;
}

/****************************************************************************
 * Name: _valid_hi20_imm
 *
 * Description:
 *   Check that any XX_HI20 relocation has a valid upper 20-bit immediate.
 *   Note that this test is not necessary for RV32 targets, the problem is
 *   related to RV64 sign extension.
 *
 * Input Parameters:
 *   imm_hi - The upper immediate value.
 *
 * Returned Value:
 *   true if imm_hi is valid; false otherwise
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_64BIT
static inline bool _valid_hi20_imm(long imm_hi)
{
  /* 32-bit sign extend imm_hi and compare with the original value */

  long hi   = imm_hi & ((1 << 20) - 1);        /* 32-bit signed value */
  long sign = -((imm_hi >> 19) & 1);           /* 32-bit sign value */

  hi        = ((hi << 12) | sign << 32) >> 12; /* 32-bit sign extend */

  /* If the values do not match, the immediate is invalid */

  return imm_hi == hi;
}
#else
#  define _valid_hi20_imm(imm_hi) 1
#endif

/* A ULEB128 value carries 7 bits per byte, so the longest encoding of an
 * XLEN-bit value is 5 bytes on RV32 and 10 bytes on RV64.
 */

#define ULEB128_XLEN    ((int)(8 * sizeof(uintptr_t)))
#define ULEB128_MAXLEN  ((ULEB128_XLEN + 6) / 7)

/****************************************************************************
 * Name: _uleb128_len
 *
 * Description:
 *   Return the number of bytes of the ULEB128 value stored at addr.  The
 *   assembler reserves the final width when it emits the SET_ULEB128 and
 *   SUB_ULEB128 relocations, so the field is rewritten in place.  At most
 *   ULEB128_MAXLEN bytes are examined, so a field that is never terminated
 *   is rejected after that many bytes instead of being scanned without a
 *   limit.  The bound is on the length of the scan, not on the section: a
 *   field that starts less than ULEB128_MAXLEN bytes before the end of the
 *   section is read up to ULEB128_MAXLEN - 1 bytes past it.
 *
 * Input Parameters:
 *   addr - The address of the first byte of the ULEB128 field.
 *
 * Returned Value:
 *   The length of the field in bytes (1 to ULEB128_MAXLEN) on success;
 *   -EINVAL if the field is still continued after ULEB128_MAXLEN bytes.
 *
 ****************************************************************************/

static int _uleb128_len(const uint8_t *addr)
{
  int len;

  for (len = 1; len <= ULEB128_MAXLEN; len++)
    {
      if ((addr[len - 1] & 0x80) == 0)
        {
          return len;
        }
    }

  return -EINVAL;
}

/****************************************************************************
 * Name: _uleb128_get
 *
 * Description:
 *   Decode the len byte ULEB128 field at addr.
 *
 * Input Parameters:
 *   addr - The address of the first byte of the field.
 *   len  - The length of the field, from _uleb128_len().
 *   val  - The location to receive the decoded value.
 *
 * Returned Value:
 *   OK on success; -EINVAL if the value does not fit in XLEN bits.
 *
 ****************************************************************************/

static int _uleb128_get(const uint8_t *addr, int len, uintptr_t *val)
{
  uintptr_t result = 0;
  int i;

  for (i = 0; i < len; i++)
    {
      uintptr_t bits = addr[i] & 0x7f;
      int shift = 7 * i;

      if (shift >= ULEB128_XLEN)
        {
          if (bits != 0)
            {
              return -EINVAL;
            }

          continue;
        }

      if (ULEB128_XLEN - shift < 7 && (bits >> (ULEB128_XLEN - shift)) != 0)
        {
          return -EINVAL;
        }

      result |= bits << shift;
    }

  *val = result;
  return OK;
}

/****************************************************************************
 * Name: _uleb128_set
 *
 * Description:
 *   Encode val into the len byte ULEB128 field at addr, keeping the field
 *   width (padding with continuation bytes) as the assembler reserved it.
 *   A value wider than the field is truncated to the field's 7 * len bits.
 *   SET_ULEB128 stores the address of the later symbol, which is larger
 *   than the field, and SUB_ULEB128 then subtracts the earlier one, so the
 *   pair is only correct modulo the field width, as in GNU ld.
 *
 * Input Parameters:
 *   addr - The address of the first byte of the field.
 *   len  - The length of the field, from _uleb128_len().
 *   val  - The value to store.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

static void _uleb128_set(uint8_t *addr, int len, uintptr_t val)
{
  int i;

  for (i = 0; i < len; i++)
    {
      int shift = 7 * i;

      addr[i] = (shift < ULEB128_XLEN ? (val >> shift) & 0x7f : 0) |
                (i < len - 1 ? 0x80 : 0);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_checkarch
 *
 * Description:
 *   Given the ELF header in 'hdr', verify that the ELF file is appropriate
 *   for the current, configured architecture.  Every architecture that uses
 *   the ELF loader must provide this function.
 *
 * Input Parameters:
 *   hdr - The ELF header read from the ELF file.
 *
 * Returned Value:
 *   True if the architecture supports this ELF file.
 *
 ****************************************************************************/

bool up_checkarch(const Elf_Ehdr *ehdr)
{
  /* Make sure it's an RISCV executable */

  if (ehdr->e_machine != EM_RISCV)
    {
      berr("ERROR: Not for RISCV: e_machine=%04x\n", ehdr->e_machine);
      return false;
    }

  /* Make sure that current objects are supported */

  if (ehdr->e_ident[EI_CLASS] != ELF_CLASS)
    {
      berr("ERROR: Need " ARCH_ELF_TYP_STR "-bit "
           "objects: e_ident[EI_CLASS]=%02x\n",
           ehdr->e_ident[EI_CLASS]);
      return false;
    }

  /* Verify endian-ness */

#ifdef CONFIG_ENDIAN_BIG
  if (ehdr->e_ident[EI_DATA] != ELFDATA2MSB)
#else
  if (ehdr->e_ident[EI_DATA] != ELFDATA2LSB)
#endif
    {
      berr("ERROR: Wrong endian-ness: e_ident[EI_DATA]=%02x\n",
           ehdr->e_ident[EI_DATA]);
      return false;
    }

  /* Make sure the entry point address is properly aligned */

  if ((ehdr->e_entry & 1) != 0)
    {
      berr("ERROR: Entry point is not properly aligned: %" PRIxPTR "\n",
           (uintptr_t)ehdr->e_entry);
    }

  /* TODO:  Check ABI here. */

  return true;
}

/****************************************************************************
 * Name: up_relocate and up_relocateadd
 *
 * Description:
 *   Perform an architecture-specific ELF relocation.  Every architecture
 *   that uses the ELF loader must provide this function.
 *
 * Input Parameters:
 *   rel - The relocation type
 *   sym - The ELF symbol structure containing the fully resolved value.
 *         There are a few relocation types for a few architectures that do
 *         not require symbol information.  For those, this value will be
 *         NULL.  Implementations of these functions must be able to handle
 *         that case.
 *   addr - The address that requires the relocation.
 *
 * Returned Value:
 *   Zero (OK) if the relocation was successful.  Otherwise, a negated errno
 *   value indicating the cause of the relocation failure.
 *
 ****************************************************************************/

int up_relocate(const Elf_Rel *rel, const Elf_Sym *sym, uintptr_t addr,
                void *arch_data)
{
  berr("Not implemented\n");
  return -ENOSYS;
}

int up_relocateadd(const Elf_Rela *rel, const Elf_Sym *sym,
                   uintptr_t addr, void *arch_data)
{
  long offset;
  unsigned int relotype;

  /* All relocations depend upon having valid symbol information */

  relotype = ELF_R_TYPE(rel->r_info);

  if (relotype == R_RISCV_RELAX)
    {
      /* NOTE: RELAX has no symbol, so just return */

      binfo("%s at %08" PRIxPTR " [%08" PRIx32 "]\n",
            _get_rname(relotype),
            addr, _get_val((uint16_t *)addr));

      return OK;
    }

  if (relotype == R_RISCV_ALIGN)
    {
      /* R_RISCV_ALIGN marks the padding of a .balign or .p2align in an
       * object that was assembled with linker relaxation (-mrelax).
       * Relaxation can change the address of everything before the
       * directive, so the assembler cannot know the final alignment and
       * emits the worst-case padding, the alignment minus the size of the
       * smallest instruction, as NOPs.  The linker then deletes the excess
       * NOPs so that the next instruction lands on the requested
       * boundary (psABI, R_RISCV_ALIGN).  This loader does not relax and
       * deletes nothing, so the code after the padding stays where the
       * assembler put it, which is in general not aligned.  Fail the load
       * instead.  Programs must be built with -mno-relax.
       */

      berr("ERROR: R_RISCV_ALIGN at %08" PRIxPTR ": object was assembled "
           "with linker relaxation, rebuild with -mno-relax\n", addr);

      return -EINVAL;
    }

  if (sym == NULL && relotype != R_RISCV_NONE)
    {
      return -EINVAL;
    }

  /* Do relocation based on relocation type */

  switch (relotype)
    {
      case R_RISCV_32:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _load32((const uint8_t *)addr),
                sym, (uintptr_t)sym->st_value);

          _store32((uint8_t *)addr,
                   (uint32_t)(sym->st_value + rel->r_addend));
        }
        break;

      case R_RISCV_64:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _load32((const uint8_t *)addr),
                sym, (uintptr_t)sym->st_value);

          _store64((uint8_t *)addr,
                   (uint64_t)(sym->st_value + rel->r_addend));
        }
        break;

      case R_RISCV_PCREL_LO12_I:
      case R_RISCV_PCREL_LO12_S:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          return _reloc_lo12(arch_data, addr, sym->st_value,
                             relotype == R_RISCV_PCREL_LO12_S);
        }
        break;

      case R_RISCV_PCREL_HI20:
        {
          uint32_t insn;
          long imm_hi;
          long imm_lo;

          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;

          insn = _get_val((uint16_t *)addr);
          ASSERT(OPCODE_AUIPC == (insn & RVI_OPCODE_MASK));

          _calc_imm(offset, &imm_hi, &imm_lo);

          if (!_valid_hi20_imm(imm_hi))
            {
              berr("ERROR: %s at %08" PRIxPTR " bad:%08" PRIxPTR "\n",
                   _get_rname(relotype), addr, (uintptr_t)imm_hi << 12);

              return -EINVAL;
            }

          /* Adjust auipc (add upper immediate to pc) : 20bit */

          _add_val((uint16_t *)addr, imm_hi << 12);

          /* Add the hi20 value to the cache */

          return _add_hi20(arch_data, addr, offset);
        }
        break;

      case R_RISCV_CALL:
      case R_RISCV_CALL_PLT:
        {
          long imm_hi;
          long imm_lo;

          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* An undefined weak symbol has the value 0, which is out of the
           * AUIPC range of a program at a high address.  The program does
           * not call it, so make the AUIPC and JALR pair two NOPs.
           */

          if (sym->st_shndx == SHN_UNDEF && sym->st_value == 0 &&
              ELF_ST_BIND(sym->st_info) == STB_WEAK)
            {
              _set_val((uint16_t *)addr, RVI_INSN_NOP);
              _set_val((uint16_t *)(addr + 4), RVI_INSN_NOP);
              break;
            }

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;

          _calc_imm(offset, &imm_hi, &imm_lo);

          if (!_valid_hi20_imm(imm_hi))
            {
              berr("ERROR: %s at %08" PRIxPTR " bad:%08" PRIxPTR "\n",
                   _get_rname(relotype), addr, (uintptr_t)imm_hi << 12);

              return -EINVAL;
            }

          /* Adjust auipc (add upper immediate to pc) : 20bit */

          _add_val((uint16_t *)addr, imm_hi << 12);

          /* Adjust imm for CALL (JALR) : I-type */

          _add_val((uint16_t *)(addr + 4), (int32_t)imm_lo << 20);
        }
        break;

      case R_RISCV_BRANCH:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* P.23 Conditinal Branches : B type (imm=12bit) */

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;
          uint32_t val = _get_val((uint16_t *)addr) & 0xfe000f80;

          /* NOTE: we assume that a compiler adds an immediate value */

          ASSERT(offset && val);

          binfo("offset for Bx=%ld (0x%lx) (val=0x%08" PRIx32 ") "
                "already set!\n",
                offset, offset, val);
        }
        break;

      case R_RISCV_JAL:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* P.21 Unconditional Jumps : UJ type (imm=20bit) */

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;
          uint32_t val = _get_val((uint16_t *)addr) & 0xfffff000;

          ASSERT(offset && val);

          /* NOTE: we assume that a compiler adds an immediate value */

          binfo("offset for JAL=%ld (0x%lx) (val=0x%08" PRIx32 ") "
                "already set!\n",
                offset, offset, val);
        }
        break;

      case R_RISCV_HI20:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* P.19 LUI */

          offset = (long)sym->st_value + (long)rel->r_addend;
          uint32_t insn = _get_val((uint16_t *)addr);

          ASSERT(OPCODE_LUI == (insn & RVI_OPCODE_MASK));

          long imm_hi;
          long imm_lo;

          _calc_imm(offset, &imm_hi, &imm_lo);

          if (!_valid_hi20_imm(imm_hi))
            {
              berr("ERROR: %s at %08" PRIxPTR " bad:%08" PRIxPTR "\n",
                   _get_rname(relotype), addr, (uintptr_t)imm_hi << 12);

              return -EINVAL;
            }

          insn = (insn & 0x00000fff) | (imm_hi << 12);

          _set_val((uint16_t *)addr, insn);
        }
        break;

      case R_RISCV_LO12_I:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* ADDI, FLW, LD, ... : I-type */

          offset = (long)sym->st_value + (long)rel->r_addend;
          uint32_t insn = _get_val((uint16_t *)addr);

          long imm_hi;
          long imm_lo;

          _calc_imm(offset, &imm_hi, &imm_lo);
          insn = (insn & 0x000fffff) | (imm_lo << 20);

          _set_val((uint16_t *)addr, insn);
        }
        break;

      case R_RISCV_LO12_S:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* SW : S-type.
           * not merge with R_RISCV_HI20 since the compiler
           * may not generates these two instructions continuously.
           */

          offset = (long)sym->st_value + (long)rel->r_addend;

          long imm_hi;
          long imm_lo;

          _calc_imm(offset, &imm_hi, &imm_lo);

          uint32_t val =
              (((int32_t)imm_lo >> 5) << 25) +
              (((int32_t)imm_lo & 0x1f) << 7);

          binfo("imm_lo=%ld (%lx), val=%" PRIx32 "\n", imm_lo, imm_lo, val);

          _set_val((uint16_t *)addr,
                   (_get_val((uint16_t *)addr) & 0x01fff07f) | val);
        }
        break;

      case R_RISCV_RVC_JUMP:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* P.111 Table 16.6 : Instruction listings for RVC */

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;
          ASSERT(-2048 <= offset && offset <= 2047);

          uint16_t val = (*(uint16_t *)addr) & 0x1ffc;

          binfo("offset for C.J=%ld (0x%lx) (val=0x%04x) already set!\n",
                offset, offset, val);
        }
        break;

      case R_RISCV_RVC_BRANCH:
        {
          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _get_val((uint16_t *)addr),
                sym, (uintptr_t)sym->st_value);

          /* P.111 Table 16.6 : Instruction listings for RVC */

          offset = (long)sym->st_value + (long)rel->r_addend - (long)addr;
          ASSERT(-256 <= offset && offset <= 255);

          uint16_t val = (*(uint16_t *)addr) & 0x1c7c;

          /* NOTE: we assume that a compiler adds an immediate value */

          ASSERT(offset && val);

          binfo("offset for C.Bx=%ld (0x%lx) (val=0x%04x) already set!\n",
                offset, offset, val);
        }
        break;
      case R_RISCV_32_PCREL:
        {
          /* P.29 https://github.com/riscv-non-isa/riscv-elf-psabi-doc */

          binfo("%s at %08" PRIxPTR " [%08" PRIx32 "] "
                "to sym=%p st_value=%" PRIxPTR "\n",
                _get_rname(relotype),
                addr, _load32((const uint8_t *)addr),
                sym, (uintptr_t)sym->st_value);

          _store32((uint8_t *)addr,
                   (uint32_t)((long)sym->st_value + (long)rel->r_addend -
                              (long)addr));
        }
        break;
      case R_RISCV_ADD8:
        {
          *(uint8_t *)addr += (uint8_t)(sym->st_value + rel->r_addend);
        }
        break;
      case R_RISCV_ADD16:
        {
          _store16((uint8_t *)addr,
                   _load16((const uint8_t *)addr) +
                   (uint16_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_ADD32:
        {
          _store32((uint8_t *)addr,
                   _load32((const uint8_t *)addr) +
                   (uint32_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_ADD64:
        {
          _store64((uint8_t *)addr,
                   _load64((const uint8_t *)addr) +
                   (uint64_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_SUB6:
        {
          uint8_t cur = *(uint8_t *)addr;

          *(uint8_t *)addr = (cur & 0xc0) |
                             ((cur - (uint8_t)(sym->st_value +
                                               rel->r_addend)) & 0x3f);
        }
        break;
      case R_RISCV_SUB8:
        {
          *(uint8_t *)addr -= (uint8_t)(sym->st_value + rel->r_addend);
        }
        break;
      case R_RISCV_SUB16:
        {
          _store16((uint8_t *)addr,
                   _load16((const uint8_t *)addr) -
                   (uint16_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_SUB32:
        {
          _store32((uint8_t *)addr,
                   _load32((const uint8_t *)addr) -
                   (uint32_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_SUB64:
        {
          _store64((uint8_t *)addr,
                   _load64((const uint8_t *)addr) -
                   (uint64_t)(sym->st_value + rel->r_addend));
        }
        break;
      case R_RISCV_SET6:
        {
          *(uint8_t *)addr = (*(uint8_t *)addr & 0xc0) |
                             ((uint8_t)(sym->st_value + rel->r_addend) &
                              0x3f);
        }
        break;
      case R_RISCV_SET8:
        {
          *(uint8_t *)addr = (uint8_t)(sym->st_value + rel->r_addend);
        }
        break;
      case R_RISCV_SET16:
        {
          _store16((uint8_t *)addr, (uint16_t)(sym->st_value +
                                               rel->r_addend));
        }
        break;
      case R_RISCV_SET32:
        {
          _store32((uint8_t *)addr, (uint32_t)(sym->st_value +
                                               rel->r_addend));
        }
        break;
      case R_RISCV_SET_ULEB128:
      case R_RISCV_SUB_ULEB128:
        {
          uintptr_t val = (uintptr_t)(sym->st_value + rel->r_addend);
          int len = _uleb128_len((const uint8_t *)addr);

          if (len > 0 && relotype == R_RISCV_SUB_ULEB128)
            {
              uintptr_t cur;

              if (_uleb128_get((const uint8_t *)addr, len, &cur) < 0)
                {
                  len = -EINVAL;
                }
              else
                {
                  val = cur - val;
                }
            }

          if (len < 0)
            {
              berr("ERROR: %s at %08" PRIxPTR ": malformed ULEB128 field\n",
                   relotype == R_RISCV_SET_ULEB128 ?
                   "SET_ULEB128" : "SUB_ULEB128", addr);
              return -EINVAL;
            }

          _uleb128_set((uint8_t *)addr, len, val);
        }
        break;
      default:
        berr("ERROR: Unsupported relocation: %" PRIu32 "\n",
             (uint32_t)ELF_R_TYPE(rel->r_info));
        PANIC();
        return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: up_elf_finish
 *
 * Description:
 *   Called when all relocations of a SHT_RELA section have gone through
 *   up_relocateadd().  Relocate the PCREL_LO12_I/_S whose PCREL_HI20 came
 *   after them in the relocation table, and free the arch_data block.
 *
 *   The state is that of one relocation section, as on master, and as the
 *   GNU assembler and ld -r emit it (one relocation section per code
 *   section).  A PCREL_HI20 and the PCREL_LO12 that names it in two
 *   different SHT_RELA sections of one code section are not paired: that
 *   load now fails with -EINVAL, where it used to be left with a wrong
 *   immediate without any error.
 *
 * Input Parameters:
 *   data - The arch_data block of the section.
 *   ret  - The result of the section so far.
 *
 * Returned Value:
 *   ret if it is not zero.  Otherwise zero (OK), or -EINVAL if a
 *   PCREL_LO12_I/_S has no PCREL_HI20 to take its offset from.
 *
 ****************************************************************************/

int up_elf_finish(FAR arch_elfdata_t *data, int ret)
{
  size_t i;

  for (i = 0; ret == OK && i < data->nlo12; i++)
    {
      struct riscv_lo12_s *lo12 = &data->lo12[i];
      long offset;

      if (!_find_hi20(data, lo12->lo12_hi20, &offset))
        {
          berr("ERROR: PCREL_LO12 at %08" PRIxPTR " has no PCREL_HI20 at "
               "%08" PRIxPTR "\n", lo12->lo12_addr, lo12->lo12_hi20);
          ret = -EINVAL;
          break;
        }

      _apply_lo12(lo12->lo12_addr, lo12->lo12_store, offset);
    }

  lib_free(data->hi20);
  lib_free(data->lo12);
  memset(data, 0, sizeof(arch_elfdata_t));
  return ret;
}
