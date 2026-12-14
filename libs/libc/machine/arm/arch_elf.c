/****************************************************************************
 * libs/libc/machine/arm/arch_elf.c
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
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/elf.h>
#ifdef CONFIG_ARCH_ARM_M
#  include <nuttx/fdpic.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_ARCH_ARM_A_R) && __ARM_ARCH >= 7
/* Branches to unresolved weak symbols fall through as in a static link. */

#  define ARM_INSN_NOP          0xe320f000
#  define THUMB2_INSN_NOP_UPPER 0xf3af
#  define THUMB2_INSN_NOP_LOWER 0x8000
#  define IS_UNDEF_WEAK(sym) \
  ((sym)->st_shndx == SHN_UNDEF && (sym)->st_value == 0 && \
   ELF32_ST_BIND((sym)->st_info) == STB_WEAK)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_checkarch
 *
 * Description:
 *   Given the ELF header in 'hdr', verify that the ELF file is
 *   appropriate for the current, configured architecture.  Every
 *   architecture that uses the ELF loader must provide this function.
 *
 * Input Parameters:
 *   hdr - The ELF header read from the ELF file.
 *
 * Returned Value:
 *   True if the architecture supports this ELF file.
 *
 ****************************************************************************/

bool up_checkarch(const Elf32_Ehdr *ehdr)
{
  /* Make sure it's an ARM executable */

  if (ehdr->e_machine != EM_ARM)
    {
      berr("ERROR: Not for ARM: e_machine=%04x\n",
           ehdr->e_machine);
      return false;
    }

  /* Make sure that 32-bit objects are supported */

  if (ehdr->e_ident[EI_CLASS] != ELFCLASS32)
    {
      berr("ERROR: Need 32-bit objects: "
           "e_ident[EI_CLASS]=%02x\n",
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
      berr("ERROR: Wrong endian-ness: "
           "e_ident[EI_DATA]=%02x\n",
           ehdr->e_ident[EI_DATA]);
      return false;
    }

#ifdef CONFIG_ARCH_ARM_A_R
  /* Keep the A/R entry alignment check.  ARM-M Thumb entry addresses
   * may have bit 1 set: instructions need only halfword alignment.
   */

#  ifdef CONFIG_ARM_THUMB
  if ((ehdr->e_entry & 2) != 0)
#  else
  if ((ehdr->e_entry & 3) != 0)
#  endif
    {
      berr("ERROR: Entry point is not properly "
           "aligned: %08" PRIx32 "\n",
           ehdr->e_entry);
      return false;
    }
#endif

  /* TODO:  Check ABI here. */

  return true;
}

/****************************************************************************
 * Name: up_relocate and up_relocateadd
 *
 * Description:
 *   Perform an architecture-specific ELF relocation.  Every
 *   architecture that uses the ELF loader must provide this
 *   function.
 *
 * Input Parameters:
 *   rel - The relocation type
 *   sym - The ELF symbol structure containing the fully resolved
 *         value.  There are a few relocation types for a few
 *         architectures that do not require symbol information.
 *         For those, this value will be NULL.  Implementations of
 *         these functions must be able to handle that case.
 *   addr - The address that requires the relocation.
 *
 * Returned Value:
 *   Zero (OK) if the relocation was successful.  Otherwise, a
 *   negated errno value indicating the cause of the relocation
 *   failure.
 *
 ****************************************************************************/

int up_relocate(const Elf32_Rel *rel, const Elf32_Sym *sym,
                uintptr_t addr, void *arch_data)
{
  int32_t offset;
  uint32_t upper_insn;
  uint32_t lower_insn;
  unsigned int relotype;

  /* Only R_ARM_NONE and R_ARM_V4BX can be handled without a symbol. */

  relotype = ELF32_R_TYPE(rel->r_info);
  if (sym == NULL && relotype != R_ARM_NONE && relotype != R_ARM_V4BX)
    {
      return -EINVAL;
    }

  /* Handle the relocation by relocation type */

  switch (relotype)
    {
      case R_ARM_NONE:
        {
          /* No relocation */
        }
        break;

      case R_ARM_PC24:
      case R_ARM_CALL:
      case R_ARM_JUMP24:
        {
          binfo("Performing PC24 [%" PRId32 "] link "
                "at addr %08" PRIxPTR
                " [%08" PRIx32 "] to "
                "sym '%p' st_value=%08" PRIx32 "\n",
                ELF32_R_TYPE(rel->r_info), addr,
                *(uint32_t *)addr, sym, sym->st_value);

#ifdef IS_UNDEF_WEAK
          if (IS_UNDEF_WEAK(sym))
            {
              *(uint32_t *)addr = ARM_INSN_NOP;
              break;
            }
#endif

          offset = (*(uint32_t *)addr & 0x00ffffff) << 2;
          if (offset & 0x02000000)
            {
              offset -= 0x04000000;
            }

          offset += sym->st_value - addr;

#if defined(CONFIG_ARCH_ARM_A_R) && defined(CONFIG_ARM_THUMB)
          if ((offset & 2) != 0 ||
            offset < (int32_t)0xfe000000 ||
#else
          if ((offset & 3) != 0 ||
            offset < (int32_t)0xfe000000 ||
#endif
              offset >= (int32_t)0x02000000)
            {
              berr("ERROR: PC24 [%" PRId32 "] "
                   "relocation out of range, "
                   "offset=%08" PRIx32 "\n",
                   ELF32_R_TYPE(rel->r_info), offset);

              return -EINVAL;
            }

          offset >>= 2;

          *(uint32_t *)addr &= 0xff000000;
          *(uint32_t *)addr |= offset & 0x00ffffff;
        }
        break;

#ifdef CONFIG_ARCH_ARM_M
      case R_ARM_FUNCDESC_VALUE:
        {
          struct fdpic_desc_s *desc = (struct fdpic_desc_s *)addr;
          const arch_elfdata_t *data = arch_data;

          if (data == NULL)
            {
              berr("ERROR: FUNCDESC_VALUE without loader state\n");
              return -EINVAL;
            }

          if (!data->fdpic)
            {
              berr("ERROR: FUNCDESC_VALUE in a non-FDPIC object\n");
              return -ENOEXEC;
            }

          if (data->symisdesc)
            {
              /* Keep the exporting object's entry point and GOT together. */

              *desc = *(const struct fdpic_desc_s *)sym->st_value;
            }
          else
            {
              /* A PLT slot contains a stub, not an addend. */

              desc->entry = sym->st_value + (data->pltrel ? 0 : desc->entry);
              desc->got   = data->gotbase;
            }
        }
        break;

      case R_ARM_FUNCDESC:
        {
          struct fdpic_desc_s *desc;
          arch_elfdata_t *data = arch_data;

          if (data == NULL)
            {
              berr("ERROR: FUNCDESC without loader state\n");
              return -EINVAL;
            }

          if (!data->fdpic)
            {
              berr("ERROR: FUNCDESC in a non-FDPIC object\n");
              return -ENOEXEC;
            }

          if (data->symisdesc)
            {
              /* Reuse the descriptor supplied by the exporting object. */

              *(uint32_t *)addr = sym->st_value;
              break;
            }

          if (data->usedesc >= data->ndesc)
            {
              berr("ERROR: Out of function descriptors\n");
              return -ENOMEM;
            }

          desc = data->descpool + data->usedesc++;
          desc->entry = sym->st_value + *(uint32_t *)addr;
          desc->got   = data->gotbase;
          *(uint32_t *)addr = (uintptr_t)desc;
        }
        break;
#endif

      case R_ARM_ABS32:
      case R_ARM_TARGET1:  /* New ABI:  TARGET1 always treated as ABS32 */
        {
          binfo("Performing ABS32 link "
                "at addr=%08" PRIxPTR
                " [%08" PRIx32 "] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                addr, *(uint32_t *)addr,
                sym, sym->st_value);

          *(uint32_t *)addr += sym->st_value;
        }
        break;

#ifdef CONFIG_ARM_TARGET2_PREL
      case R_ARM_TARGET2:
        {
          binfo("Performing TARGET2 link "
                "at addr=%08" PRIx32
                " [%08" PRIx32 "] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                addr, *(uint32_t *)addr,
                sym, sym->st_value);

          *(uint32_t *)addr += sym->st_value - addr;
        }
        break;
#endif

      case R_ARM_V4BX:
        {
          binfo("Performing V4BX link "
                "at addr=%08" PRIxPTR
                " [%08" PRIx32 "]\n",
                addr, *(uint32_t *)addr);

          /* Preserve only Rm and the condition code */

          *(uint32_t *)addr &= 0xf000000f;

          /* Change instruction to 'mov pc, Rm' */

          *(uint32_t *)addr |= 0x01a0f000;
        }
        break;

      case R_ARM_PREL31:
        {
          binfo("Performing PREL31 link "
                "at addr=%08" PRIxPTR
                " [%08" PRIx32 "] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                addr, *(uint32_t *)addr,
                sym, sym->st_value);

          offset = *(uint32_t *)addr
                   + sym->st_value - addr;
          *(uint32_t *)addr = offset & 0x7fffffff;
        }
        break;

      case R_ARM_MOVW_ABS_NC:
      case R_ARM_MOVT_ABS:
        {
          binfo("Performing MOVx_ABS [%" PRId32 "] link "
                "at addr=%08" PRIxPTR
                " [%08" PRIx32 "] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                ELF32_R_TYPE(rel->r_info), addr,
                *(uint32_t *)addr,
                sym, sym->st_value);

          offset = *(uint32_t *)addr;
          offset = ((offset & 0xf0000) >> 4) |
                   (offset & 0xfff);

          offset += sym->st_value;
          if (ELF32_R_TYPE(rel->r_info) == R_ARM_MOVT_ABS)
            {
              offset >>= 16;
            }

          *(uint32_t *)addr &= 0xfff0f000;
          *(uint32_t *)addr |= ((offset & 0xf000) << 4) |
                               (offset & 0x0fff);
        }
        break;

      case R_ARM_THM_MOVW_ABS_NC:
      case R_ARM_THM_MOVT_ABS:
        {
          upper_insn = (uint32_t)(*(uint16_t *)addr);
          lower_insn =
            (uint32_t)(*(uint16_t *)(addr + 2));

          binfo("Performing THM_MOVx [%" PRId32 "] link "
                "at addr=%08" PRIxPTR
                " [%04x %04x] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                ELF32_R_TYPE(rel->r_info), addr,
                (int)upper_insn, (int)lower_insn,
                sym, sym->st_value);

          /* Extract the 16-bit offset from the
           * 32-bit instruction
           */

          offset =
            ((upper_insn & 0x000f) << 12) |
            ((upper_insn & 0x0400) << 1) |
            ((lower_insn & 0x7000) >> 4) |
             (lower_insn & 0x00ff);

          /* And perform the relocation */

          binfo("  offset=%08" PRIx32
                " branch target=%08" PRIx32 "\n",
                offset, offset + sym->st_value);

          offset += sym->st_value;

          /* Update the immediate value in the instruction.
           * For MOVW we want the bottom 16-bits; for MOVT
           * we want the top 16-bits.
           */

          if (ELF32_R_TYPE(rel->r_info) ==
              R_ARM_THM_MOVT_ABS)
            {
              offset >>= 16;
            }

          upper_insn = ((upper_insn & 0xfbf0) |
                        ((offset & 0xf000) >> 12) |
                        ((offset & 0x0800) >> 1));
          *(uint16_t *)addr = (uint16_t)upper_insn;

          lower_insn = ((lower_insn & 0x8f00) |
                        ((offset & 0x0700) << 4) |
                        (offset & 0x00ff));
          *(uint16_t *)(addr + 2) =
            (uint16_t)lower_insn;

          binfo("  insn [%04x %04x]\n",
                (int)upper_insn, (int)lower_insn);
        }
        break;

      case R_ARM_THM_CALL:
      case R_ARM_THM_JUMP24:
        {
          uint32_t S;
          uint32_t J1;
          uint32_t J2;

          upper_insn = (uint32_t)(*(uint16_t *)addr);
          lower_insn =
            (uint32_t)(*(uint16_t *)(addr + 2));

          binfo("Performing THM_JUMP24 [%" PRId32
                "] link "
                "at addr=%08" PRIxPTR
                " [%04x %04x] to "
                "sym=%p st_value=%08" PRIx32 "\n",
                ELF32_R_TYPE(rel->r_info), addr,
                (int)upper_insn, (int)lower_insn,
                sym, sym->st_value);

#ifdef IS_UNDEF_WEAK
          if (IS_UNDEF_WEAK(sym))
            {
              *(uint16_t *)addr = THUMB2_INSN_NOP_UPPER;
              *(uint16_t *)(addr + 2) = THUMB2_INSN_NOP_LOWER;
              break;
            }
#endif

          S   = (upper_insn >> 10) & 1;
          J1  = (lower_insn >> 13) & 1;
          J2  = (lower_insn >> 11) & 1;

          offset =
            (S << 24) |
            ((~(J1 ^ S) & 1) << 23) |
            ((~(J2 ^ S) & 1) << 22) |
            ((upper_insn & 0x03ff) << 12) |
            ((lower_insn & 0x07ff) << 1);

          /* Sign extend */

          if (offset & 0x01000000)
            {
              offset -= 0x02000000;
            }

          binfo("  S=%" PRId32 " J1=%" PRId32
                " J2=%" PRId32
                " offset=%08" PRIx32
                " branch target=%08" PRIx32 "\n",
                S, J1, J2, offset,
                offset + sym->st_value - addr);

          offset += sym->st_value - addr;

          if (ELF32_ST_TYPE(sym->st_info) == STT_FUNC
              && (offset & 1) == 0)
            {
              berr("ERROR: JUMP24 [%" PRId32 "] "
                   "requires odd offset, "
                   "offset=%08" PRIx32 "\n",
                   ELF32_R_TYPE(rel->r_info), offset);

              return -EINVAL;
            }

          if (offset < (int32_t)0xff000000 ||
              offset >= (int32_t)0x01000000)
            {
              berr("ERROR: JUMP24 [%" PRId32 "] "
                   "relocation out of range, "
                   "branch target=%08" PRIx32 "\n",
                   ELF32_R_TYPE(rel->r_info), offset);

              return -EINVAL;
            }

          S  = (offset >> 24) & 1;
          J1 = S ^ (~(offset >> 23) & 1);
          J2 = S ^ (~(offset >> 22) & 1);

          upper_insn = ((upper_insn & 0xf800) |
                        (S << 10) |
                        ((offset >> 12) & 0x03ff));
          *(uint16_t *)addr = (uint16_t)upper_insn;

          lower_insn = ((lower_insn & 0xd000) |
                        (J1 << 13) | (J2 << 11) |
                        ((offset >> 1) & 0x07ff));
          *(uint16_t *)(addr + 2) =
            (uint16_t)lower_insn;

          binfo("  S=%" PRId32 " J1=%" PRId32
                " J2=%" PRId32
                " insn [%04" PRIx32
                " %04" PRIx32 "]\n",
                S, J1, J2, upper_insn, lower_insn);
        }
        break;

      case R_ARM_THM_JUMP11:
        {
          offset =
            (uint32_t)(*(uint16_t *)addr & 0x7ff)
            << 1;
          if (offset & 0x0800)
            {
              offset -= 0x1000;
            }

          offset += sym->st_value - addr;

          if (ELF32_ST_TYPE(sym->st_info) == STT_FUNC
              && (offset & 1) == 0)
            {
              berr("ERROR: JUMP11 [%" PRId32 "] "
                   "requires odd offset, "
                   "offset=%08" PRIx32 "\n",
                   ELF32_R_TYPE(rel->r_info), offset);

              return -EINVAL;
            }

          if (offset < (int32_t)0xfffff800 ||
              offset >= (int32_t)0x0800)
            {
              berr("ERROR: JUMP11 [%" PRId32 "] "
                   "relocation out of range, "
                   "branch target=%08" PRIx32 "\n",
                   ELF32_R_TYPE(rel->r_info), offset);

              return -EINVAL;
            }

          offset >>= 1;

          *(uint16_t *)addr &= 0xf800;
          *(uint16_t *)addr |= offset & 0x7ff;
        }
        break;

      case R_ARM_RELATIVE:
#ifdef CONFIG_ARCH_ARM_M
      case R_ARM_GLOB_DAT:
#endif
      case R_ARM_JUMP_SLOT:
        {
          *(uint32_t *)addr = (uint32_t)sym->st_value;
        }
        break;

      default:
        {
          berr("ERROR: Unsupported relocation: "
               "%" PRId32 "\n",
               ELF32_R_TYPE(rel->r_info));
          return -EINVAL;
        }
    }

  return OK;
}

int up_relocateadd(const Elf32_Rela *rel,
                   const Elf32_Sym *sym,
                   uintptr_t addr, void *arch_data)
{
  berr("ERROR: RELA relocation not supported\n");
  return -ENOSYS;
}
