#!/usr/bin/env python3
############################################################################
# arch/sim/src/patch_macho_initsection.py
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
# implied.  See the License for the specific language governing
# permissions and limitations under the License.
#
############################################################################

"""Patch Mach-O init section type flags to prevent dyld from
auto-running C/C++ constructors or destructors before main().

Changes MOD_INIT_FUNC_POINTERS (0x9), MOD_TERM_FUNC_POINTERS (0xa), and
INIT_FUNC_OFFSETS (0x16) section types to REGULAR (0x0) so that dyld
ignores them.  When CONFIG_HAVE_CXXINITIALIZE is enabled, NuttX invokes the
constructors explicitly from lib_cxx_initialize().
"""

import argparse
import struct
import subprocess
import sys

FAT_MAGIC = 0xCAFEBABE
FAT_MAGIC_64 = 0xCAFEBABF

MH_MAGIC = 0xFEEDFACE
MH_CIGAM = 0xCEFAEDFE
MH_MAGIC_64 = 0xFEEDFACF
MH_CIGAM_64 = 0xCFFAEDFE

LC_SEGMENT = 0x1
LC_SEGMENT_64 = 0x19

SECTION_TYPE_MASK = 0x000000FF
S_REGULAR = 0x0
S_MOD_INIT_FUNC_POINTERS = 0x9
S_MOD_TERM_FUNC_POINTERS = 0xA
S_INIT_FUNC_OFFSETS = 0x16
INIT_SECTION_TYPES = (
    S_MOD_INIT_FUNC_POINTERS,
    S_MOD_TERM_FUNC_POINTERS,
    S_INIT_FUNC_OFFSETS,
)


def patch_macho_slice(data, slice_offset):
    if slice_offset + 4 > len(data):
        raise ValueError(f"Truncated Mach-O slice at offset {slice_offset}")

    magic_be = struct.unpack_from(">I", data, slice_offset)[0]
    if magic_be == MH_MAGIC:
        endian, is_64 = ">", False
    elif magic_be == MH_CIGAM:
        endian, is_64 = "<", False
    elif magic_be == MH_MAGIC_64:
        endian, is_64 = ">", True
    elif magic_be == MH_CIGAM_64:
        endian, is_64 = "<", True
    else:
        raise ValueError(
            f"Unsupported Mach-O magic 0x{magic_be:08x} at offset {slice_offset}"
        )

    hdr_size = 32 if is_64 else 28
    if slice_offset + hdr_size > len(data):
        raise ValueError("Truncated Mach-O header")

    ncmds = struct.unpack_from(f"{endian}I", data, slice_offset + 16)[0]
    cmd_off = slice_offset + hdr_size
    patched = 0

    for _ in range(ncmds):
        if cmd_off + 8 > len(data):
            raise ValueError("Truncated Mach-O load command")

        cmd, cmdsize = struct.unpack_from(f"{endian}2I", data, cmd_off)
        if cmdsize < 8 or cmd_off + cmdsize > len(data):
            raise ValueError(f"Invalid load command size {cmdsize}")

        if cmd == LC_SEGMENT_64:
            seg_size, sect_size, nsects_off, flags_off = 72, 80, 64, 64
        elif cmd == LC_SEGMENT:
            seg_size, sect_size, nsects_off, flags_off = 56, 68, 48, 56
        else:
            cmd_off += cmdsize
            continue

        if cmd_off + seg_size > len(data):
            raise ValueError("Truncated segment command")

        nsects = struct.unpack_from(f"{endian}I", data, cmd_off + nsects_off)[0]
        sect_off = cmd_off + seg_size
        if sect_off + nsects * sect_size > cmd_off + cmdsize:
            raise ValueError("Sections exceed segment command size")

        for _ in range(nsects):
            flags = struct.unpack_from(f"{endian}I", data, sect_off + flags_off)[0]
            if (flags & SECTION_TYPE_MASK) in INIT_SECTION_TYPES:
                new_flags = (flags & ~SECTION_TYPE_MASK) | S_REGULAR
                struct.pack_into(f"{endian}I", data, sect_off + flags_off, new_flags)
                patched += 1
            sect_off += sect_size

        cmd_off += cmdsize

    return patched


def patch_binary(path):
    with open(path, "rb") as f:
        data = bytearray(f.read())

    if len(data) < 8:
        raise ValueError(f"File too small to be Mach-O: {path}")

    magic_be = struct.unpack_from(">I", data, 0)[0]
    patched = 0

    if magic_be in (FAT_MAGIC, FAT_MAGIC_64):
        nfat_arch = struct.unpack_from(">I", data, 4)[0]
        if magic_be == FAT_MAGIC:
            arch_fmt, arch_size = ">2i3I", 20
        else:
            arch_fmt, arch_size = ">2i2Q2I", 32

        arch_off = 8
        if arch_off + nfat_arch * arch_size > len(data):
            raise ValueError("Truncated FAT Mach-O header")

        for _ in range(nfat_arch):
            _, _, slice_offset, *_ = struct.unpack_from(arch_fmt, data, arch_off)
            patched += patch_macho_slice(data, slice_offset)
            arch_off += arch_size
    else:
        patched += patch_macho_slice(data, 0)

    if patched:
        with open(path, "wb") as f:
            f.write(data)

    return patched


def main():
    parser = argparse.ArgumentParser(description="Patch Mach-O init section type flags")
    parser.add_argument("binary", help="Path to the Mach-O binary")
    args = parser.parse_args()

    try:
        patched = patch_binary(args.binary)
    except (OSError, ValueError) as exc:
        print(f"Error: failed to parse {args.binary}: {exc}", file=sys.stderr)
        return 1

    if patched and sys.platform == "darwin":
        subprocess.run(
            ["codesign", "--force", "--sign", "-", args.binary],
            check=True,
        )
        subprocess.run(
            ["codesign", "--verify", "--verbose", args.binary],
            check=True,
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
