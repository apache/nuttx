#!/usr/bin/env python3
############################################################################
# tools/bloat.py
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
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################

"""tools/bloat.py

Calculates section and symbol-level size deltas between two ELF binaries.
Assists developers in quantifying flash/RAM changes and catching bloat
regressions before submitting pull requests.

Note: Flash (text + data) and RAM (data + bss) calculations are general
embedded approximations; targets with separate IRAM/DRAM segments or
XIP regions should verify against the board linker script.
"""

import argparse
import os
import re
import subprocess
import sys
from collections import defaultdict

# Regex to identify architecture-specific mapping symbols (e.g. ARM $d, $t)
MAPPING_SYMBOL_RE = re.compile(r"^\$[adtx](\..*)?$")

# Regex to normalize compiler clone suffixes on raw symbol names
# (.constprop.0, .isra.1, .part.0, .cold, .cold.0, .0)
CLONE_SUFFIX_RE = re.compile(
    r"\.(constprop|isra|part|inline|lto_priv)\.\d+$|\.cold(\.\d+)?$|\.\d+$"
)

# Regex to normalize bracketed clone annotations in demangled C++ symbol names
# (e.g. 'foo(int) [clone .constprop.0]' -> 'foo(int)',
# supporting compound and repeated clone annotations)
DEMANGLED_CLONE_RE = re.compile(
    r"\s+\[clone\s+(?:(\.(constprop|isra|part|inline|lto_priv)\.\d+|"
    r"\.cold(\.\d+)?|\.\d+))+\]$"
)


# Standard GNU nm symbol types (BSD and SysV formats from man nm)
NM_SYMBOL_TYPES = set("ABCDGINRSTUVWabcdginprstuvw-?")

# Prefixes of non-allocated metadata sections (debug info, comments)
IGNORED_SECTION_PREFIXES = (
    ".debug",
    ".zdebug",
    ".comment",
    ".ARM.attributes",
    ".stab",
    ".gnu_debuglink",
)


def parse_nm(nm_output, normalize=False):
    """Parse `nm` output and aggregate symbol sizes by (name, type).

    Static symbols across different compilation units often share identical
    names (e.g., g_lock, s_initialized). To prevent overwriting, symbol sizes
    are accumulated per (name, type) pair. If a symbol changes linkage type
    (e.g., static 't' to global 'T'), it will be tracked under each type.

    Zero-size symbols (labels, linker boundaries) and undefined symbols are
    skipped to avoid noise.
    """
    symbols = defaultdict(int)

    for line in nm_output.splitlines():
        parts = line.strip().split()
        if len(parts) < 3:
            continue

        # Format without size: <addr> <type> <name...>
        # Checked first to prevent lines like '08000000 b x y' from treating
        # 'b' as a hex size 11 and 'x' as a symbol type.
        if len(parts[1]) == 1 and parts[1] in NM_SYMBOL_TYPES:
            size = 0
            stype = parts[1]
            name = " ".join(parts[2:])
        # Format with explicit size: <addr> <size_hex> <type> <name...>
        elif len(parts) >= 4:
            if len(parts[2]) == 1 and parts[2] in NM_SYMBOL_TYPES:
                try:
                    size = int(parts[1], 16)
                except ValueError:
                    continue
                stype = parts[2]
                name = " ".join(parts[3:])
            else:
                continue
        else:
            continue

        # Zero-size symbols (labels, section symbols) are excluded
        if size == 0:
            continue

        # Ignore undefined symbols (only 'U' is undefined;
        # lowercase 'u' denotes a GNU unique global symbol)
        if stype == "U":
            continue

        # Ignore architecture-specific mapping symbols (ARM $d, $t, $a, etc.)
        if MAPPING_SYMBOL_RE.match(name):
            continue

        if normalize:
            while True:
                new_name = DEMANGLED_CLONE_RE.sub("", name)
                if new_name == name:
                    break
                name = new_name
            while True:
                new_name = CLONE_SUFFIX_RE.sub("", name)
                if new_name == name:
                    break
                name = new_name

        symbols[(name, stype)] += size

    return symbols


def get_symbols(elf_path, nm_tool="nm", demangle=False, normalize=False):
    """Run `nm -S` on the ELF binary and return aggregated symbols."""
    cmd = [nm_tool, "-S"]
    if demangle:
        cmd.append("-C")
    cmd.append(elf_path)

    try:
        proc = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
            check=True,
        )
    except subprocess.CalledProcessError as err:
        sys.exit(f"Error running '{' '.join(cmd)}': {err}")
    except OSError as err:
        sys.exit(f"Error launching '{cmd[0]}': {err}")

    # Stripped ELFs have an empty symbol table or emit "no symbols" to stderr
    if "no symbols" in proc.stderr.lower() or not proc.stdout.strip():
        return None

    return parse_nm(proc.stdout, normalize=normalize)


def parse_berkeley_sections(size_output):
    """Parse Berkeley format `size` output and return (text, data, bss)."""
    raw_lines = size_output.strip().splitlines()
    lines = [ln.strip() for ln in raw_lines if ln.strip()]
    if len(lines) >= 2:
        parts = lines[1].split()
        if len(parts) >= 3:
            try:
                return int(parts[0]), int(parts[1]), int(parts[2])
            except ValueError:
                pass
    raise ValueError(f"Unexpected output from size: {size_output!r}")


def get_berkeley_sections(elf_path, size_tool="size"):
    """Run `size` (Berkeley format) and return (text, data, bss)."""
    cmd = [size_tool, "--format=berkeley", elf_path]
    try:
        out = subprocess.check_output(cmd, universal_newlines=True)
    except OSError as err:
        sys.exit(f"Error launching '{size_tool}': {err}")
    except subprocess.CalledProcessError:
        # Retry with plain size without --format if tool does not support it
        cmd = [size_tool, elf_path]
        try:
            out = subprocess.check_output(cmd, universal_newlines=True)
        except OSError as err:
            sys.exit(f"Error launching '{size_tool}': {err}")
        except subprocess.CalledProcessError as retry_err:
            sys.exit(f"Error running '{size_tool}': {retry_err}")

    try:
        return parse_berkeley_sections(out)
    except ValueError as err:
        sys.exit(f"Error parsing '{size_tool} {elf_path}': {err}")


def parse_sysv_sections(size_output):
    """Parse System V format `size -A` output and return {section: size}."""
    sections = {}
    in_sections = False
    for line in size_output.strip().splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        # Read section rows only after the section size addr header
        if parts[0] == "section" and len(parts) >= 2 and parts[1] == "size":
            in_sections = True
            continue
        if not in_sections:
            continue
        if parts[0] == "Total":
            break
        if len(parts) >= 2:
            # Skip non-allocated debug/comment metadata sections
            if parts[0].startswith(IGNORED_SECTION_PREFIXES):
                continue
            try:
                sections[parts[0]] = sections.get(parts[0], 0) + int(parts[1])
            except ValueError:
                continue
    return sections


def get_sysv_sections(elf_path, size_tool="size"):
    """Run `size -A` (SysV format) and return dict of {section: size}."""
    cmd = [size_tool, "-A", elf_path]
    try:
        out = subprocess.check_output(cmd, universal_newlines=True)
    except OSError as err:
        sys.exit(f"Error launching '{size_tool}': {err}")
    except subprocess.CalledProcessError as err:
        sys.exit(f"Error running '{size_tool} -A': {err}")

    return parse_sysv_sections(out)


def compute_deltas(s_old, s_new, threshold=0):
    """Compute added, removed, and changed symbol deltas."""
    added = []
    removed = []
    changed = []

    for (name, stype), new_size in s_new.items():
        if (name, stype) not in s_old:
            if abs(new_size) >= threshold:
                added.append((name, stype, new_size))
        else:
            old_size = s_old[(name, stype)]
            delta = new_size - old_size
            if abs(delta) >= threshold and delta != 0:
                changed.append((name, stype, old_size, new_size, delta))

    for (name, stype), old_size in s_old.items():
        if (name, stype) not in s_new:
            if abs(old_size) >= threshold:
                removed.append((name, stype, -old_size))

    changed.sort(key=lambda x: abs(x[4]), reverse=True)
    added.sort(key=lambda x: x[2], reverse=True)
    removed.sort(key=lambda x: x[2])  # Most negative first

    return added, removed, changed


def print_symbol_table(title, items, is_delta=False, max_display=20):
    """Print a formatted table of symbol changes with omitted count."""
    if not items or max_display == 0:
        return

    print(f"\n{title}:")
    hdr = f"  {'Symbol':<36} {'Type':<6} "
    if is_delta:
        print(hdr + f"{'Old':>8} {'New':>8} {'Delta':>8}")
        print("  " + "-" * 70)
        for name, stype, old_s, new_s, delta in items[:max_display]:
            print(f"  {name:<36} {stype:<6} {old_s:>8} {new_s:>8} {delta:>+8}")
    else:
        print(hdr + f"{'Size':>8}")
        print("  " + "-" * 54)
        for name, stype, size in items[:max_display]:
            print(f"  {name:<36} {stype:<6} {size:>+8}")

    if len(items) > max_display:
        omitted = len(items) - max_display
        if is_delta:
            omitted_net = sum(x[4] for x in items[max_display:])
        else:
            omitted_net = sum(x[2] for x in items[max_display:])
        print(f"  ... and {omitted} more entries (net: {omitted_net:+d} B)")


def compare_sysv(old_sec, new_sec):
    """Print detailed per-section comparison from System V size -A."""
    all_keys = sorted(set(old_sec.keys()) | set(new_sec.keys()))
    print("\n=== Per-Section Breakdown (size -A) ===")
    print(f"{'Section':<24} {'Old (B)':>10} {'New (B)':>10} {'Delta (B)':>10}")
    print("-" * 58)
    for k in all_keys:
        o = old_sec.get(k, 0)
        n = new_sec.get(k, 0)
        d = n - o
        if d != 0:
            print(f"{k:<24} {o:>10} {n:>10} {d:>+10}")


def check_size_warnings(flash_delta, ram_delta, warn_flash=None, warn_ram=None):
    """Return warning messages when Flash or RAM growth exceeds thresholds."""
    warnings = []
    if warn_flash is not None and flash_delta > warn_flash:
        warnings.append(
            f"WARNING: Flash (text+data) increased by {flash_delta:+d} B "
            f"(threshold: {warn_flash} B)"
        )
    if warn_ram is not None and ram_delta > warn_ram:
        warnings.append(
            f"WARNING: RAM (data+bss) increased by {ram_delta:+d} B "
            f"(threshold: {warn_ram} B)"
        )
    return warnings


def main():
    parser = argparse.ArgumentParser(
        description="Compare section and symbol sizes between two ELFs."
    )
    parser.add_argument("old_elf", help="Baseline ELF binary")
    parser.add_argument("new_elf", help="New ELF binary")
    crossdev = os.environ.get("CROSSDEV")
    if not crossdev:
        crossdev = os.environ.get("CROSS_COMPILE", "")
    parser.add_argument(
        "--prefix",
        "-p",
        default=crossdev,
        help="Toolchain prefix (e.g. 'arm-none-eabi-'). Reads CROSSDEV or "
        "CROSS_COMPILE environment variables if set.",
    )
    parser.add_argument(
        "--nm",
        default=None,
        help="Path to nm binary (overrides --prefix)",
    )
    parser.add_argument(
        "--size",
        default=None,
        help="Path to size binary (overrides --prefix)",
    )
    parser.add_argument(
        "--threshold",
        "-t",
        type=int,
        default=0,
        help="Ignore symbol changes with abs(delta) < THRESHOLD",
    )
    parser.add_argument(
        "--normalize",
        "-n",
        action="store_true",
        help="Normalize compiler clone suffixes (.constprop, .isra, .part, "
        ".cold, .<digits>). Note: strips trailing numerical suffixes, "
        "which may also merge unrelated symbols like foo.1 and foo.2.",
    )
    parser.add_argument(
        "--demangle",
        "-C",
        action="store_true",
        help="Demangle C++ symbol names",
    )
    parser.add_argument(
        "--detailed",
        "-A",
        action="store_true",
        help="Show detailed per-section breakdown using `size -A` "
        "(reports section sizes, including RAM sections like .bss)",
    )
    parser.add_argument(
        "--limit",
        "-l",
        type=int,
        default=20,
        help="Maximum symbols to display per category (default: 20)",
    )
    parser.add_argument(
        "--warn-flash",
        type=int,
        default=None,
        help="Warn on stderr if Flash (text+data) increases by more than N bytes",
    )
    parser.add_argument(
        "--warn-ram",
        type=int,
        default=None,
        help="Warn on stderr if RAM (data+bss) increases by more than N bytes",
    )
    parser.add_argument(
        "--fail-on-warn",
        action="store_true",
        help="Exit with status 2 if a --warn-flash or --warn-ram threshold "
        "is exceeded",
    )
    args = parser.parse_args()

    args.old_elf = os.path.abspath(args.old_elf)
    args.new_elf = os.path.abspath(args.new_elf)

    if args.limit < 0:
        parser.error("--limit must be non-negative")
    if args.threshold < 0:
        parser.error("--threshold must be non-negative")
    if args.warn_flash is not None and args.warn_flash < 0:
        parser.error("--warn-flash must be non-negative")
    if args.warn_ram is not None and args.warn_ram < 0:
        parser.error("--warn-ram must be non-negative")

    if not os.path.isfile(args.old_elf):
        parser.error(f"'{args.old_elf}' not found or is not a file")
    if not os.path.isfile(args.new_elf):
        parser.error(f"'{args.new_elf}' not found or is not a file")

    # Resolve tool binaries
    nm_tool = args.nm if args.nm else f"{args.prefix}nm"
    size_tool = args.size if args.size else f"{args.prefix}size"

    # Section sizes (Berkeley format)
    t_old, d_old, b_old = get_berkeley_sections(args.old_elf, size_tool)
    t_new, d_new, b_new = get_berkeley_sections(args.new_elf, size_tool)

    # Note on embedded memory:
    # Flash (ROM) = text + data (initialized data is stored in Flash)
    # RAM (SRAM)  = data + bss  (data is loaded into RAM at runtime)
    flash_old = t_old + d_old
    flash_new = t_new + d_new
    ram_old = d_old + b_old
    ram_new = d_new + b_new

    print("=== Section Size Comparison (Berkeley format) ===")
    print(f"{'Metric':<20} {'Old (B)':>10} {'New (B)':>10} {'Delta (B)':>10}")
    print("-" * 54)
    print(f"{'text':<20} {t_old:>10} {t_new:>10} {t_new - t_old:>+10}")
    print(f"{'data':<20} {d_old:>10} {d_new:>10} {d_new - d_old:>+10}")
    print(f"{'bss':<20} {b_old:>10} {b_new:>10} {b_new - b_old:>+10}")
    print("-" * 54)
    f_d = flash_new - flash_old
    r_d = ram_new - ram_old
    f_lbl = "Flash (text+data)"
    r_lbl = "RAM   (data+bss)"
    print(f"{f_lbl:<20} {flash_old:>10} {flash_new:>10} {f_d:>+10}")
    print(f"{r_lbl:<20} {ram_old:>10} {ram_new:>10} {r_d:>+10}")
    print("Note: RAM (data+bss) excludes dynamic heap and task stack frames.")

    if args.detailed:
        old_sysv = get_sysv_sections(args.old_elf, size_tool)
        new_sysv = get_sysv_sections(args.new_elf, size_tool)
        compare_sysv(old_sysv, new_sysv)

    warnings = check_size_warnings(
        f_d,
        r_d,
        warn_flash=args.warn_flash,
        warn_ram=args.warn_ram,
    )

    # Symbols
    s_old = get_symbols(args.old_elf, nm_tool, args.demangle, args.normalize)
    s_new = get_symbols(args.new_elf, nm_tool, args.demangle, args.normalize)

    print("\n=== Symbol Deltas ===")
    if s_old is None or s_new is None:
        print(
            "Symbol table unavailable (binary may be stripped); "
            "skipping symbol deltas."
        )
        for warning in warnings:
            print(warning, file=sys.stderr)
        if warnings and args.fail_on_warn:
            sys.exit(2)
        return

    added, removed, changed = compute_deltas(
        s_old,
        s_new,
        threshold=args.threshold,
    )

    net_added = sum(x[2] for x in added)
    net_removed = sum(x[2] for x in removed)
    net_changed = sum(x[4] for x in changed)

    print(f"Added:   {len(added):>4} symbols ({net_added:+d} B)")
    print(f"Removed: {len(removed):>4} symbols ({net_removed:+d} B)")
    print(f"Changed: {len(changed):>4} symbols ({net_changed:+d} B)")
    print("(Note: Symbol sums omit inter-symbol padding and alignment gaps)")

    print_symbol_table(
        "Changed Symbols",
        changed,
        is_delta=True,
        max_display=args.limit,
    )
    print_symbol_table(
        "Added Symbols",
        added,
        is_delta=False,
        max_display=args.limit,
    )
    print_symbol_table(
        "Removed Symbols",
        removed,
        is_delta=False,
        max_display=args.limit,
    )

    for warning in warnings:
        print(warning, file=sys.stderr)
    if warnings and args.fail_on_warn:
        sys.exit(2)


if __name__ == "__main__":
    main()
