#!/usr/bin/env python3
############################################################################
# tools/test_bloat.py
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

"""Unit tests for tools/bloat.py section parsers, nm parser, and
delta logic.
"""

import contextlib
import io
import os
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(__file__))
from bloat import (  # noqa: E402
    check_size_warnings,
    compute_deltas,
    main,
    parse_berkeley_sections,
    parse_nm,
    parse_sysv_sections,
    print_symbol_table,
)


class TestBloatParser(unittest.TestCase):
    """Test suite verifying robust, deterministic nm line parsing."""

    def test_standard_symbol_with_size(self):
        """Standard 4-token line: <addr> <size_hex> <type> <name>."""
        nm_data = "08000100 00000040 T my_func\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(symbols[("my_func", "T")], 64)

    def test_no_size_symbol_skipped(self):
        """Lines without explicit size (labels/markers) must be skipped."""
        nm_data = "08000200 t local_label\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(len(symbols), 0)

    def test_ambiguous_hex_type_with_spaces(self):
        """Type 'b' with multi-word name must not parse 'b' as size 11."""
        nm_data = "08000000 b foo bar\n"
        symbols = parse_nm(nm_data)
        # Should be treated as zero-size symbol and skipped
        self.assertEqual(len(symbols), 0)

    def test_demangled_name_with_spaces_and_size(self):
        """Demangled C++ name with spaces and explicit size parsed properly."""
        nm_data = "08000000 00000020 T Foo::bar(int, char)\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(symbols[("Foo::bar(int, char)", "T")], 32)

    def test_mapping_symbols_filtered(self):
        """Architecture mapping symbols ($d, $t, $a, etc.) must be filtered."""
        nm_data = (
            "08000100 00000004 d $d\n"
            "08000104 00000004 t $t\n"
            "08000108 00000004 t $t.1\n"
        )
        symbols = parse_nm(nm_data)
        self.assertEqual(len(symbols), 0)

    def test_duplicate_static_symbols_accumulated(self):
        """Static symbols sharing the same name must sum, not overwrite."""
        nm_data = "08000100 00000010 t g_lock\n" "08000200 00000020 t g_lock\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(symbols[("g_lock", "t")], 48)

    def test_clone_suffix_normalization(self):
        """Test suffix normalization across constprop, isra, part, lto_priv."""
        nm_data = (
            "08000100 00000010 t func.constprop.0\n"
            "08000200 00000020 t func.isra.1\n"
            "08000300 00000030 t func.part.2\n"
            "08000400 00000040 t func.lto_priv.3\n"
            "08000500 00000050 t func.cold.1\n"
            "08000600 00000060 t func.cold\n"
            "08000700 00000070 t func.0\n"
        )
        # Without normalization
        raw = parse_nm(nm_data, normalize=False)
        self.assertEqual(len(raw), 7)

        # With normalization: all fold into 'func'
        normalized = parse_nm(nm_data, normalize=True)
        self.assertEqual(len(normalized), 1)
        self.assertEqual(normalized[("func", "t")], 448)

    def test_demangled_clone_normalization(self):
        """Demangled clone bracketed annotations must be cleanly stripped."""
        nm_data = (
            "08000100 00000020 T Foo::bar(int) [clone .constprop.0]\n"
            "08000200 00000030 T Foo::bar(int) [clone .cold]\n"
            "08000300 00000040 T Foo::bar(int) [clone .cold.1]\n"
        )
        # Without normalization: 3 distinct symbols
        raw = parse_nm(nm_data, normalize=False)
        self.assertEqual(len(raw), 3)

        # With normalization: all fold into Foo::bar(int)
        normalized = parse_nm(nm_data, normalize=True)
        self.assertEqual(len(normalized), 1)
        expected_size = 0x20 + 0x30 + 0x40
        self.assertEqual(normalized[("Foo::bar(int)", "T")], expected_size)

    def test_compound_and_repeated_clone_normalization(self):
        """Compound suffixes and repeated demangled clones must be stripped."""
        nm_data = (
            "08000100 00000010 t func.isra.0.cold\n"
            "08000200 00000020 t func.constprop.1.isra.2.cold.3\n"
            "08000300 00000030 T Foo::bar() [clone .isra.0.cold]\n"
            "08000400 00000040 T Foo::bar() [clone .constprop.0] "
            "[clone .cold]\n"
        )
        # Without normalization: all 4 distinct symbols preserved
        raw = parse_nm(nm_data, normalize=False)
        self.assertEqual(len(raw), 4)
        self.assertIn(("func.isra.0.cold", "t"), raw)
        self.assertIn(("func.constprop.1.isra.2.cold.3", "t"), raw)
        self.assertIn(("Foo::bar() [clone .isra.0.cold]", "T"), raw)
        repeated = (
            "Foo::bar() [clone .constprop.0] [clone .cold]",
            "T",
        )
        self.assertIn(repeated, raw)

        # With normalization: fold into 'func' and 'Foo::bar()'
        normalized = parse_nm(nm_data, normalize=True)
        self.assertEqual(len(normalized), 2)
        self.assertEqual(normalized[("func", "t")], 0x10 + 0x20)
        self.assertEqual(normalized[("Foo::bar()", "T")], 0x30 + 0x40)

    def test_undefined_symbols_ignored(self):
        """Undefined symbols ('U') must be excluded even if size is present."""
        nm_data = (
            "         U memcpy\n"
            "00000000 U strlen\n"
            "00000000 00000020 U undef_sized\n"
        )
        symbols = parse_nm(nm_data)
        self.assertEqual(len(symbols), 0)

    def test_unique_global_symbol_retained(self):
        """Defined unique global symbols ('u') must be retained."""
        nm_data = "08000100 00000020 u object\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(symbols[("object", "u")], 32)

    def test_zero_size_explicit_skipped(self):
        """Explicit size 0 must be skipped."""
        nm_data = "08000000 00000000 T _start\n"
        symbols = parse_nm(nm_data)
        self.assertEqual(len(symbols), 0)

    def test_real_elf_fixture_slice(self):
        """Test parsing representative sample lines from an ARM target."""
        nm_fixture = (
            "08008e98 0000013c t file_vioctl\n"
            "200000d0 00000020 d g_version\n"
            "08009dac 0000004c T inode_getpath\n"
            "0800b704 00000048 T strlcat\n"
        )
        symbols = parse_nm(nm_fixture)
        self.assertEqual(symbols[("file_vioctl", "t")], 316)
        self.assertEqual(symbols[("g_version", "d")], 32)
        self.assertEqual(symbols[("inode_getpath", "T")], 76)
        self.assertEqual(symbols[("strlcat", "T")], 72)

    def test_parse_berkeley_sections(self):
        """Test parsing Berkeley format size output."""
        size_out = (
            "   text\t   data\t    bss\t    dec\t    hex\tfilename\n"
            "  53176\t    336\t   3136\t  56648\t   dd48\tnuttx\n"
        )
        text, data, bss = parse_berkeley_sections(size_out)
        self.assertEqual((text, data, bss), (53176, 336, 3136))

    def test_parse_sysv_sections(self):
        """Test parsing System V format size -A output."""
        sysv_out = (
            "build 12 old.elf  :\n"
            "section               size         addr\n"
            ".text                53168   0x08000000\n"
            ".data                  336   0x20000000\n"
            ".bss                  3136   0x20000150\n"
            ".note.gnu.build-id       36   0x0800d1b0\n"
            ".comment                48            0\n"
            ".debug_info           1024            0\n"
            ".zdebug_info           512            0\n"
            "Total                58260\n"
        )
        sections = parse_sysv_sections(sysv_out)
        expected = {
            ".text": 53168,
            ".data": 336,
            ".bss": 3136,
            ".note.gnu.build-id": 36,
        }
        self.assertEqual(sections, expected)

    def test_compute_deltas(self):
        """Test delta computation including added, removed, changed."""
        s_old = {
            ("foo", "t"): 100,
            ("bar", "t"): 50,
            ("same", "t"): 30,
        }
        s_new = {
            ("foo", "t"): 120,
            ("same", "t"): 30,
            ("baz", "t"): 40,
        }
        added, removed, changed = compute_deltas(s_old, s_new, threshold=0)
        self.assertEqual(added, [("baz", "t", 40)])
        self.assertEqual(removed, [("bar", "t", -50)])
        self.assertEqual(changed, [("foo", "t", 100, 120, 20)])

    def test_compute_deltas_with_threshold(self):
        """Test that threshold filters out smaller symbol deltas."""
        s_old = {("small", "t"): 10, ("big", "t"): 100}
        s_new = {("small", "t"): 12, ("big", "t"): 150}
        added, removed, changed = compute_deltas(s_old, s_new, threshold=10)
        self.assertEqual(len(changed), 1)
        self.assertEqual(changed[0][0], "big")
        self.assertEqual(changed[0][4], 50)

    def test_print_symbol_table_formatting(self):
        """Test table formatting and omitted entry calculation."""
        items = [
            ("func_a", "T", 100, 150, 50),
            ("func_b", "T", 200, 220, 20),
            ("func_c", "T", 300, 310, 10),
        ]
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            print_symbol_table(
                "Changed Symbols",
                items,
                is_delta=True,
                max_display=2,
            )
        out = buf.getvalue()
        self.assertIn("func_a", out)
        self.assertIn("func_b", out)
        self.assertNotIn("func_c", out)
        self.assertIn("... and 1 more entries (net: +10 B)", out)

    def test_print_symbol_table_limit_zero(self):
        """Limit 0 must suppress the table completely."""
        items = [("func_a", "T", 100)]
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            print_symbol_table("Added Symbols", items, max_display=0)
        self.assertEqual(buf.getvalue(), "")

    @patch("bloat.get_symbols", return_value=None)
    @patch("bloat.get_berkeley_sections", side_effect=[(100, 20, 8), (110, 30, 8)])
    def test_stripped_binary_still_enforces_flash_budget(self, _sizes, _symbols):
        """Missing symbols must not disable section size checks."""
        argv = [
            "bloat.py",
            "--warn-flash",
            "16",
            "--fail-on-warn",
            __file__,
            __file__,
        ]
        stderr = io.StringIO()
        with patch.object(sys, "argv", argv), contextlib.redirect_stdout(io.StringIO()):
            with contextlib.redirect_stderr(stderr), self.assertRaises(
                SystemExit
            ) as exit_code:
                main()
        self.assertEqual(exit_code.exception.code, 2)
        self.assertIn("Flash (text+data) increased by +20 B", stderr.getvalue())

    def test_check_size_warnings_under_threshold(self):
        """No warnings when Flash and RAM deltas are within thresholds."""
        warnings = check_size_warnings(100, -16, warn_flash=256, warn_ram=64)
        self.assertEqual(warnings, [])

    def test_check_size_warnings_exceeded(self):
        """Warn when Flash or RAM growth exceeds configured thresholds."""
        warnings = check_size_warnings(512, 128, warn_flash=256, warn_ram=64)
        self.assertEqual(len(warnings), 2)
        self.assertIn("Flash (text+data) increased by +512 B", warnings[0])
        self.assertIn("RAM (data+bss) increased by +128 B", warnings[1])


if __name__ == "__main__":
    unittest.main()
