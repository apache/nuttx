#!/usr/bin/env python3
############################################################################
# tools/test/test_mkfsdata.py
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


"""Tests of mkfsdata.py: its output is converted back and compared."""

import gzip
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1] / "mkfsdata.py"

# The output for a directory with only a.txt, which has "hi\n"

FSDATA = """\
#include "netutils/httpd.h"

#ifndef NULL
  #define NULL 0
#endif

static const unsigned char data_a_txt[] =
{
  /* /a.txt */

  0x2f, 0x61, 0x2e, 0x74, 0x78, 0x74, 0x00,
  0x68, 0x69, 0x0a,\x20
};

const struct httpd_fsdata_file g_httpdfs_root[] =
    {{NULL, data_a_txt, data_a_txt + 7, sizeof(data_a_txt) - 7}};

const int g_httpd_numfiles = 1;
"""


class MkfsdataTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.dir = Path(directory.name)
        self.out = self.dir / "out.inc"

    def run_tool(self, *args):
        return subprocess.run(
            [sys.executable, str(TOOL), "-o", str(self.out), *map(str, args)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
        )

    def convert(self, data, *args):
        """Convert data with --inc, and return the bytes of the output"""
        source = self.dir / "source.bin"
        source.write_bytes(data)
        result = self.run_tool("--inc", source, *args)
        self.assertEqual(result.returncode, 0, result.stderr)

        text = self.out.read_text()
        self.assertRegex(text, r"\A0x[0-9a-f]{2}(,\s0x[0-9a-f]{2})*\n\Z")
        self.assertLessEqual(max(map(len, text.splitlines())), 78)
        return bytes(int(ch, 16) for ch in re.findall(r"0x(..)", text))

    def test_inc(self):
        every_byte = bytes(range(256))
        for data in (b"\0", b"x" * 11, b"x" * 12, b"x" * 13, every_byte):
            with self.subTest(size=len(data)):
                self.assertEqual(self.convert(data), data)

    def test_inc_gzip(self):
        data = b"<p>The same text</p>\n" * 100
        first = self.convert(data, "--gzip")
        self.assertLess(len(first), len(data))
        self.assertEqual(gzip.decompress(first), data)

        # No time in the header: the same file gives the same firmware

        self.assertEqual(first[4:8], bytes(4))
        self.assertEqual(self.convert(data, "--gzip"), first)

    def test_errors(self):
        empty = self.dir / "empty"
        empty.touch()
        for args in (
            ("--inc", empty),
            ("--inc", empty, "--gzip"),
            ("--inc", self.dir / "missing"),
            ("--gzip",),
        ):
            with self.subTest(args=args):
                self.assertNotEqual(self.run_tool(*args).returncode, 0)
                self.assertFalse(self.out.exists())

    def test_directory(self):
        site = self.dir / "site"
        site.mkdir()
        (site / "a.txt").write_bytes(b"hi\n")

        self.assertEqual(self.run_tool("-d", site).returncode, 0)
        self.assertEqual(self.out.read_text(), FSDATA)

        self.assertEqual(self.run_tool("-d", site, "--add-progmem").returncode, 0)
        self.assertEqual(
            self.out.read_text(), FSDATA.replace("[] =\n{", "[] PROGMEM =\n{")
        )


if __name__ == "__main__":
    unittest.main()
