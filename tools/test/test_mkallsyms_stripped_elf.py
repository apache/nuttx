#!/usr/bin/env python3
############################################################################
# tools/test/test_mkallsyms_stripped_elf.py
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

"""Check symbol generation when a stripped ELF has no static table."""

import importlib
import sys
import unittest
from io import StringIO
from types import SimpleNamespace
from unittest.mock import patch


class StrippedElfTest(unittest.TestCase):
    def test_sections_without_symtab_yield_sentinel_table(self):
        modules = {
            "elftools": SimpleNamespace(__version__="fixture"),
            "elftools.elf.elffile": SimpleNamespace(ELFFile=None),
            "elftools.elf.sections": SimpleNamespace(SymbolTableSection=type),
            "cxxfilt": SimpleNamespace(),
        }
        with patch.dict(sys.modules, modules):
            tool = importlib.import_module("mkallsyms")
        output = StringIO()
        symbols = tool.SymbolTables.__new__(tool.SymbolTables)
        symbols.elffile = SimpleNamespace(
            num_sections=lambda: 2, iter_sections=lambda: iter((object(), object()))
        )
        symbols.output = output
        symbols.symbol_list = []
        symbols.max_address = 0

        symbols.parse_symbol()
        symbols.print_symbol_tables()

        self.assertEqual(symbols.symbol_list, [])
        self.assertIn("g_nallsyms = 0 + 2", output.getvalue())


if __name__ == "__main__":
    unittest.main()
