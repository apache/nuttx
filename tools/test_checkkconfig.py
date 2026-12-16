#!/usr/bin/env python3
############################################################################
# tools/test_checkkconfig.py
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

"""Regression tests for parsing defconfig diffs."""

import difflib
import importlib
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


class ParseDiffTest(unittest.TestCase):
    def test_assignment_moved_above_its_old_location_stays_enabled(self):
        middle = [f"CONFIG_OPTION_{i}=y\n" for i in range(12)]
        before = middle + ["CONFIG_MOVED=y\n", "CONFIG_REMOVED=y\n"]
        after = ["CONFIG_MOVED=y\n"] + middle
        diff = "".join(difflib.unified_diff(before, after))
        self.assertLess(diff.index("+CONFIG_MOVED"), diff.index("-CONFIG_MOVED"))

        # Parsing a diff needs neither a configured tree nor kconfiglib.
        with patch.dict(sys.modules, {"kconfiglib": SimpleNamespace(Kconfig=None)}):
            with patch("os.chdir"):
                parse_diff = importlib.import_module("checkkconfig").parse_diff

        with tempfile.TemporaryDirectory() as directory:
            diff_file = Path(directory) / "defconfig.diff"
            diff_file.write_text(diff, encoding="utf-8")
            self.assertEqual(parse_diff(diff_file), {"MOVED": "y", "REMOVED": "n"})


if __name__ == "__main__":
    unittest.main()
