#!/usr/bin/env python3
############################################################################
# tools/test/test_checkkconfig_disable.py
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

"""Check explicit disables in defconfig diffs."""

import importlib
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


class ExplicitDisableTest(unittest.TestCase):
    def test_added_disable_overrides_default(self):
        with patch.dict(sys.modules, {"kconfiglib": SimpleNamespace(Kconfig=None)}):
            with patch("os.chdir"):
                tool = importlib.import_module("checkkconfig")
        with tempfile.TemporaryDirectory() as directory:
            diff = Path(directory) / "defconfig.diff"
            diff.write_text(
                "@@ -1 +1,2 @@\n CONFIG_OTHER=y\n+# CONFIG_OPTION is not set\n",
                encoding="ascii",
            )
            self.assertEqual(tool.parse_diff(diff), {"OPTION": "n"})


if __name__ == "__main__":
    unittest.main()
