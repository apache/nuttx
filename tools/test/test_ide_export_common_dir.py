#!/usr/bin/env python3
############################################################################
# tools/test/test_ide_export_common_dir.py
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

"""Check source grouping for IDE exports."""

import importlib
import os
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch


class CommonSourceDirectoryTest(unittest.TestCase):
    def test_shared_text_is_not_a_shared_directory(self):
        with patch.dict(sys.modules, {"lxml": SimpleNamespace(etree=None)}):
            exporter = importlib.import_module("ide_exporter")

        files = ["tree/drivers/serial.c", "tree/drivers-extra/debug.c"]
        self.assertEqual(exporter.get_common_dir(files), "tree")
        same = ["tree/drivers/a.c", "tree/drivers/b.c"]
        self.assertEqual(exporter.get_common_dir(same), os.path.join("tree", "drivers"))
        self.assertEqual(exporter.get_common_dir([]), "")


if __name__ == "__main__":
    unittest.main()
