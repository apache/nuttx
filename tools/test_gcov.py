#!/usr/bin/env python3
############################################################################
# tools/test_gcov.py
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

"""Regression tests for the gcov data staging step."""

import tempfile
import unittest
from pathlib import Path

from gcov import copy_files_with_suffix


class CopyCoverageNotesTest(unittest.TestCase):
    def test_sibling_with_output_prefix_is_copied(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)
            target = source / "data"
            target.mkdir()
            (target / "already.gcno").touch()
            sibling = source / "data-build"
            sibling.mkdir()
            (sibling / "module.gcno").write_bytes(b"notes")

            copy_files_with_suffix(".gcno", str(source), str(target))

            copied = target / "data-build" / "module.gcno"
            self.assertTrue(copied.is_file())
            self.assertEqual(copied.read_bytes(), b"notes")
            self.assertFalse((target / "data").exists())


if __name__ == "__main__":
    unittest.main()
