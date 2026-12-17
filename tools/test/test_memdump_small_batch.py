#!/usr/bin/env python3
############################################################################
# tools/test/test_memdump_small_batch.py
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

"""Check symbolization of small memory dumps."""

import unittest
from unittest.mock import patch

from parsememdump import addr2line_db


class SmallMemoryDumpTest(unittest.TestCase):
    @patch("parsememdump.multi_thread_executer")
    def test_empty_dump_does_not_launch_symbolizer(self, execute):
        db = addr2line_db(mem=[], ncpu=8)
        self.assertFalse(db.db)
        execute.assert_not_called()

    @patch("parsememdump.multi_thread_executer", return_value="func\nmain.c:10\n")
    def test_one_address_with_many_workers(self, execute):
        db = addr2line_db(mem=["0x1234"], ncpu=8)
        self.assertEqual(db.parse("0x1234"), "func\nmain.c:10\n")
        execute.assert_called_once()


if __name__ == "__main__":
    unittest.main()
