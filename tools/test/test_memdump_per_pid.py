#!/usr/bin/env python3
############################################################################
# tools/test/test_memdump_per_pid.py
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

"""Check that memory dump grouping keeps each task's allocations."""

import unittest

from parsememdump import compare_dump_line


class MemoryDumpPidTest(unittest.TestCase):
    def test_matching_stacks_across_tasks_keep_separate_counts(self):
        entries = []
        for row in (
            " 10 32 8 1  0x2000 0x1000",
            " 11 32 8 2  0x2020 0x1000",
            " 10 32 8 3  0x2040 0x1000",
        ):
            compare_dump_line(entries, row)

        totals = {entry.pid: entry.size * entry.cnt for entry in entries}
        self.assertEqual(totals, {10: 64, 11: 32})


if __name__ == "__main__":
    unittest.main()
