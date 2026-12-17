#!/usr/bin/env python3
############################################################################
# tools/test/test_nxdiag_unicode.py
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

"""Check Unicode in decoded diagnostic header arrays."""

import unittest
from io import StringIO
from unittest.mock import patch

from host_info_parse import parse_information_from_header


class DiagnosticUnicodeTest(unittest.TestCase):
    def test_keeps_unicode_and_decodes_c_escapes(self):
        header = StringIO(
            "static const char *SYSTEM_PATH[1] = {\n"
            '  "C:\\\\Données\\\\工具",\n'
            "};\n"
        )
        with patch("host_info_parse.open", return_value=header, create=True):
            result = parse_information_from_header("sysinfo.h")

        self.assertEqual(result["Host system PATH"], (r"C:\Données\工具",))


if __name__ == "__main__":
    unittest.main()
