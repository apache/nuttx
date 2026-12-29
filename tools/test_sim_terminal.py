#!/usr/bin/env python3
############################################################################
# tools/test_sim_terminal.py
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

"""Check that POSIX sim:nsh restores its host console on exit."""

import os
import pty
import signal
import subprocess
import sys
import termios
import time
from pathlib import Path


def check_sigterm(binary):
    """Run the simulator on a private terminal and check its exit."""
    master, slave = pty.openpty()
    try:
        original = termios.tcgetattr(slave)
        with subprocess.Popen(
            [str(binary)],
            stdin=slave,
            stdout=slave,
            stderr=slave,
            start_new_session=True,
        ) as sim:
            try:
                deadline = time.monotonic() + 5
                while os.get_blocking(slave) or (
                    termios.tcgetattr(slave)[3] & termios.ICANON
                ):
                    if sim.poll() is not None:
                        raise RuntimeError(f"simulator exited early ({sim.returncode})")
                    if time.monotonic() >= deadline:
                        raise RuntimeError(
                            "simulator did not enter nonblocking raw mode"
                        )
                    time.sleep(0.02)

                sim.terminate()
                status = sim.wait(timeout=5)
                restored = termios.tcgetattr(slave) == original
                blocking = os.get_blocking(slave)
                print(
                    f"exit={status}, terminal settings restored={restored}, "
                    f"blocking={blocking}"
                )
                return status == -signal.SIGTERM and restored and blocking
            finally:
                if sim.poll() is None:
                    sim.kill()
                    sim.wait()
                termios.tcsetattr(slave, termios.TCSANOW, original)
    finally:
        os.close(slave)
        os.close(master)


def check_redirected(binary, stdin_blocking, stdout_blocking):
    """Keep the same pipe ends as the simulator to check their flags."""
    stdin, writer = os.pipe()
    reader, stdout = os.pipe()
    try:
        os.set_blocking(stdin, stdin_blocking)
        os.set_blocking(stdout, stdout_blocking)
        os.write(writer, b"quit\n")
        sim = subprocess.run([str(binary)], stdin=stdin, stdout=stdout, timeout=5)
        modes = os.get_blocking(stdin), os.get_blocking(stdout)
        print(f"exit={sim.returncode}, stdin/stdout blocking={modes}")
        return sim.returncode == 0 and modes == (stdin_blocking, stdout_blocking)
    finally:
        for fd in (stdin, writer, reader, stdout):
            os.close(fd)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: python3 tools/test_sim_terminal.py ./nuttx")
    binary = Path(sys.argv[1]).resolve()
    results = [
        check_sigterm(binary),
        check_redirected(binary, True, False),
        check_redirected(binary, False, True),
    ]
    sys.exit(0 if all(results) else 1)
