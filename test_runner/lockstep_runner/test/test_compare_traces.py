#!/usr/bin/env python3
# Copyright 2026 TIER IV, Inc. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The determinism verdict of compare_traces.py.   python3 test/test_compare_traces.py"""
import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import compare_traces  # noqa: E402

HEAD = ["F 0 0x1p+0 0x1p+0 0x0p+0 0x0p+0 0x1p+0 0x0p+0 0x0p+0 0x0p+0 0x0p+0", "L 0 main 1 1 abc - -"]


def run(a_lines, b_lines):
    with tempfile.TemporaryDirectory() as folder:
        paths = []
        for name, lines in (("a", a_lines), ("b", b_lines)):
            path = os.path.join(folder, name)
            with open(path, "w") as f:
                f.write("\n".join(lines) + "\n")
            paths.append(path)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = compare_traces.main(["compare_traces.py", *paths])
        return code, out.getvalue()


class Verdict(unittest.TestCase):
    def test_identical(self):
        self.assertEqual(run(HEAD, HEAD)[0], 0)

    def test_mppi_cycle_is_tolerated(self):
        code, out = run(HEAD + ["M 100 TrajectoryMppiOptimizer,ObstacleStop aa"],
                        HEAD + ["M 100 TrajectoryMppiOptimizer,ObstacleStop bb"])
        self.assertEqual(code, compare_traces.TOLERATED)
        self.assertIn("tolerated (MPPI", out)

    def test_modifier_cycle_without_mppi_is_a_mismatch(self):
        self.assertEqual(run(HEAD + ["M 100 ObstacleStop aa"], HEAD + ["M 100 ObstacleStop bb"])[0], 1)

    def test_small_steering_only_difference_is_osqp(self):
        code, out = run(HEAD + ["C 30 0x1p-2 -0x1.f65beep-3"], HEAD + ["C 30 0x1p-2 -0x1.f65be2p-3"])
        self.assertEqual(code, compare_traces.TOLERATED)
        self.assertIn("tolerated (OSQP", out)
        self.assertIn("|a-b| on this line: max 8.94e-08", out)

    def test_acceleration_difference_is_a_mismatch(self):
        self.assertEqual(run(HEAD + ["C 30 0x1p-2 0x0p+0"], HEAD + ["C 30 0x1.1p-2 0x0p+0"])[0], 1)

    def test_large_steering_difference_is_a_mismatch(self):
        self.assertEqual(run(HEAD + ["C 30 0x1p-2 0x0p+0"], HEAD + ["C 30 0x1p-2 0x1p-10"])[0], 1)

    def test_other_stage_is_a_mismatch(self):
        code, out = run(HEAD + ["R 33 aa"], HEAD + ["R 33 bb"])
        self.assertEqual(code, 1)
        self.assertIn("stage prediction", out)

    def test_fingerprints_are_not_numbers(self):
        code, out = run(HEAD + ["P 100 0 c2f3836889bf5d20 af77cca1bc2b2437"], HEAD + ["P 100 0 2bd34d5845bc08a7 d68ce5c7ff3db5d8"])
        self.assertEqual(code, 1)
        self.assertNotIn("on this line", out)

    def test_prefix_is_a_mismatch(self):
        self.assertEqual(run(HEAD + ["C 30 0x1p-2 0x0p+0"], HEAD)[0], 1)


if __name__ == "__main__":
    unittest.main()
