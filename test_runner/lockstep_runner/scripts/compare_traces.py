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
"""Compare the traces of two lockstep_runner runs bit for bit.

    compare_traces.py <run a>/lockstep_trace.txt <run b>/lockstep_trace.txt

A trace line is `<tag> <scenario ns> <values...>`: F the ego after a frame (x y z yaw vx vy yaw_rate ax
steer, in %a), O the objects handed to the planner (stamp, count), P a planner cycle (solver status and
fingerprints of the raw and the optimized trajectory, empty when the cycle was skipped), C a control
command (acceleration, steering), S a traffic signal message (group count). Prints whether the control commands and the ego trajectory are the
same, and where the runs first part: the first line that differs, the stage it belongs to, and how
far apart the values are from there on. Exit code 0 when the traces are identical.
"""
from __future__ import annotations

import sys

STAGES = {"F": "SSv2 frame (ego)", "O": "recorded objects", "S": "recorded signals", "P": "planner", "C": "controller", "G": "gate pause"}
FIELDS = {"F": ["x", "y", "z", "yaw", "vx", "vy", "yaw_rate", "ax", "steer"], "C": ["acc", "steer"]}


def read(path: str) -> list[list[str]]:
    with open(path) as f:
        return [line.split() for line in f if line.strip()]


def numbers(line: list[str]) -> list[float]:
    return [float.fromhex(v) for v in line[2:]]


def series(lines: list[list[str]], tag: str) -> list[list[str]]:
    return [line for line in lines if line[0] == tag]


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    a, b = read(argv[1]), read(argv[2])
    for tag, what in (("C", "control_cmd"), ("F", "ego trajectory")):
        sa, sb = series(a, tag), series(b, tag)
        same = sa == sb
        print(f"{what}: {'identical' if same else 'DIFFERENT'} ({len(sa)} / {len(sb)} lines)")
    if a == b:
        print("traces identical")
        return 0
    first = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
    if first == min(len(a), len(b)):
        print(f"one trace is a prefix of the other; they part at line {first + 1} (lengths {len(a)} / {len(b)})")
        return 1
    x, y = a[first], b[first]
    print(f"first difference at line {first + 1}: t={x[1]} ns ({int(x[1]) * 1e-9:.3f} s), stage {STAGES.get(x[0], x[0])}")
    print(f"  a: {' '.join(x)}")
    print(f"  b: {' '.join(y)}")
    if x[0] == y[0] and x[0] in FIELDS and x[1] == y[1]:
        names = FIELDS[x[0]]
        delta = [abs(p - q) for p, q in zip(numbers(x), numbers(y))]
        print("  |a-b|: " + ", ".join(f"{n} {d:.3g}" for n, d in zip(names, delta) if d))
    # How far apart the ego and the commands drift from there on.
    for tag in ("F", "C"):
        sa = {line[1]: numbers(line) for line in series(a[first:], tag)}
        sb = {line[1]: numbers(line) for line in series(b[first:], tag)}
        common = sorted(set(sa) & set(sb), key=int)
        if not common:
            continue
        worst = [max(abs(p - q) for p, q in zip(sa[t], sb[t])) if sa[t] else 0.0 for t in common]
        i = max(range(len(common)), key=worst.__getitem__)
        print(f"  {STAGES[tag]}: max |a-b| over a field {worst[i]:.3g} at t={int(common[i]) * 1e-9:.3f} s")
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
