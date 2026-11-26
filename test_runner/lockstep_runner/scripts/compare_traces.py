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
command (acceleration, steering), S a traffic signal message (group count), R the predicted objects
(fingerprint), M a trajectory modifier cycle (the plugins that modified, fingerprint), L a selector
cycle, V control_validator ERRORs, X an MRM state change, G a gate pause change. Prints whether the
control commands and the ego trajectory are the same, and where the runs first part: the first line
that differs, the stage it belongs to, and how far apart the values are from there on.

The verdict (the determinism criterion): runs may part only where a known nondeterministic part acts,
and must otherwise be bit-identical. Two parts are known, neither of which a parameter can fix:
- MPPI: the first difference is an M line of a cycle in which TrajectoryMppiOptimizer modified (its
  CUDA kernel is chosen by a wall-clock benchmark, and its output varies between runs beyond that).
- OSQP: the first difference is a C line whose acceleration is equal and whose steering differs by at
  most OSQP_STEER_TOLERANCE (the MPC lateral controller's OSQP picks its adaptive rho interval from
  wall-clock solve times).
Exit code 0 when the traces are identical, 3 when they part only at MPPI or OSQP (tolerated), 1
otherwise.
"""
from __future__ import annotations

import sys

STAGES = {
    "F": "SSv2 frame (ego)",
    "O": "recorded objects",
    "S": "recorded signals",
    "R": "prediction",
    "P": "planner",
    "M": "trajectory modifier",
    "L": "trajectory selector",
    "C": "controller (gate output)",
    "V": "control_validator",
    "X": "MRM",
    "G": "gate pause",
}
OSQP_STEER_TOLERANCE = 1e-5  # rad, the first differing steering of an OSQP part
TOLERATED = 3
FIELDS = {"F": ["x", "y", "z", "yaw", "vx", "vy", "yaw_rate", "ax", "steer"], "C": ["acc", "steer"]}


def read(path: str) -> list[list[str]]:
    with open(path) as f:
        return [line.split() for line in f if line.strip()]


def numbers(line: list[str]) -> list[float]:
    return [float.fromhex(v) for v in line[2:]]


def series(lines: list[list[str]], tag: str) -> list[list[str]]:
    return [line for line in lines if line[0] == tag]


def tolerated_part(x: list[str], y: list[str]) -> str | None:
    """MPPI or OSQP when the first differing lines x and y are where that part acts, else None."""
    if x[0] != y[0] or x[1] != y[1]:
        return None
    if x[0] == "M" and any("TrajectoryMppiOptimizer" in v.split(",") for v in x[2:3] + y[2:3]):
        return "MPPI"
    if x[0] == "C":
        (acc_a, steer_a), (acc_b, steer_b) = numbers(x), numbers(y)
        if acc_a == acc_b and abs(steer_a - steer_b) <= OSQP_STEER_TOLERANCE:
            return "OSQP"
    return None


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
        print("verdict: MISMATCH")
        return 1
    x, y = a[first], b[first]
    print(f"first difference at line {first + 1}: t={x[1]} ns ({int(x[1]) * 1e-9:.3f} s), stage {STAGES.get(x[0], x[0])}")
    print(f"  a: {' '.join(x)}")
    print(f"  b: {' '.join(y)}")
    if x[0] == y[0] and x[1] == y[1]:
        # Values in %a (0x...) are numbers; fingerprints (bare hex) and text are not.
        is_number = lambda v: v.lstrip("-").startswith("0x")  # noqa: E731
        delta = []
        if len(x) == len(y) and all(is_number(v) for v in x[2:] + y[2:]):
            delta = [abs(p - q) for p, q in zip(numbers(x), numbers(y))]
        if delta:
            names = FIELDS.get(x[0], [f"v{i}" for i in range(len(delta))])
            print(f"  |a-b| on this line: max {max(delta):.3g} (" + ", ".join(f"{n} {d:.3g}" for n, d in zip(names, delta) if d) + ")")
    part = tolerated_part(x, y)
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
    if part:
        print(f"verdict: tolerated ({part}: the runs part where it acts, bit-identical before)")
        return TOLERATED
    print("verdict: MISMATCH (the runs part outside MPPI and OSQP)")
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
