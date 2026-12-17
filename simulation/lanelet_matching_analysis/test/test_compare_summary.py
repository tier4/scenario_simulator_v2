# Copyright 2015 TIER IV, Inc. All rights reserved.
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

"""
The aggregates in ``diff_summary.json`` must be signed where a change can go either way.

    python3 -m pytest test/test_compare_summary.py

The ``*_matched`` columns are ``uint8``, and numpy sums them into ``uint64``; subtracting two such
sums once wrapped a drop in matches around to 18446744073709477520.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from lanelet_matching_analysis import compare, writer  # noqa: E402

META = {"grid_config_sha256": "g", "run_config_sha256": "r", "map_file_sha256": "m"}


def _dump(path: Path, matched: np.ndarray) -> Path:
    count = len(matched)
    ids = np.full(count, 1, dtype=np.int64)
    zeros = np.zeros(count, dtype=np.float64)
    arrays = {
        "sample_id": np.arange(count, dtype=np.uint64),
        "grid_index": np.arange(count, dtype=np.uint64),
        "x": np.arange(count, dtype=np.float64),
        "y": zeros,
        "z": zeros,
        "yaw": zeros,
        "yaw_index": np.zeros(count, dtype=np.uint8),
        "tier": np.zeros(count, dtype=np.uint8),
    }
    for prefix in ("lw", "cz"):
        arrays.update({
            f"{prefix}_lanelet_id": ids,
            f"{prefix}_s": zeros,
            f"{prefix}_offset": zeros,
            f"{prefix}_rt_x": np.arange(count, dtype=np.float64),
            f"{prefix}_rt_y": zeros,
            f"{prefix}_lanelet_yaw": np.zeros(count, dtype=np.float32),
            f"{prefix}_matched": matched.astype(np.uint8),
            f"{prefix}_rt_ok": matched.astype(np.uint8),
        })
    return writer.write(path, "samples", arrays, META)


def _map_json(path: Path) -> Path:
    lanelet = {"id": 1, "centroid": [0.0, 0.0, 0.0], "next_ids": [], "previous_ids": []}
    path.write_text(json.dumps({"lanelets": [lanelet]}), encoding="utf-8")
    return path


@pytest.mark.parametrize("layer", ["lw", "cz"])
@pytest.mark.parametrize(
    ("old_matched", "new_matched", "expected"),
    [
        ([1, 1, 1, 1, 0], [1, 0, 0, 0, 0], -3),  # the regression: B matches fewer than A
        ([0, 0, 1, 0, 0], [1, 1, 1, 0, 0], 2),
        ([1, 0, 1, 0, 1], [1, 0, 1, 0, 1], 0),
    ],
)
def test_matched_delta_is_signed(tmp_path, layer, old_matched, new_matched, expected):
    old = _dump(tmp_path / "A" / "samples.bin", np.array(old_matched))
    new = _dump(tmp_path / "B" / "samples.bin", np.array(new_matched))
    map_json = _map_json(tmp_path / "map.json")
    out = tmp_path / "diff"

    assert compare.main([
        str(old), str(new), "--map-json", str(map_json), "--out", str(out), "--layer", layer,
    ]) == 0

    summary = json.loads((out / "diff_summary.json").read_text(encoding="utf-8"))
    delta = summary["regressions"]["matched_delta"]
    assert isinstance(delta, int)
    assert delta == expected
