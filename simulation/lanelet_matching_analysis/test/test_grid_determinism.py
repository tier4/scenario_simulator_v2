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
The central invariant: the grid is a pure function of the map and the ``grid:`` config.

    source <ws>/install/setup.bash
    LM_BUILD_DIR=<build-dir> python3 -m pytest test/test_grid_determinism.py

If two revisions sample different points, an A/B comparison compares nothing. Every guarantee
downstream - the hash check, the row-wise join, the diff - rests on what is asserted here.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from lanelet_matching_analysis import reader  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / "config" / "grid_config.yaml"
# The smallest map of the repository. It has elevation, and every tier has samples on it.
MAP = PACKAGE.parent / "traffic_simulator" / "test" / "map" / "slope" / "lanelet2_map.osm"


def _lm_dump() -> Path:
    for candidate in (
        Path(os.environ["LM_BUILD_DIR"]) / "lm_dump" if os.environ.get("LM_BUILD_DIR") else None,
        Path(shutil.which("lm_dump") or "/nonexistent"),
    ):
        if candidate and candidate.exists():
            return candidate
    pytest.skip("lm_dump not built; set LM_BUILD_DIR to the CMake build directory")


def _dump(tmp_path: Path, name: str, config: Path, extra: list[str] | None = None):
    out = tmp_path / name
    subprocess.run(
        [str(_lm_dump()), "--map", str(MAP), "--config", str(config), "--out", str(out),
         "--grid-only", *(extra or [])],
        check=True, capture_output=True,
    )
    return reader.read(out / "samples.bin")


INPUT_COLUMNS = ["sample_id", "grid_index", "yaw_index", "tier", "x", "y", "z", "yaw",
                 "nearest_lanelet_id", "dist_to_lanelet"]


def test_two_runs_agree_bit_for_bit(tmp_path):
    first = _dump(tmp_path, "a", CONFIG)
    second = _dump(tmp_path, "b", CONFIG)

    assert len(first) == len(second) > 0
    assert first.meta["grid_config_sha256"] == second.meta["grid_config_sha256"]
    assert np.asarray(first.records).tobytes() == np.asarray(second.records).tobytes()


def test_the_grid_ignores_how_samples_are_evaluated(tmp_path):
    """
    Changing entity/matching settings must move `run_config_sha256` and nothing else.

    This is what lets `compare.py` insist on an identical grid hash while still tolerating a
    different evaluation configuration.
    """
    variant = tmp_path / "variant.yaml"
    text = CONFIG.read_text()
    assert "matching_distance: 2.55" in text and "dimensions: {x: 4.5, y: 2.1, z: 1.8}" in text
    variant.write_text(
        text.replace("matching_distance: 2.55", "matching_distance: 1.0")
            .replace("dimensions: {x: 4.5, y: 2.1, z: 1.8}",
                     "dimensions: {x: 9.0, y: 3.4, z: 2.6}")
    )

    baseline = _dump(tmp_path, "base", CONFIG)
    perturbed = _dump(tmp_path, "perturbed", variant)

    assert baseline.meta["grid_config_sha256"] == perturbed.meta["grid_config_sha256"]
    assert baseline.meta["run_config_sha256"] != perturbed.meta["run_config_sha256"]
    for column in INPUT_COLUMNS:
        np.testing.assert_array_equal(
            np.asarray(baseline.records[column]), np.asarray(perturbed.records[column]),
            err_msg=f"'{column}' moved when only the evaluation settings changed",
        )


def test_the_grid_config_hash_ignores_formatting_but_not_values(tmp_path):
    reformatted = tmp_path / "reformatted.yaml"
    reformatted.write_text(
        CONFIG.read_text().replace("origin: {x: 0.0, y: 0.0}", "origin:\n    x: 0.0\n    y: 0.0")
    )
    moved = tmp_path / "moved.yaml"
    moved.write_text(CONFIG.read_text().replace("origin: {x: 0.0, y: 0.0}",
                                                "origin: {x: 0.125, y: 0.0}"))

    baseline = _dump(tmp_path, "h0", CONFIG)
    assert _dump(tmp_path, "h1", reformatted).meta["grid_config_sha256"] == \
        baseline.meta["grid_config_sha256"], "reformatting the YAML must not change the hash"
    assert _dump(tmp_path, "h2", moved).meta["grid_config_sha256"] != \
        baseline.meta["grid_config_sha256"], "moving the lattice origin must change the hash"


def test_shards_reconstruct_the_unsharded_grid(tmp_path):
    whole = _dump(tmp_path, "whole", CONFIG)

    out = tmp_path / "sharded"
    for shard in range(4):
        subprocess.run(
            [str(_lm_dump()), "--map", str(MAP), "--config", str(CONFIG),
             "--out", str(out), "--grid-only", "--shard", f"{shard}/4"],
            check=True, capture_output=True,
        )

    assert np.asarray(reader.read_dump(out).records).tobytes() == \
        np.asarray(whole.records).tobytes()


def test_tiers_partition_the_samples(tmp_path):
    """Every location appears at exactly one tier, and the tiers respect their own regions."""
    dump = _dump(tmp_path, "tiers", CONFIG)
    records = np.asarray(dump.records)

    tiers = dump.meta["grid_config"]["tiers"]
    yaw_count = dump.meta["grid_config"]["yaw"]["count"]

    locations = np.stack([records["x"], records["y"]], axis=1)
    unique, counts = np.unique(locations, axis=0, return_counts=True)
    assert set(counts.tolist()) == {yaw_count}, "each location must appear once per yaw bin"
    assert len(unique) * yaw_count == len(records)

    # The distance shells must not overlap: tier t holds exactly dilation[t-1] < d <= dilation[t].
    # A distance is compared in double precision but recorded as float32, so one just beyond
    # dilation[t-1] can be recorded as dilation[t-1] itself.
    lower = -1.0
    for index, tier in enumerate(tiers):
        member = records["tier"] == index
        if not member.any():
            continue
        distance = records["dist_to_lanelet"][member]
        assert distance.min() >= np.float32(lower), f"tier {index} overlaps tier {index - 1}"
        if tier["dilation"] is not None:
            assert distance.max() <= tier["dilation"] + 1e-6
            lower = tier["dilation"]
