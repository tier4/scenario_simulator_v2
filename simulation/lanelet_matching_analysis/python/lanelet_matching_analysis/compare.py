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
Compare two lane-matching dumps and classify every sample.

    python3 -m lanelet_matching_analysis.compare <old> <new> --map-json <dir> --out <dir>

Writes ``diff.bin`` (full per-sample detail, readable with ``reader.py``) and
``diff_summary.json`` (aggregates only, what the CI report is made from).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from . import topology as topology_module
from . import writer
from .reader import Dump, read_dump

STATUS_NAMES = [
    "SAME",
    "SHIFTED",
    "ADJACENT",
    "DISTANT",
    "NEWLY_MATCHED",
    "NEWLY_UNMATCHED",
    "BOTH_UNMATCHED",
]
SAME, SHIFTED, ADJACENT, DISTANT, NEWLY_MATCHED, NEWLY_UNMATCHED, BOTH_UNMATCHED = range(7)


# Recorded for both sides of a diff, so it says what it compares.
REVISION_KEYS = ("git_sha", "git_dirty", "run_config_sha256", "use_custom_centerline",
                 "timestamp_utc")


def changed_mask(status: np.ndarray) -> np.ndarray:
    """
    Select the samples that differ between the two runs.

    BOTH_UNMATCHED is not a change: neither run produced a match, so there is nothing to
    report. On a typical map it is the single largest bucket, because the +-45 degree yaw gate
    leaves roughly half the yaw bins unmatched everywhere.
    """
    return (status != SAME) & (status != BOTH_UNMATCHED)


def _require_same(old: Dump, new: Dump, allow_run_config_mismatch: bool) -> None:
    for key, label in (
        ("grid_config_sha256", "grid configuration"),
        ("map_file_sha256", "map file"),
    ):
        if old.meta.get(key) != new.meta.get(key):
            raise SystemExit(
                f"refusing to compare: {label} differs ({key})\n"
                f"  old: {old.meta.get(key)}\n  new: {new.meta.get(key)}\n"
                "The two runs did not sample the same points, so there is nothing to compare."
            )

    if old.meta.get("run_config_sha256") != new.meta.get("run_config_sha256"):
        message = (
            "warning: run_config_sha256 differs - the samples were evaluated with different "
            "entity/matching settings, so differences may reflect the configuration rather than "
            "the code."
        )
        if not allow_run_config_mismatch:
            raise SystemExit(
                message.replace("warning:", "refusing to compare:")
                + "\nPass --allow-run-config-mismatch if that is intended."
            )
        print(message, file=sys.stderr)

    if len(old) != len(new):
        raise SystemExit(f"refusing to compare: {len(old)} vs {len(new)} samples")


def _verify_grid_identical(old: np.ndarray, new: np.ndarray) -> None:
    """
    Check the recorded inputs really do line up, rather than trusting the hash alone.

    The hash proves the two runs were *configured* the same; this proves they *behaved* the same.
    Recording the inputs in every row is what makes this check possible at all.
    """
    for column in ("sample_id", "tier"):
        if not np.array_equal(old[column], new[column]):
            raise SystemExit(f"refusing to compare: '{column}' differs between the two dumps")
    for column in ("x", "y", "z", "yaw"):
        if not np.allclose(old[column], new[column], rtol=0.0, atol=1e-9):
            worst = int(np.argmax(np.abs(old[column] - new[column])))
            raise SystemExit(
                f"refusing to compare: input column '{column}' differs, worst at sample_id "
                f"{old['sample_id'][worst]} ({old[column][worst]} vs {new[column][worst]})"
            )


def classify(
    old: np.ndarray,
    new: np.ndarray,
    topology: topology_module.Topology,
    prefix: str,
    position_tolerance: float,
    adjacent_hops: int,
) -> dict[str, np.ndarray]:
    matched_old = old[f"{prefix}_matched"].astype(bool)
    matched_new = new[f"{prefix}_matched"].astype(bool)
    id_old = old[f"{prefix}_lanelet_id"].astype(np.int64)
    id_new = new[f"{prefix}_lanelet_id"].astype(np.int64)

    d_s = (new[f"{prefix}_s"] - old[f"{prefix}_s"]).astype(np.float32)
    d_offset = (new[f"{prefix}_offset"] - old[f"{prefix}_offset"]).astype(np.float32)
    d_norm = np.hypot(d_s, d_offset).astype(np.float32)
    # Only meaningful while the lanelet is unchanged: s is measured along a different curve once
    # the match moves to another lanelet.
    d_s[id_old != id_new] = np.nan
    d_offset[id_old != id_new] = np.nan
    d_norm[id_old != id_new] = np.nan

    status = np.full(len(old), SAME, dtype=np.uint8)
    status[~matched_old & ~matched_new] = BOTH_UNMATCHED
    status[~matched_old & matched_new] = NEWLY_MATCHED
    status[matched_old & ~matched_new] = NEWLY_UNMATCHED

    both = matched_old & matched_new
    same_lanelet = both & (id_old == id_new)
    moved = (np.abs(d_s) > position_tolerance) | (np.abs(d_offset) > position_tolerance)
    status[same_lanelet & moved] = SHIFTED

    # Hop counts are resolved once per distinct (old, new) pair: there are only a handful of
    # distinct transitions even when millions of samples change.
    hops = np.zeros(len(old), dtype=np.int8)
    centroid_distance = np.zeros(len(old), dtype=np.float32)
    changed = both & (id_old != id_new)
    if changed.any():
        pairs = np.unique(np.stack([id_old[changed], id_new[changed]], axis=1), axis=0)
        hop_of = {(int(a), int(b)): topology.hops(a, b) for a, b in pairs}
        distance_of = {(int(a), int(b)): topology.centroid_distance(a, b) for a, b in pairs}
        keys = list(zip(id_old[changed].tolist(), id_new[changed].tolist()))
        hops[changed] = np.array([hop_of[k] for k in keys], dtype=np.int8)
        centroid_distance[changed] = np.array([distance_of[k] for k in keys], dtype=np.float32)
        is_adjacent = (hops[changed] >= 0) & (hops[changed] <= adjacent_hops)
        changed_indices = np.flatnonzero(changed)
        status[changed_indices[is_adjacent]] = ADJACENT
        status[changed_indices[~is_adjacent]] = DISTANT

    return {
        "status": status,
        "old_lanelet_id": id_old,
        "new_lanelet_id": id_new,
        "d_s": d_s,
        "d_offset": d_offset,
        "d_norm": d_norm,
        "graph_hops": hops,
        "centroid_dist": centroid_distance,
    }


def _stages(records: np.ndarray, topology: topology_module.Topology, prefix: str) -> np.ndarray:
    if "bbox_cand_count" not in records.dtype.names:
        return np.zeros(len(records), dtype=np.uint8)
    matched = records[f"{prefix}_lanelet_id"].astype(np.int64)
    candidate = records["bbox_cand0_id"].astype(np.int64)
    count = records["bbox_cand_count"].astype(np.int64)
    keys = np.stack([matched, candidate, count], axis=1)
    unique, inverse = np.unique(keys, axis=0, return_inverse=True)
    table = np.array(
        [topology.stage_of(int(m), int(c), int(n)) for m, c, n in unique], dtype=np.uint8
    )
    return table[inverse]


def _lane_yaw(records: np.ndarray, prefix: str) -> np.ndarray:
    """
    Bearing of the matched lanelet's centerline, in the map frame.

    `LaneletPose.rpy.z` is the entity's rotation *relative to* the centerline, so the centerline's
    own bearing is the sample's yaw minus that. Recording it is what lets a reader see why a
    heading matched at all: `toLaneletPose` rejects anything more than 45 degrees off the
    centerline (`lanelet_wrapper/pose.cpp:97-103`), and without the lane direction that gate is
    invisible.
    """
    lane_yaw = (records["yaw"] - records[f"{prefix}_lanelet_yaw"]).astype(np.float32)
    lane_yaw = np.arctan2(np.sin(lane_yaw), np.cos(lane_yaw)).astype(np.float32)
    lane_yaw[records[f"{prefix}_matched"] == 0] = np.nan
    return lane_yaw


def _round_trip_vector(records: np.ndarray, prefix: str) -> tuple[np.ndarray, np.ndarray]:
    """
    Return the round trip as a displacement, not just its length.

    `toMapPose(toLaneletPose(p)) - p` says where the matching believes the entity is versus where
    it actually was put. Keeping the components means a reader can see the *direction* the answer
    is wrong in. It runs mostly along the lane: `toLaneletPose` measures `offset` along the
    entity's lateral axis, while `toMapPose` applies it along the lane's.
    """
    dx = (records[f"{prefix}_rt_x"] - records["x"]).astype(np.float32)
    dy = (records[f"{prefix}_rt_y"] - records["y"]).astype(np.float32)
    invalid = records[f"{prefix}_matched"] == 0
    if f"{prefix}_rt_ok" in records.dtype.names:
        invalid = invalid | (records[f"{prefix}_rt_ok"] == 0)
    dx[invalid] = np.nan
    dy[invalid] = np.nan
    return dx, dy


def _quantiles(values: np.ndarray) -> dict:
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return {"p50": None, "p95": None, "p99": None, "max": None}
    return {
        "p50": float(np.percentile(finite, 50)),
        "p95": float(np.percentile(finite, 95)),
        "p99": float(np.percentile(finite, 99)),
        "max": float(finite.max()),
    }


def _counts(status: np.ndarray) -> dict:
    return {name: int((status == index).sum()) for index, name in enumerate(STATUS_NAMES)}


def _top_transitions(old: np.ndarray, fields: dict[str, np.ndarray], changed: np.ndarray,
                     limit: int) -> list[dict]:
    """Aggregate the changed samples per ``(old_id -> new_id)`` transition, largest first."""
    if not changed.any():
        return []
    old_ids, new_ids, status = fields["old_lanelet_id"], fields["new_lanelet_id"], fields["status"]
    pairs, counts = np.unique(
        np.stack([old_ids[changed], new_ids[changed]], axis=1), axis=0, return_counts=True
    )
    transitions = []
    for index in np.argsort(-counts)[:limit]:
        old_id, new_id = int(pairs[index][0]), int(pairs[index][1])
        member = changed & (old_ids == old_id) & (new_ids == new_id)
        d_norm = fields["d_norm"][member]
        finite = d_norm[np.isfinite(d_norm)]
        transitions.append({
            "old_id": old_id,
            "new_id": new_id,
            "count": int(counts[index]),
            "centroid": [float(old["x"][member].mean()), float(old["y"][member].mean()),
                         float(old["z"][member].mean())],
            "tiers": sorted({int(t) for t in old["tier"][member]}),
            "statuses": sorted({STATUS_NAMES[int(s)] for s in status[member]}),
            "max_d_norm": float(finite.max()) if finite.size else None,
        })
    return transitions


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="lanelet_matching_analysis.compare")
    parser.add_argument("old", help="baseline dump: a samples.bin or a sharded output directory")
    parser.add_argument("new", help="candidate dump")
    parser.add_argument("--map-json", required=True, help="map.json (or the directory holding it)")
    parser.add_argument("--out", required=True, help="output directory")
    parser.add_argument(
        "--layer",
        choices=("lw", "cz"),
        default="lw",
        help="which recorded layer drives the classification: lw = lanelet_wrapper (raw), "
        "cz = canonicalized (production path). Default lw.",
    )
    parser.add_argument("--position-tolerance", type=float, default=0.05,
                        help="|d_s| and |d_offset| below this count as SAME [m]")
    parser.add_argument("--adjacent-hops", type=int, default=1,
                        help="lanelet changes within this many hops are ADJACENT, "
                        "beyond are DISTANT")
    parser.add_argument("--max-hops", type=int, default=3, help="BFS cut-off for graph_hops")
    parser.add_argument("--allow-run-config-mismatch", action="store_true")
    parser.add_argument("--top-clusters", type=int, default=50)
    arguments = parser.parse_args(argv)

    old_dump, new_dump = read_dump(arguments.old), read_dump(arguments.new)
    _require_same(old_dump, new_dump, arguments.allow_run_config_mismatch)

    old = np.asarray(old_dump.records)
    new = np.asarray(new_dump.records)
    _verify_grid_identical(old, new)

    prefix = arguments.layer
    for dump, label in ((old_dump, "old"), (new_dump, "new")):
        if not dump.has(f"{prefix}_matched", f"{prefix}_lanelet_id"):
            raise SystemExit(f"the {label} dump does not contain the '{prefix}' layer")

    topology = topology_module.load(arguments.map_json, max_hops=arguments.max_hops)

    fields = classify(
        old, new, topology, prefix, arguments.position_tolerance, arguments.adjacent_hops
    )

    rt_dx_old, rt_dy_old = _round_trip_vector(old, prefix)
    rt_dx_new, rt_dy_new = _round_trip_vector(new, prefix)
    rt_old = np.hypot(rt_dx_old, rt_dy_old).astype(np.float32)
    rt_new = np.hypot(rt_dx_new, rt_dy_new).astype(np.float32)
    d_rt = np.hypot(
        new[f"{prefix}_rt_x"] - old[f"{prefix}_rt_x"],
        new[f"{prefix}_rt_y"] - old[f"{prefix}_rt_y"],
    ).astype(np.float32)
    d_rt[(old[f"{prefix}_matched"] == 0) | (new[f"{prefix}_matched"] == 0)] = np.nan

    arrays = {
        "sample_id": old["sample_id"].astype(np.uint64),
        "x": old["x"].astype(np.float64),
        "y": old["y"].astype(np.float64),
        "z": old["z"].astype(np.float64),
        "yaw": old["yaw"].astype(np.float64),
        "old_lanelet_id": fields["old_lanelet_id"],
        "new_lanelet_id": fields["new_lanelet_id"],
        "d_s": fields["d_s"],
        "d_offset": fields["d_offset"],
        "d_norm": fields["d_norm"],
        "centroid_dist": fields["centroid_dist"],
        "d_rt": d_rt,
        "rt_err_old": rt_old,
        "rt_err_new": rt_new,
        "rt_dx_old": rt_dx_old,
        "rt_dy_old": rt_dy_old,
        "rt_dx_new": rt_dx_new,
        "rt_dy_new": rt_dy_new,
        "lane_yaw_old": _lane_yaw(old, prefix),
        "lane_yaw_new": _lane_yaw(new, prefix),
        "graph_hops": fields["graph_hops"],
        "tier": old["tier"].astype(np.uint8),
        "yaw_index": old["yaw_index"].astype(np.uint8),
        "status": fields["status"],
        "stage_old": _stages(old, topology, prefix),
        "stage_new": _stages(new, topology, prefix),
    }

    status = fields["status"]
    changed = changed_mask(status)
    transitions = _top_transitions(old, fields, changed, arguments.top_clusters)

    summary = {
        "schema_version": 1,
        "layer": prefix,
        "thresholds": {
            "position_tolerance": arguments.position_tolerance,
            "adjacent_hops": arguments.adjacent_hops,
            "max_hops": arguments.max_hops,
        },
        "grid_config_sha256": old_dump.meta.get("grid_config_sha256"),
        "map_file_sha256": old_dump.meta.get("map_file_sha256"),
        "map_path": old_dump.meta.get("map_path"),
        "old": {key: old_dump.meta.get(key) for key in REVISION_KEYS},
        "new": {key: new_dump.meta.get(key) for key in REVISION_KEYS},
        "totals": {"samples": int(len(old)), "changed": int(changed.sum()), **_counts(status)},
        "by_tier": {
            str(tier): {"samples": int((old["tier"] == tier).sum()),
                        **_counts(status[old["tier"] == tier])}
            for tier in sorted({int(t) for t in old["tier"]})
        },
        "quantiles": {
            "d_norm": _quantiles(fields["d_norm"]),
            "d_rt": _quantiles(d_rt),
            "rt_err_old": _quantiles(rt_old),
            "rt_err_new": _quantiles(rt_new),
        },
        "regressions": {
            # Baseline-free: the round trip got worse regardless of whether the lanelet changed.
            "rt_err_worsened_count": int(np.sum(np.nan_to_num(rt_new, nan=0.0)
                                                > np.nan_to_num(rt_old, nan=0.0) + 1e-6)),
            # `*_matched` is a uint8 column and np.sum of it is uint64, so the difference must be
            # taken in a signed type or a drop in matches wraps around to ~1.8e19.
            "matched_delta": int(np.sum(new[f"{prefix}_matched"], dtype=np.int64))
            - int(np.sum(old[f"{prefix}_matched"], dtype=np.int64)),
        },
        "top_clusters": transitions,
    }

    out = Path(arguments.out)
    out.mkdir(parents=True, exist_ok=True)

    writer.write(out / "diff.bin", "diff", arrays, {
        "tool": "compare.py",
        "layer": prefix,
        "thresholds": summary["thresholds"],
        "status_names": STATUS_NAMES,
        "grid_config_sha256": summary["grid_config_sha256"],
        # Carried across so a reader knows the tier pitches without the original config.
        "grid_config": old_dump.meta.get("grid_config"),
        "map_file_sha256": summary["map_file_sha256"],
        "map_path": summary["map_path"],
        "old": summary["old"],
        "new": summary["new"],
    })
    (out / "diff_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(f"wrote {out / 'diff.bin'} and {out / 'diff_summary.json'}")
    for name in STATUS_NAMES:
        print(f"  {name:<16} {summary['totals'][name]:>10}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
