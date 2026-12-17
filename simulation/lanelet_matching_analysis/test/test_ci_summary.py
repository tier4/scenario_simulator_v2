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
The CI verdict must follow the summaries, and a diff must never fail the job.

    python3 -m pytest test/test_ci_summary.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from lanelet_matching_analysis import ci_summary  # noqa: E402


def _summary(root: Path, name: str, layer: str, changed: dict[str, int], delta: int = 0,
             clusters: list[dict] | None = None) -> None:
    totals = {"samples": 1000, "changed": sum(changed.values()),
              "SAME": 500, "BOTH_UNMATCHED": 400}
    totals.update({status: changed.get(status, 0) for status in ci_summary.CHANGE_COLUMNS})
    summary = {
        "layer": layer,
        "old": {"git_sha": "a" * 40, "git_dirty": False},
        "new": {"git_sha": "b" * 40, "git_dirty": False},
        "totals": totals,
        "regressions": {"matched_delta": delta},
        "top_clusters": clusters or [],
    }
    directory = root / name / layer
    directory.mkdir(parents=True)
    (directory / "diff_summary.json").write_text(json.dumps(summary), encoding="utf-8")


def _outputs(path: Path) -> dict[str, str]:
    return dict(line.split("=", 1) for line in path.read_text(encoding="utf-8").splitlines())


def test_no_change(tmp_path):
    _summary(tmp_path, "kashiwanoha_map", "lw", {})
    _summary(tmp_path, "kashiwanoha_map", "cz", {})
    github_output = tmp_path / "github_output"
    markdown = tmp_path / "summary.md"

    assert ci_summary.main([
        str(tmp_path), "--github-output", str(github_output), "--markdown", str(markdown),
    ]) == 0

    assert _outputs(github_output) == {"has_diff": "false", "changed": "0", "changed_pairs": "0"}
    report = markdown.read_text(encoding="utf-8")
    assert "**No change** in any of the 2 map/layer pairs." in report
    # The all-zero table is kept, but folded away.
    assert "<summary>Per map and layer</summary>" in report
    assert "top transitions" not in report


def test_change_is_reported_but_does_not_fail(tmp_path):
    cluster = {"old_id": 34392, "new_id": 0, "count": 7, "centroid": [3767.19, 73738.81, 0.1],
               "statuses": ["NEWLY_UNMATCHED"]}
    _summary(tmp_path, "intersection", "lw", {"NEWLY_UNMATCHED": 7, "DISTANT": 3}, delta=-7,
             clusters=[cluster])
    _summary(tmp_path, "intersection", "cz", {})
    _summary(tmp_path, "slope", "lw", {"SHIFTED": 2}, delta=4859)
    github_output = tmp_path / "github_output"
    markdown = tmp_path / "summary.md"

    assert ci_summary.main([
        str(tmp_path), "--github-output", str(github_output), "--markdown", str(markdown),
    ]) == 0

    assert _outputs(github_output) == {"has_diff": "true", "changed": "12", "changed_pairs": "2"}
    report = markdown.read_text(encoding="utf-8")
    assert "**12 samples changed** in 2 of 3 map/layer pairs." in report
    # CI uploads nothing, so the report must not send the reader looking for an artifact.
    assert "artifact" not in report
    assert "| intersection | lw | 1,000 | **10** | 3 | 7 | 0 | 0 | 0 | -7 |" in report
    assert "| intersection | cz | 1,000 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |" in report
    assert "| slope | lw | 1,000 | **2** | 0 | 0 | 0 | 0 | 2 | +4,859 |" in report
    assert report.index("| intersection | lw") < report.index("| intersection | cz")
    assert "<summary>Per map and layer</summary>" not in report
    assert "| 34392 | unmatched | 7 | NEWLY_UNMATCHED | 3767.2, 73738.8 |" in report
    assert "base `aaaaaaaaaaaa` → head `bbbbbbbbbbbb`" in report


def test_nothing_to_summarise_is_an_error(tmp_path):
    assert ci_summary.main([str(tmp_path)]) == 1
