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
Turn a ``diff_maps.sh`` output tree into a Markdown report and a CI verdict.

    python3 -m lanelet_matching_analysis.ci_summary <out root> [--markdown <file>]
                                                    [--github-output <file>]

Reads every ``<out root>/<map>/<layer>/diff_summary.json``. The report goes to stdout and is
appended to ``--markdown`` (``$GITHUB_STEP_SUMMARY`` in CI); ``--github-output`` receives
``has_diff``, ``changed`` and ``changed_pairs`` for later steps to branch on.

The exit status does not depend on the summaries: whether a change fails the job is the
workflow's decision, made on ``has_diff``. It is non-zero only when there is nothing to summarise,
which means the pipeline itself broke.

Standard library only, so it runs before anything else is installed.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# The statuses that are a change, most alarming first. SAME and BOTH_UNMATCHED are left out of
# the table: neither is a difference between the two revisions.
CHANGE_COLUMNS = ["DISTANT", "NEWLY_UNMATCHED", "NEWLY_MATCHED", "ADJACENT", "SHIFTED"]

TOP_TRANSITIONS = 5

# Raw layer before the production one, as diff_maps.sh runs them; anything else after both.
LAYER_ORDER = {"lw": 0, "cz": 1}


def load(root: Path) -> list[dict]:
    """Return one entry per ``<map>/<layer>/diff_summary.json`` under ``root``, sorted."""
    entries = []
    for path in root.glob("*/*/diff_summary.json"):
        entries.append({
            "map": path.parent.parent.name,
            "layer": path.parent.name,
            "summary": json.loads(path.read_text(encoding="utf-8")),
        })
    entries.sort(key=lambda e: (e["map"], LAYER_ORDER.get(e["layer"], len(LAYER_ORDER)),
                                e["layer"]))
    return entries


def _revision(side: dict) -> str:
    sha = side.get("git_sha") or "unknown"
    return f"`{sha[:12]}`" + (" (dirty)" if side.get("git_dirty") else "")


def _revisions(entries: list[dict], key: str) -> str:
    seen = []
    for entry in entries:
        revision = _revision(entry["summary"].get(key, {}))
        if revision not in seen:
            seen.append(revision)
    return ", ".join(seen)


def _lanelet(lanelet_id: int) -> str:
    # compare.py records an unmatched sample as lanelet 0.
    return str(lanelet_id) if lanelet_id else "unmatched"


def _signed(value: int) -> str:
    return f"{value:+,d}" if value else "0"


def render(entries: list[dict]) -> str:
    """Render the report for ``entries`` as GitHub-flavoured Markdown."""
    changed_entries = [e for e in entries if e["summary"]["totals"]["changed"] > 0]
    changed_total = sum(e["summary"]["totals"]["changed"] for e in entries)

    lines = [
        "## Lanelet matching diff",
        "",
        f"base {_revisions(entries, 'old')} → head {_revisions(entries, 'new')}",
        "",
    ]
    if changed_entries:
        lines.append(
            f"**{changed_total:,} samples changed** in {len(changed_entries)} of {len(entries)} "
            "map/layer pairs. To examine single samples, reproduce the run locally and read "
            "`diff.bin` (*Running it locally* in the README)."
        )
    else:
        lines.append(f"**No change** in any of the {len(entries)} map/layer pairs.")
    table = [
        "| map | layer | samples | changed | " + " | ".join(CHANGE_COLUMNS) + " | matched Δ |",
        "|---|---|--:|--:|" + "--:|" * len(CHANGE_COLUMNS) + "--:|",
    ]
    for entry in entries:
        totals = entry["summary"]["totals"]
        changed = totals["changed"]
        delta = entry["summary"].get("regressions", {}).get("matched_delta", 0)
        cells = [
            entry["map"],
            entry["layer"],
            f"{totals['samples']:,}",
            f"**{changed:,}**" if changed else "0",
            *(f"{totals.get(column, 0):,}" for column in CHANGE_COLUMNS),
            _signed(delta),
        ]
        table.append("| " + " | ".join(cells) + " |")

    if changed_entries:
        lines += ["", *table]
    else:
        # A column of zeros says nothing the sentence above has not; keep it for the record only.
        lines += ["", "<details>", "<summary>Per map and layer</summary>", "", *table, "",
                  "</details>"]

    lines += [
        "",
        "`lw` is `lanelet_wrapper::pose::toLaneletPose`, `cz` is "
        "`toCanonicalizedLaneletPose` (the production path). `DISTANT` and `NEWLY_UNMATCHED` "
        "are the ones to look at first; see `simulation/lanelet_matching_analysis/README.md`.",
    ]

    for entry in changed_entries:
        clusters = entry["summary"].get("top_clusters", [])[:TOP_TRANSITIONS]
        if not clusters:
            continue
        lines += [
            "",
            "<details>",
            f"<summary>{entry['map']} / {entry['layer']}: top transitions</summary>",
            "",
            "| old lanelet | new lanelet | samples | status | centroid (x, y) |",
            "|--:|--:|--:|---|---|",
        ]
        for cluster in clusters:
            x, y = cluster["centroid"][:2]
            lines.append(
                f"| {_lanelet(cluster['old_id'])} | {_lanelet(cluster['new_id'])} "
                f"| {cluster['count']:,} | {', '.join(cluster['statuses'])} "
                f"| {x:.1f}, {y:.1f} |"
            )
        lines += ["", "</details>"]

    return "\n".join(lines) + "\n"


def outputs(entries: list[dict]) -> dict[str, str]:
    """Return the values a workflow step exports through ``$GITHUB_OUTPUT``."""
    changed = [e["summary"]["totals"]["changed"] for e in entries]
    return {
        "has_diff": "true" if any(changed) else "false",
        "changed": str(sum(changed)),
        "changed_pairs": str(sum(1 for c in changed if c)),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="lanelet_matching_analysis.ci_summary")
    parser.add_argument("root", help="output root of diff_maps.sh")
    parser.add_argument("--markdown", help="append the report to this file as well")
    parser.add_argument("--github-output", help="append key=value outputs to this file")
    arguments = parser.parse_args(argv)

    entries = load(Path(arguments.root))
    if not entries:
        print(f"ci_summary: no <map>/<layer>/diff_summary.json under {arguments.root}",
              file=sys.stderr)
        return 1

    report = render(entries)
    sys.stdout.write(report)
    if arguments.markdown:
        with open(arguments.markdown, "a", encoding="utf-8") as stream:
            stream.write(report)
    if arguments.github_output:
        with open(arguments.github_output, "a", encoding="utf-8") as stream:
            for key, value in outputs(entries).items():
                stream.write(f"{key}={value}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
