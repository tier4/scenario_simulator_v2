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
Lanelet adjacency and geometry, read from the ``map.json`` sidecar.

Splitting ADJACENT from DISTANT is the point of the whole classification: a match that moved to
the neighbouring lane is noise from a review standpoint, while one that moved across the map is
a real regression. That distinction needs the routing topology, which lives here so the compare
tool never has to link lanelet2.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path

from .reader import load_map_json

UNREACHABLE = -1


class Topology:
    def __init__(self, document: dict, max_hops: int = 3):
        self.max_hops = max_hops
        self.by_id = document["by_id"]

        # Undirected on purpose. `previous` and `next` are already each other's inverse, but
        # `left_ids` / `right_ids` are only recorded in one direction upstream
        # (`include_opposite_direction = true` is unimplemented and throws), so unioning both
        # sides is what recovers the symmetric relation.
        self.neighbours: dict[int, set[int]] = {}
        for lanelet in document["lanelets"]:
            lanelet_id = int(lanelet["id"])
            self.neighbours.setdefault(lanelet_id, set())
            for key in ("next_ids", "previous_ids", "left_ids", "right_ids"):
                for other in lanelet.get(key, []) or []:
                    other = int(other)
                    self.neighbours[lanelet_id].add(other)
                    self.neighbours.setdefault(other, set()).add(lanelet_id)

        self._hops_cache: dict[tuple[int, int], int] = {}

    def centroid(self, lanelet_id: int) -> tuple[float, float, float] | None:
        lanelet = self.by_id.get(int(lanelet_id))
        if lanelet is None:
            return None
        return tuple(lanelet["centroid"])

    def centroid_distance(self, a: int, b: int) -> float:
        first, second = self.centroid(a), self.centroid(b)
        if first is None or second is None:
            return float("nan")
        return float(((first[0] - second[0]) ** 2 + (first[1] - second[1]) ** 2) ** 0.5)

    def hops(self, source: int, target: int) -> int:
        """Undirected hop count, capped at ``max_hops``; ``UNREACHABLE`` beyond that."""
        source, target = int(source), int(target)
        if source == target:
            return 0
        key = (source, target)
        if key in self._hops_cache:
            return self._hops_cache[key]

        result = UNREACHABLE
        if source in self.neighbours and target in self.neighbours:
            visited = {source}
            queue = deque([(source, 0)])
            while queue:
                current, depth = queue.popleft()
                if depth >= self.max_hops:
                    continue
                for neighbour in self.neighbours.get(current, ()):
                    if neighbour in visited:
                        continue
                    if neighbour == target:
                        result = depth + 1
                        queue.clear()
                        break
                    visited.add(neighbour)
                    queue.append((neighbour, depth + 1))

        self._hops_cache[key] = result
        return result

    def stage_of(self, matched_id: int, candidate_id: int, candidate_count: int) -> int:
        """
        Attribute which fallback stage of ``toLaneletPose`` produced ``matched_id``.

        Mirrors the branch structure of `lanelet_wrapper/pose.cpp:148-182` using only recorded
        observations, so no instrumentation of traffic_simulator is needed:

        ``0`` unmatched, ``1`` the bounding-box match itself, ``2`` a previous lanelet,
        ``3`` a next lanelet, ``4`` the bounding-box-free nearby fallback.
        """
        if matched_id == 0:
            return 0
        if candidate_count == 0:
            return 4
        if matched_id == candidate_id:
            return 1
        lanelet = self.by_id.get(int(candidate_id))
        if lanelet is not None:
            if int(matched_id) in [int(i) for i in lanelet.get("previous_ids", []) or []]:
                return 2
            if int(matched_id) in [int(i) for i in lanelet.get("next_ids", []) or []]:
                return 3
        return 4


def load(path: Path | str, max_hops: int = 3) -> Topology:
    return Topology(load_map_json(path), max_hops=max_hops)
