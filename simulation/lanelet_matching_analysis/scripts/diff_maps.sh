#!/bin/bash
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

# Compare two dump trees written by dump_maps.sh, map by map and layer by layer.
#
#   diff_maps.sh <base root> <head root> <map.json root> <out root> [--layers lw,cz]
#
# Writes <out>/<name>/<layer>/{diff.bin,diff_summary.json} for every map. Extra arguments for
# compare.py can be passed in COMPARE_ARGS. Needs numpy; no ROS.

set -euo pipefail

usage() {
  echo "usage: diff_maps.sh <base root> <head root> <map.json root> <out root>" \
    "[--layers lw,cz]" >&2
  exit 1
}

if [[ $# -lt 4 ]]; then
  usage
fi

base_root="$1"
head_root="$2"
map_json_root="$3"
out_root="$4"
shift 4

layers="lw,cz"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --layers) layers="$2"; shift 2 ;;
    *) usage ;;
  esac
done

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Prepend rather than replace: overwriting PYTHONPATH would hide the ROS Python packages.
export PYTHONPATH="$here/../python${PYTHONPATH:+:$PYTHONPATH}"

read -r -a compare_arguments <<< "${COMPARE_ARGS:-}"
IFS=',' read -r -a layer_list <<< "$layers"

shopt -s nullglob
head_maps=("$head_root"/*/)
if [[ ${#head_maps[@]} -eq 0 ]]; then
  echo "diff_maps.sh: no map directories under $head_root" >&2
  exit 1
fi

for head_map in "${head_maps[@]}"; do
  name="$(basename "$head_map")"
  if [[ ! -d "$base_root/$name" ]]; then
    echo "diff_maps.sh: $name: missing from $base_root" >&2
    exit 1
  fi

  for layer in "${layer_list[@]}"; do
    out="$out_root/$name/$layer"
    echo "== $name / $layer"

    python3 -m lanelet_matching_analysis.compare "$base_root/$name" "$head_root/$name" \
      --map-json "$map_json_root/$name" --out "$out" --layer "$layer" \
      "${compare_arguments[@]}"
  done
done
