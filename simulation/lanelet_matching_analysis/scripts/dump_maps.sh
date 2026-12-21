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

# Build the dump tools against the traffic_simulator that is sourced *now*, then dump every map
# listed in a maps file. Run it once per revision; diff_maps.sh compares the two output trees.
#
#   source <ws>/install/setup.bash
#   dump_maps.sh --source <this package> --build-dir <dir> --map-root <repository root> \
#                --maps config/ci_maps.txt --config config/grid_config.yaml --out <dir>/A
#
# Writes <out>/<name>/samples.part-*.bin per map and, with --map-export, <dir>/<name>/map.json.

set -euo pipefail

usage() {
  cat >&2 <<'EOF'
usage: dump_maps.sh --source <dir> --build-dir <dir> --map-root <dir> --maps <file>
                    --config <file> --out <dir> [--git-sha <sha>] [--map-export <dir>]
                    [--jobs <n>]

  --source      lanelet_matching_analysis source tree to build the tools from
  --build-dir   CMake build directory; reused if it already exists
  --map-root    directory the map paths in --maps are relative to (the repository root)
  --maps        "<name> <relative path>" per line, e.g. config/ci_maps.txt
  --config      grid configuration passed to every lm_dump
  --out         dumps are written to <out>/<name>/
  --git-sha     revision recorded in the dump header (default: read from --source)
  --map-export  also write lm_map_export output to <dir>/<name>/
  --jobs        shards per map (default: nproc)
EOF
  exit 1
}

source_directory=""
build_directory=""
map_root=""
maps_file=""
config=""
out=""
git_sha=""
map_export=""
jobs="$(nproc)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --source) source_directory="$2"; shift 2 ;;
    --build-dir) build_directory="$2"; shift 2 ;;
    --map-root) map_root="$2"; shift 2 ;;
    --maps) maps_file="$2"; shift 2 ;;
    --config) config="$2"; shift 2 ;;
    --out) out="$2"; shift 2 ;;
    --git-sha) git_sha="$2"; shift 2 ;;
    --map-export) map_export="$2"; shift 2 ;;
    --jobs) jobs="$2"; shift 2 ;;
    *) usage ;;
  esac
done

if [[ -z "$source_directory" || -z "$build_directory" || -z "$map_root" || -z "$maps_file" ||
      -z "$config" || -z "$out" ]]; then
  usage
fi

cmake -S "$source_directory" -B "$build_directory" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_directory" -j "$jobs"

dump_arguments=(--config "$config")
if [[ -n "$git_sha" ]]; then
  dump_arguments+=(--git-sha "$git_sha")
fi

while read -r name path _; do
  if [[ -z "$name" || "$name" == \#* ]]; then
    continue
  fi

  map="$map_root/$path"
  if [[ ! -f "$map" ]]; then
    echo "dump_maps.sh: $name: no such map: $map" >&2
    exit 1
  fi

  started_at=$SECONDS

  if [[ -n "$map_export" ]]; then
    "$build_directory/lm_map_export" --map "$map" --out "$map_export/$name"
  fi

  # A leftover shard from a run with a different --jobs would be read back as part of this dump.
  mkdir -p "$out/$name"
  rm -f "$out/$name"/samples.bin "$out/$name"/samples.part-*.bin

  seq 0 $((jobs - 1)) | xargs -P "$jobs" -I{} \
    "$build_directory/lm_dump" --map "$map" --out "$out/$name" --shard "{}/$jobs" \
    "${dump_arguments[@]}"

  echo "dump_maps.sh: $name done in $((SECONDS - started_at)) s"
done < "$maps_file"
