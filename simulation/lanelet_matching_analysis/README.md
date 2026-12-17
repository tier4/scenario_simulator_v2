# lanelet_matching_analysis

Exhaustively samples lane matching over a map and reports how it differs between two revisions of
scenario_simulator_v2.

The conversion from Cartesian coordinates to OpenSCENARIO lane coordinates - "lane matching" -
is a multi-stage fallback that is easy to perturb from anywhere in the Lanelet-facing code, and
until now its blast radius could only be judged from whether scenarios still passed. This tool
evaluates matching on a dense grid of `(x, y, yaw)` samples, compares the results of two revisions
sample by sample, and [runs on pull requests](#ci).

## Pipeline

```text
lm_dump       (C++)     map + grid config  ->  samples.bin       one row per (x, y, z, yaw) sample
lm_map_export (C++)     map                ->  map.json          lanelet adjacency
compare.py    (Python)  two samples.bin    ->  diff.bin          one row per sample
                                               diff_summary.json aggregates only
ci_summary.py (Python)  diff_summary.json  ->  a Markdown report and the CI verdict

scripts/dump_maps.sh, scripts/diff_maps.sh     the above over a list of maps, as CI runs it
```

## Building

The package carries a `COLCON_IGNORE`: it is deliberately outside the product build and links
against the *installed* `traffic_simulator`, so it can be built against whichever revision is
checked out without perturbing it.

```bash
source /path/to/ws/install/setup.bash
cmake -S . -B /tmp/lm_build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/lm_build -j
```

Beyond what traffic_simulator itself needs, the tool uses OpenSSL and nlohmann-json
(`libssl-dev`, `nlohmann-json3-dev`), and numpy on the Python side.

## Running

```bash
source /path/to/ws/install/setup.bash
export PYTHONPATH=$PWD/python:$PYTHONPATH

MAP=$PWD/../traffic_simulator/test/map/intersection/lanelet2_map.osm
OUT=/tmp/lm

# 1. Lanelet adjacency for the classifier.
/tmp/lm_build/lm_map_export --map $MAP --out $OUT

# 2. Dump revision A. Sharding is the supported parallelism.
seq 0 31 | xargs -P32 -I{} /tmp/lm_build/lm_dump \
    --map $MAP --config config/grid_config.yaml --shard {}/32 --out $OUT/A

# 3. git checkout <other revision>, rebuild traffic_simulator and this package, then dump into
#    $OUT/B the same way.

# 4. Compare.
python3 -m lanelet_matching_analysis.compare $OUT/A $OUT/B --map-json $OUT --out $OUT/diff
```

`compare.py` prints the number of samples per [status](#classification) and writes the details to
`$OUT/diff`. `--layer` selects which of the two recorded layers is compared: `lw`, the raw
`lanelet_wrapper::pose::toLaneletPose` (default), or `cz`, `toCanonicalizedLaneletPose`, which is
what the simulator uses.

### Reading a dump or a diff

```python
from lanelet_matching_analysis import reader
from lanelet_matching_analysis.compare import DISTANT

dump = reader.read_dump("/tmp/lm/A")     # a file, or the directory lm_dump or compare wrote
print(dump.columns, dump.meta["git_sha"])

diff = reader.read_dump("/tmp/lm/diff").records
print(diff[diff["status"] == DISTANT][["x", "y", "yaw", "old_lanelet_id", "new_lanelet_id"]])
```

## CI

`.github/workflows/lanelet-matching-diff.yaml` runs the whole pipeline on every pull request,
whatever it touches: lane matching can change through any package traffic_simulator is built from,
so the job does not try to guess which changes matter. It can also be started by hand for any two
revisions (`workflow_dispatch`, inputs `base` and `head`).

### What it compares

- **head** is the merge commit `actions/checkout` produces for a pull request and **base** is its
  first parent, so the two differ by exactly the pull request.
- Both are built in one tree, base first, with `colcon build --packages-up-to traffic_simulator`
  (Release, no tests). `git checkout` touches only the files that differ, so the second build
  recompiles just those and their dependents. There is no `--symlink-install`: installed headers
  must not follow the checkout.
- Each revision dumps with its own copy of this tool. A base that predates the tool borrows
  head's, which the self-describing format allows.
- The maps (`config/ci_maps.txt`), the grid (`config/grid_config.yaml`) and the scripts are taken
  from head for both runs, so both sample the same points. A pull request that edits a map is
  therefore measured on the edited map both times - the job measures code, not data. Likewise,
  `dependency_humble.repos` is imported once, so a dependency bump is not measured.
- Both layers are compared, `lw` and `cz`, on every listed map.

### What it produces

The job summary always carries one row per map and layer, folded away when nothing changed, plus
the top lanelet transitions - old and new lanelet, sample count, status and centroid - of every
pair that did change. The same report is printed in the log of the `Compare` step, after the
per-pair status counts from `compare.py`.

**Any changed sample fails the job**, with an error annotation giving the totals. That includes a
change a pull request makes on purpose: the failure is the prompt to read the report and confirm
that the change is the intended one.

The job uploads nothing: at the default pitch `diff.bin` is about 100 MB per map and layer. To
examine single samples, reproduce the run locally.

### Running it locally

The job is three scripts, which work the same way outside CI:

```bash
PKG=$PWD/src/scenario_simulator_v2/simulation/lanelet_matching_analysis
export PYTHONPATH=$PKG/python:$PYTHONPATH

# With revision A built and its install sourced:
$PKG/scripts/dump_maps.sh --source $PKG --build-dir /tmp/lm_build_A \
    --map-root $PKG/../.. --maps $PKG/config/ci_maps.txt \
    --config $PKG/config/grid_config.yaml --out /tmp/lm/A

# Check out B, rebuild traffic_simulator, source it, then:
$PKG/scripts/dump_maps.sh --source $PKG --build-dir /tmp/lm_build_B \
    --map-root $PKG/../.. --maps $PKG/config/ci_maps.txt \
    --config $PKG/config/grid_config.yaml --out /tmp/lm/B --map-export /tmp/lm/maps

$PKG/scripts/diff_maps.sh /tmp/lm/A /tmp/lm/B /tmp/lm/maps /tmp/lm/diff
python3 -m lanelet_matching_analysis.ci_summary /tmp/lm/diff
```

`dump_maps.sh` builds the tool against whatever install is sourced, so a separate `--build-dir`
per revision keeps the two apart. Extra `compare.py` options go through `COMPARE_ARGS`. To sample
another map, add a line to `config/ci_maps.txt`.

## Configuration

`config/grid_config.yaml` is the single input. It is hashed as two independent halves:

| hash | covers | on mismatch |
|---|---|---|
| `grid_config_sha256` | `grid:` and `yaw:` - **which** points are sampled | compare refuses |
| `run_config_sha256` | `entity:` and `matching:` - **how** each sample is evaluated | compare refuses unless `--allow-run-config-mismatch` is given |

Both are taken over the effective values after defaults are applied, so reformatting the file
does not change them but changing a value does.

### The grid

Three tiers of decreasing density. A point is emitted at the finest tier whose region contains
it, so the tiers partition the samples rather than overlapping:

| tier | region | pitch |
|---|---|---|
| 0 | within 0.5 m of a lanelet polygon | 0.25 m |
| 1 | within 5 m | 1.0 m |
| 2 | the rest of the map bounding box | 5.0 m |

Each pitch must be an integer multiple of the previous one and each dilation strictly larger;
`loadConfig` rejects configurations that break either, because both are what make the tiers
disjoint.

**The grid never depends on a matching result.** Adaptive refinement is deliberately absent: if
two revisions sampled different points there would be nothing to compare. `z` comes from the
nearest lanelet's centerline, never a flat 0.0, which would break on any map with elevation.

Sample ordering is fixed as tier, then row, then column; a point's index in that sequence is its
`grid_index`, which is both the shard key and the join key between dumps.

### The entity

The bounding box is a runtime parameter and is not swept. Note that it only decides which
lanelets become *candidates* - the winner among them is chosen by centerline offset alone
(`matchToLane`), so widening the box usually changes nothing.

## Output format

A self-describing fixed-width container. Files are read by tooling built from a *different*
revision than the one that wrote them, so each file carries its own column layout rather than
relying on a shared struct:

```text
offset  0 : magic "LMMATCH\x01"
offset  8 : uint64 header_len (the allocated header region, 65536)
offset 16 : JSON header, zero-padded to header_len
offset 16 + header_len : record_count * record_size bytes, little endian
```

Column `dtype` values are numpy type codes, so the reader is a dozen lines and needs no update
when columns are added or removed. `reader.py` depends on numpy and nothing else.

### Recorded columns

Authoritative values always come from the real entry points; this tool never reimplements the
matching logic, so it keeps measuring the library rather than a copy of it.

| group | columns | source |
|---|---|---|
| input | `sample_id`, `grid_index`, `yaw_index`, `tier`, `x`, `y`, `z`, `yaw`, `nearest_lanelet_id`, `dist_to_lanelet` | the grid |
| probe | `bbox_cand_count`, `bbox_cand{0,1}_id`, `bbox_cand{0,1}_offset` | `findMatchingLanes` |
| lower | `lw_matched`, `lw_lanelet_id`, `lw_s`, `lw_offset`, `lw_{roll,pitch,lanelet_yaw}`, `lw_rt_*` | `lanelet_wrapper::pose::toLaneletPose` |
| upper | `cz_*` | `traffic_simulator::pose::toCanonicalizedLaneletPose` |

Recording the inputs in every row is what lets `compare.py` verify that two dumps really did
sample the same points, instead of trusting the hash alone.

`rt_*` is the round trip back through `toMapPose`. It gives a continuous quantity that stays
comparable even when the matched lanelet id changes, and `|rt - input|` is an absolute quality
signal that needs no baseline at all. It is not zero in general: `toLaneletPose` measures `offset`
along the entity's lateral axis while `toMapPose` applies it along the lane's, so the two disagree
whenever the entity is not aligned with the lane.

### Fallback stage

`toLaneletPose` falls back through four stages
(`simulation/traffic_simulator/src/lanelet_wrapper/pose.cpp:148-182`). Rather than instrumenting
traffic_simulator - which would mean carrying a patch onto every revision under test, and would
stop the tool measuring the unmodified code - the raw stage-0 candidate set is recorded and the
stage is attributed afterwards in `topology.stage_of`. **traffic_simulator is not modified at
all.** The attribution rule can also be changed later without re-dumping.

## Classification

| status | meaning |
|---|---|
| `SAME` | same lanelet, `s`/`offset` within tolerance |
| `SHIFTED` | same lanelet, position moved |
| `ADJACENT` | lanelet changed, within `--adjacent-hops` in the routing graph |
| `DISTANT` | lanelet changed to one further away in the routing graph, or not connected at all |
| `NEWLY_MATCHED` / `NEWLY_UNMATCHED` | matching gained or lost |
| `BOTH_UNMATCHED` | unmatched before and after - not a change |

Separating `ADJACENT` from `DISTANT` is the point: a match that slid to the neighbouring lane is
review noise, one that jumped across the map is a regression. Only lanes of the same direction are
neighbours here, so a match that flips to the opposite lane right beside it is `DISTANT` as well.
The routing graph lists every lane that lane changes can reach as one hop, so on a road with several
lanes a match that jumps two or more lanes over in the same direction is still `ADJACENT`.
Thresholds live in `diff_summary.json`, and re-classifying only needs `compare.py` to run again,
not a fresh dump.

`BOTH_UNMATCHED` is usually the largest bucket and is *not* a change - roughly half of all yaw
bins are unmatched everywhere, because `toLaneletPose` rejects headings between 45° and 135° off
the centerline. Driving against the lane still matches.

## Notes and gotchas

- **`use_custom_centerline`** is a ROS parameter that changes how every centerline is generated,
  and therefore every `s` and `offset` on the map. Its upstream default is still `true` (legacy).
  The tools pin it from the config and record the value; `lm_dump` calls `rclcpp::init(argc,
  argv)` itself, because `common::getParameterNode()` would otherwise initialise rclcpp with an
  empty argv and silently drop the override. No map in this repository actually has a custom
  centerline, so today the setting is a no-op here - it would bite on an external map.
- **Process sharding, not threads.** `LaneletWrapper::getInstance()` takes a process-global mutex
  on every map access, which threads would contend for. Processes share nothing.
- **Each shard runs in a ROS domain of its own** - `101 - i % 102` for shard `i`, whatever
  `ROS_DOMAIN_ID` says. Every `lm_dump` is a ROS 2 node, because traffic_simulator reads
  `use_custom_centerline` through one, and nodes in one domain discover each other. When 32 shards
  shared a domain, about one process in 200 crashed with SIGSEGV at exit: the node is a
  function-local static, so its Fast DDS participant is torn down after `main` returns, and a
  listener thread handling another shard's discovery traffic dereferenced an endpoint that was
  already gone (`EDP::unpairWriterProxy`). The output was complete, but the exit status failed the
  run. Skipping teardown with `_Exit` avoids the crash too, but leaks Fast DDS's shared-memory
  segments into `/dev/shm` and can hang a later run on the stale ports - hence separate domains
  instead.
- **Two runs differ only in the header timestamp**; the record payload is byte-identical.
- **Storage** is about 200 MB per revision for the largest map here (240 B/record). `gzip` takes
  it to roughly a seventh for archival; keep it raw for analysis so it can be memory-mapped.
- **No map in this repository contains a grade-separated crossing**, so one `z` per `(x, y)` is
  currently sufficient. The schema leaves room to add a `z_index` if that changes.

## Tests

```bash
source /path/to/ws/install/setup.bash
LM_BUILD_DIR=/tmp/lm_build python3 -m pytest test/ -q
```

`test_grid_determinism.py` asserts the invariant everything else rests on - that the grid is a
pure function of the map and the `grid:` config. `test_binary_roundtrip.py` covers the container
contract between the C++ writer, the Python writer and the shared reader.
`test_compare_summary.py` checks that the aggregates in `diff_summary.json` keep their sign.
`test_ci_summary.py` checks that the outputs the workflow fails on follow the summaries, and that
the summariser itself exits 0 on a diff - failing the job is left to the workflow.
