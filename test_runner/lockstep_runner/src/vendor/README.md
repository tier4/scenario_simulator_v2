# Copied headers

Headers of Autoware classes whose libraries are installed and export their symbols, but whose
headers stay in the package's `src/` and are not installed. The runner includes these copies and
links the installed library, so the copies must stay byte-identical to the sources the library was
built from. `scripts/check_vendor.sh <universe source dir>` compares them.

Source: autoware universe `dce04b89ecf7d36efeff8b597560cb3a83f4e21c` (the psim workspace
`pilot-auto.x2.e2e-20261117`, the same commit as its `install/`).

| copy | source | library |
|---|---|---|
| `autoware_vehicle_cmd_gate/vehicle_cmd_filter.hpp` | `control/autoware_vehicle_cmd_gate/src/vehicle_cmd_filter.hpp` | `libvehicle_cmd_gate_node.so` |
| `autoware_diagnostic_graph_aggregator/graph/graph.hpp` | `system/autoware_diagnostic_graph_aggregator/src/common/graph/graph.hpp` | `libautoware_diagnostic_graph_aggregator.so` |
| `autoware_diagnostic_graph_aggregator/types/diagnostics.hpp` | `.../src/common/types/diagnostics.hpp` | same |
| `autoware_diagnostic_graph_aggregator/types/forward.hpp` | `.../src/common/types/forward.hpp` | same |
| `autoware_diagnostic_graph_aggregator/utils/logger.hpp` | `.../src/common/utils/logger.hpp` | same |

Only `Graph`'s own members are used (its constructor, `update`, `create_struct_msg`,
`create_status_msg`); the node and leaf classes are read through those messages, so their headers
are not copied.

## A second set: Graph with `set_override`

A later `autoware_diagnostic_graph_aggregator` has `Graph::set_override` and the member `node_dict_`; the
header above would give a `Graph` smaller than the one the library constructs (a heap overflow the first time
it is built). `graph_with_override/autoware_diagnostic_graph_aggregator/` holds that version's four headers,
copied from `system/system/autoware_diagnostic_graph_aggregator/src/common/` of the psim workspace
`pilot-auto.x2.exp-at-20261201` (pilot-auto.x2 `exp_AT/2026_11_31/from_6.3.0-alpha`, `bbcbd87`). CMakeLists.txt
picks the set by looking for `Graph::set_override` among the installed library's symbols; the status line
"diagnostic_graph_aggregator headers from ..." says which.

## autoware_safety_planner

`autoware_safety_planner/` holds the headers `SafetyPlannerStage` (src/safety_planner_stage.cpp, the runner's
`--safety-planner on`) needs: `SafetyPlanner` and what its header includes, and `track_current_lanelet`. They are
the package's `src/` headers (it installs only the generated `safety_planner_parameters.hpp`), copied from
pilot_auto_planning `v3.1.0-alpha` (`universe/autoware_safety_planner/src/`), the version the J6 CI image
`eval-dashboard-ci:11e8c247` (planning `exp/AT/2026-12-15`) was built from. The runner links its
`libautoware_safety_planner_lib.so` and `libautoware_safety_planner_common.a`.

| copy | source (`universe/autoware_safety_planner/src/`) |
|---|---|
| `autoware_safety_planner/safety_planner.hpp` | `safety_planner.hpp` |
| `autoware_safety_planner/context.hpp` | `context.hpp` |
| `autoware_safety_planner/type_alias.hpp` | `type_alias.hpp` |
| `autoware_safety_planner/constraint.hpp` | `constraint.hpp` |
| `autoware_safety_planner/constraint_generator/constraint_generator_interface.hpp` | same path |
| `autoware_safety_planner/trajectory_planner/trajectory_planner_interface.hpp` | same path |
| `autoware_safety_planner/utils/route_tracking.hpp` | same path |

CMakeLists.txt builds the stage only when the copies are those of the underlay (the "safety planner=" status
line): it compares them with the underlay's sources where the workspace keeps them, else compares the
installed `safety_planner_parameters.hpp` with `autoware_safety_planner/PARAMETERS_SHA256` (its sha256 in the
image above). For another planning version, copy that version's headers and record its parameter header.
