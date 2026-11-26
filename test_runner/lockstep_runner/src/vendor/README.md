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
