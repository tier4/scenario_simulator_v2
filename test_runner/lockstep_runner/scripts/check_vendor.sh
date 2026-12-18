#!/usr/bin/env bash
# Compares the copied headers in src/vendor with the universe sources the linked libraries were
# built from (see src/vendor/README.md). Exits non-zero on any difference.
#
#   scripts/check_vendor.sh /data/modelverse/psim-auto/ws/pilot-auto.x2.e2e-20261117/src/autoware/universe
#
# With a second argument, the pilot_auto_planning source the safety planner's library was built from, its
# copies (src/vendor/autoware_safety_planner) are compared too:
#
#   scripts/check_vendor.sh <universe source dir> <pilot_auto_planning source dir>
set -euo pipefail
universe=${1:?usage: check_vendor.sh <universe source dir> [<pilot_auto_planning source dir>]}
planning=${2:-}
vendor=$(cd "$(dirname "$0")/../src/vendor" && pwd)
graph=system/autoware_diagnostic_graph_aggregator/src/common
pairs=(
  "autoware_vehicle_cmd_gate/vehicle_cmd_filter.hpp control/autoware_vehicle_cmd_gate/src/vehicle_cmd_filter.hpp"
  "autoware_diagnostic_graph_aggregator/graph/graph.hpp $graph/graph/graph.hpp"
  "autoware_diagnostic_graph_aggregator/types/diagnostics.hpp $graph/types/diagnostics.hpp"
  "autoware_diagnostic_graph_aggregator/types/forward.hpp $graph/types/forward.hpp"
  "autoware_diagnostic_graph_aggregator/utils/logger.hpp $graph/utils/logger.hpp"
)
status=0
for pair in "${pairs[@]}"; do
  read -r copy source <<<"$pair"
  if cmp -s "$vendor/$copy" "$universe/$source"; then
    echo "same     $copy"
  else
    echo "DIFFERS  $copy  ($universe/$source)"
    status=1
  fi
done
if [ -n "$planning" ]; then
  for copy in safety_planner.hpp context.hpp type_alias.hpp constraint.hpp \
    constraint_generator/constraint_generator_interface.hpp trajectory_planner/trajectory_planner_interface.hpp \
    utils/route_tracking.hpp; do
    source=$planning/universe/autoware_safety_planner/src/$copy
    if cmp -s "$vendor/autoware_safety_planner/$copy" "$source"; then
      echo "same     autoware_safety_planner/$copy"
    else
      echo "DIFFERS  autoware_safety_planner/$copy  ($source)"
      status=1
    fi
  done
fi
exit $status
