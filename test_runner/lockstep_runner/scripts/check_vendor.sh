#!/usr/bin/env bash
# Compares the copied headers in src/vendor with the universe sources the linked libraries were
# built from (see src/vendor/README.md). Exits non-zero on any difference.
#
#   scripts/check_vendor.sh /data/modelverse/psim-auto/ws/pilot-auto.x2.e2e-20261117/src/autoware/universe
set -euo pipefail
universe=${1:?usage: check_vendor.sh <universe source dir>}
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
exit $status
