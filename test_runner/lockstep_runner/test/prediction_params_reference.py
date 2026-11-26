#!/usr/bin/env python3
# Copyright 2026 TIER IV, Inc. All rights reserved.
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
"""The parameters psim's map_based_prediction declared, from a psim mcap's /parameter_events.

Prints them in lockstep_runner_prediction_check's --params-out format (sorted, `name = value`,
doubles in %.17g), so that the runner's declared set can be compared with what psim ran:

    python3 -I prediction_params_reference.py <psim scenario_0.mcap> > psim.txt
    diff psim.txt params_rebuilt.txt

Reads the mcap with mcap + mcap_ros2 only (no ROS). Changed parameters after declaration are
applied in order; a node that declared nothing is an error.

Only what the recorder caught is printed: psim's recorder starts while the node is declaring, so
a window's mcap may hold just the last few declarations (pedestrian_yield__2231_..._1: the two
processing_time_* ones). Compare those lines (e.g. `comm -23 psim.txt params_rebuilt.txt` must be
empty) and rely on the node-vs-runner comparison for the full set.
"""
import sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

NODE = "/perception/object_recognition/prediction/map_based_prediction"


def fmt(value):
    t = value.type
    if t == 1:
        return "true" if value.bool_value else "false"
    if t == 2:
        return str(value.integer_value)
    if t == 3:
        return "%.17g" % value.double_value
    if t == 4:
        return '"%s"' % value.string_value
    if t == 8:
        return "[" + ", ".join("%.17g" % x for x in value.double_array_value) + "]"
    raise ValueError("parameter type %d not handled" % t)


def main(path):
    params = {}
    with open(path, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, _, _, event in reader.iter_decoded_messages(topics=["/parameter_events"]):
            if event.node != NODE:
                continue
            for p in list(event.new_parameters) + list(event.changed_parameters):
                params[p.name] = fmt(p.value)
            for p in event.deleted_parameters:
                params.pop(p.name, None)
    if not params:
        sys.exit("no parameters of %s in %s" % (NODE, path))
    for name in sorted(params):
        if name == "use_sim_time" or name.startswith("qos_overrides."):
            continue
        print("%s = %s" % (name, params[name]))


if __name__ == "__main__":
    main(sys.argv[1])
