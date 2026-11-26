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

# Usage: python3 recorded_traffic_signals_reference.py <section dir> [frame period ns] [--age] > ref.txt
#   then: cmp ref.txt <(lockstep_runner_recorded_traffic_signals_dump --bag <bag> --start <s> --end <horizon_s>)
# Needs the mcap and mcap-ros2-support packages (pip), not ROS.
"""Independent reference for lockstep_runner_recorded_traffic_signals_dump: reads the mcap with the mcap /
mcap_ros2 packages (no rosbag2), replays as SSS's TrafficLightBagStream::publishUpTo on the runner's
frame grid, and prints the same lines. With --age, also counts the frames where a route signal would be
older than the planner's timeout if the recorded stamps were kept."""
import json, sys
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

SIG = "/perception/traffic_light_recognition/traffic_signals"
args = [a for a in sys.argv[1:] if not a.startswith("--")]
sec = args[0]
frame = int(args[1]) if len(args) > 1 else 33_333_333
info = json.load(open(f"{sec}/section.json"))
end_ns = round(info["horizon_s"] * 1e9)
with open(info["bag"], "rb") as f:
    r = make_reader(f, decoder_factories=[DecoderFactory()])
    s = r.get_summary()
    epoch = s.statistics.message_start_time + round(info["replay_start_time"] * 1e9)
    msgs = []
    if any(c.topic == SIG for c in s.channels.values()):
        for _, _, m, d in r.iter_decoded_messages(topics=[SIG], start_time=epoch, log_time_order=True):
            t = m.log_time - epoch
            msgs.append((t, d))
            if t > end_ns:
                break
print(f"epoch {epoch}")
def groups(d):
    return ";".join(f"{g.traffic_light_group_id}:" + ",".join(f"{e.color}/{e.shape}/{e.status}/{e.confidence:.9g}" for e in g.elements) for g in d.traffic_light_groups)
i = 0
ages = []  # (frame t, newest recorded stamp age in s) when kept as recorded
newest = None
k = 0
while k * frame <= end_ns:
    t = k * frame
    while i < len(msgs) and msgs[i][0] <= t:
        d = msgs[i][1]
        ros = epoch + t
        n = sum(len(g.predictions) for g in d.traffic_light_groups)
        print(f"t={t} stamp={ros // 10**9}.{ros % 10**9:09d} groups={groups(d)} preds={n}")
        newest = d.stamp.sec * 10**9 + d.stamp.nanosec
        i += 1
    if newest is not None:
        ages.append((t, (epoch + t - newest) / 1e9))
    k += 1
if "--age" in sys.argv:
    over = [a for a in ages if a[1] > 0.2]
    a = sorted(x[1] for x in ages)
    print(f"frames {len(ages)}; age of newest recorded stamp s: p50 {a[len(a)//2]:.3f} p95 {a[int(.95*len(a))]:.3f} max {a[-1]:.3f}; frames over 0.2 s: {len(over)}", file=sys.stderr)
