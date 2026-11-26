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

# Usage: python3 recorded_objects_reference.py <section dir> [step s] > ref.txt
#   then: cmp ref.txt <(lockstep_runner_replay_dump --bag <bag> --start <s> --end <horizon_s>)
# Needs the mcap and mcap-ros2-support packages (pip), not ROS.
"""Independent reference for lockstep_runner_replay_dump: reads the mcap with the mcap / mcap_ros2
packages (no rosbag2), applies the same time convention, and prints the same lines."""
import json, sys, time
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

sec, step = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
info = json.load(open(f"{sec}/section.json"))
topic = "/perception/object_recognition/tracking/objects"
t0 = time.monotonic()
with open(info["bag"], "rb") as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    start = reader.get_summary().statistics.message_start_time
    epoch = start + round(info["replay_start_time"] * 1e9)
    end_ns = round(info["horizon_s"] * 1e9)
    msgs = []  # (scenario ns, log ns, decoded)
    for schema, channel, message, decoded in reader.iter_decoded_messages(
            topics=[topic], start_time=epoch, log_time_order=True):
        t = message.log_time - epoch
        msgs.append((t, message.log_time, decoded))
        if t > end_ns:
            break
print(f"epoch {epoch}")
stamps = []
i, k = -1, 0
n_steps = int(round(end_ns / round(step * 1e9)))
for s in range(n_steps + 1):
    t = s * round(step * 1e9)
    while i + 1 < len(msgs) and msgs[i + 1][0] <= t:
        i += 1
    if i < 0:
        print(f"t={t} n=0 stamp=- frame=- ids=")
        continue
    m = msgs[i][2]
    ids = ",".join(bytes(o.object_id.uuid).hex() for o in m.objects)
    print(f"t={t} n={len(m.objects)} stamp={m.header.stamp.sec}.{m.header.stamp.nanosec:09d} "
          f"frame={m.header.frame_id} ids={ids}")
# log time - header stamp over the messages in the window
d = sorted((lt - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)) / 1e6 for t, lt, m in msgs if t <= end_ns)
gaps = [(b[0] - a[0]) / 1e6 for a, b in zip(msgs, msgs[1:]) if b[0] <= end_ns]
print(f"{len(d)} messages, read {time.monotonic() - t0:.2f} s; log-stamp ms: min {d[0]:.1f} "
      f"p50 {d[len(d)//2]:.1f} p95 {d[int(len(d)*.95)]:.1f} max {d[-1]:.1f}; gap ms: min {min(gaps):.1f} "
      f"max {max(gaps):.1f}; first msg t {msgs[0][0]/1e6:.1f} ms", file=sys.stderr)
