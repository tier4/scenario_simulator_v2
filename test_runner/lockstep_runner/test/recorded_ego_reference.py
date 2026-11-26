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

# Usage: python3 recorded_ego_reference.py <section dir> [step s] > ref.txt
#   then: cmp ref.txt <(lockstep_runner_recorded_ego_dump --bag <bag> --start <s> --end <horizon_s>)
# Needs the mcap and mcap-ros2-support packages (pip), not ROS.
"""Independent reference for lockstep_runner_recorded_ego_dump: loads every sample of the three ego
topics from the start of the bag as SSv2's EgoBagReplayer does (mcap / mcap_ros2, no rosbag2, no
seek), and reproduces its interpolation with tf2's slerp and getRPY written out."""
import bisect, json, math, sys, time
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ODOM, ACC, STEER = "/localization/kinematic_state", "/localization/acceleration", "/vehicle/status/steering_status"

def slerp(a, b, t):  # tf2::Quaternion::slerp; quaternions as (x, y, z, w)
    dot = lambda p, q: p[0]*q[0] + p[1]*q[1] + p[2]*q[2] + p[3]*q[3]
    s = math.sqrt(dot(a, a) * dot(b, b))
    d = dot(a, b)
    x = (-d if d < 0 else d) / s
    theta = math.acos(max(-1.0, min(1.0, x))) * 2.0 / 2.0
    if theta == 0.0:
        return a
    inv = 1.0 / math.sin(theta)
    s0, s1 = math.sin((1.0 - t) * theta), math.sin(t * theta)
    sign = -1.0 if d < 0 else 1.0
    return tuple((a[i] * s0 + (sign * b[i]) * s1) * inv for i in range(4))

def yaw(q):  # tf2::Matrix3x3(q).getRPY
    x, y, z, w = q
    s = 2.0 / (x*x + y*y + z*z + w*w)
    xs, ys, zs = x*s, y*s, z*s
    wy, wz = w*ys, w*zs
    xy, xz = x*ys, x*zs
    yy, zz = y*ys, z*zs
    m00, m10, m20 = 1.0 - (yy + zz), xy + wz, xz - wy
    if abs(m20) >= 1:
        raise RuntimeError("gimbal lock")
    pitch = -math.asin(m20)
    c = math.cos(pitch)
    return math.atan2(m10 / c, m00 / c)

def lerp(a, b, t): return a + (b - a) * t

def around(series, t):
    times = [s[0] for s in series]
    u = bisect.bisect_right(times, t)
    if u == 0: return series[0][1], series[0][1], None
    if u == len(series): return series[-1][1], series[-1][1], None
    p, n = series[u - 1], series[u]
    return p[1], n[1], (t - p[0]) / (n[0] - p[0])

sec, step = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
info = json.load(open(f"{sec}/section.json"))
t0 = time.monotonic()
series = {ODOM: [], ACC: [], STEER: []}
with open(info["bag"], "rb") as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    summary = reader.get_summary()
    epoch = summary.statistics.message_start_time + round(info["replay_start_time"] * 1e9)
    present = {c.topic for c in summary.channels.values()}
    for _, channel, message, m in reader.iter_decoded_messages(topics=list(series), log_time_order=True):
        t = message.log_time - epoch
        if channel.topic == ODOM:
            p, o, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            v = ((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), tw.linear.x, tw.linear.y, tw.angular.z)
        elif channel.topic == ACC:
            v = m.accel.accel.linear.x
        else:
            v = float(m.steering_tire_angle)
        series[channel.topic].append((t, v))
for k in series: series[k].sort(key=lambda s: s[0])
print(f"steering {1 if STEER in present else 0}")
step_ns, end_ns = round(step * 1e9), round(info["horizon_s"] * 1e9)
g = lambda v: f"{v:.17g}"
for i in range(end_ns // step_ns + 1):
    t = i * step_ns
    p, n, r = around(series[ODOM], t)
    if r is None:
        pos, q, vx, vy, wz = p[0], p[1], p[2], p[3], p[4]
    else:
        pos = tuple(lerp(p[0][j], n[0][j], r) for j in range(3))
        q = slerp(p[1], n[1], r)
        vx, vy, wz = lerp(p[2], n[2], r), lerp(p[3], n[3], r), lerp(p[4], n[4], r)
    ax = steer = 0.0
    if series[ACC]:
        a, b, r = around(series[ACC], t); ax = a if r is None else lerp(a, b, r)
    if series[STEER]:
        a, b, r = around(series[STEER], t); steer = a if r is None else lerp(a, b, r)
    print(f"t={t} " + " ".join(map(g, (*pos, yaw(q), vx, vy, wz, ax, steer))))
print(f"read {time.monotonic() - t0:.2f} s; samples " + ", ".join(f"{k} {len(v)}" for k, v in series.items()), file=sys.stderr)
