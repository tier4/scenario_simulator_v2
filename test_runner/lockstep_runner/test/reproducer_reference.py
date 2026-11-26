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
"""Reference for lockstep_runner_reproducer_dump, independent of rosbag2 and of the C++.

SSS's PerceptionReproducerSensor in position-based mode (SSv2 31b054ea3, updatePositionBased), read
from the source again: the bag through mcap + mcap_ros2, starting time from the mcap statistics.

    reproducer_reference.py run --bag <mcap> --start <s> --trace <file>      # same output as the dump
    reproducer_reference.py trace --psim <psim scenario_0.mcap> [--frames N] > trace.txt
    reproducer_reference.py trace --bag <mcap> --start <s> [--frames N] > trace.txt   # the recorded ego

`trace` makes an ego trace from a psim run's /localization/kinematic_state (the closed-loop ego,
which leaves the recorded one): frame k takes the latest message at or before k / 30 s after the
first one off the origin.
"""
import argparse
import bisect
import math
import sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ODOMETRY = "/localization/kinematic_state"
OBJECTS = "/perception/object_recognition/tracking/objects"
SIGNALS = "/perception/traffic_light_recognition/traffic_signals"
BACK, FORWARD, STOP = 50, 600, 0.5


def load(bag, start):
    with open(bag, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        first = reader.get_summary().statistics.message_start_time
        streams = {ODOMETRY: [], OBJECTS: [], SIGNALS: []}
        # Only from just before scenario time 0 on (the rest is dropped anyway): decoding a 3 GB bag
        # from its start takes hours.
        begin = first + int(start * 1e9) - 1_000_000
        for _, channel, message, decoded in reader.iter_decoded_messages(topics=list(streams), start_time=begin):
            t = (message.log_time - first) / 1e9 - start
            if t < 0.0:
                continue
            streams[channel.topic].append((t, decoded))
    for v in streams.values():
        v.sort(key=lambda e: e[0])  # stable; the mcap is in log-time order
    epoch = first + round(start * 1e9)
    return epoch, streams


def nearest_index(data, t):
    times = [e[0] for e in data]
    i = bisect.bisect_left(times, t)
    if i == len(data):
        return len(data) - 1
    if i == 0:
        return 0
    return i - 1 if t - times[i - 1] <= times[i] - t else i


def find_nearest_sample(odometry, x, y, lo, hi):
    hi = min(hi, len(odometry))
    lo = min(lo, hi - 1 if hi > 0 else 0)
    best, nearest = sys.float_info.max, lo
    for i in range(lo, hi):
        p = odometry[i][1].pose.pose.position
        d = (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y)
        if d < best:
            best, nearest = d, i
    return nearest


def run(args):
    epoch, s = load(args.bag, args.start)
    odometry, objects, signals = s[ODOMETRY], s[OBJECTS], s[SIGNALS]
    print("epoch=%d" % epoch)
    playhead, anchor = None, None
    for line in open(args.trace):
        f = line.split()
        if len(f) < 5:
            continue
        tn, x, y, vx, vy = int(f[0]), float(f[1]), float(f[2]), float(f[3]), float(f[4])
        t = tn * 1e-9
        speed = math.hypot(vx, vy)
        if playhead is None:
            playhead = find_nearest_sample(odometry, x, y, 0, len(odometry))
        elif speed > STOP:
            anchor = None
            lo = playhead - BACK if playhead > BACK else 0
            playhead = max(playhead, find_nearest_sample(odometry, x, y, lo, playhead + FORWARD))
        else:
            if anchor is None:
                anchor = (t, odometry[playhead][0])
            target = anchor[1] + (t - anchor[0])
            while playhead + 1 < len(odometry) and odometry[playhead + 1][0] <= target:
                playhead += 1
        target = odometry[playhead][0]
        out = "t=%d ph=%d pt=%s obj=" % (tn, playhead, repr_g17(target))
        if objects:
            o = objects[nearest_index(objects, target)][1]
            out += "%d.%09d/%d" % (o.header.stamp.sec, o.header.stamp.nanosec, len(o.objects))
        else:
            out += "none"
        out += " sig="
        if signals:
            g = signals[nearest_index(signals, target)][1].traffic_light_groups
            out += "%d:" % len(g) + "".join(
                "%d:%d," % (x.traffic_light_group_id, x.elements[0].color if x.elements else -1) for x in g)
        else:
            out += "none"
        print(out)


def repr_g17(x):
    return "%.17g" % x


def trace(args):
    if args.bag:
        recorded_trace(args)
        return
    with open(args.psim, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        rows = [(m.log_time, d) for _, _, m, d in reader.iter_decoded_messages(topics=[ODOMETRY])]
    # From the first message off the origin (before the ego is placed it reads 0, 0), on a 30 Hz grid
    # of log time: frame k takes the latest message at or before first + k / 30 s.
    rows = [r for r in rows if abs(r[1].pose.pose.position.x) > 1.0 or abs(r[1].pose.pose.position.y) > 1.0]
    first, times, i = rows[0][0], [r[0] for r in rows], 0
    for k in range(args.frames):
        tn = k * 33333333
        while i + 1 < len(rows) and times[i + 1] <= first + tn:
            i += 1
        if times[i] > first + tn:
            break
        d = rows[i][1]
        p, v = d.pose.pose.position, d.twist.twist.linear
        print("%d %.17g %.17g %.17g %.17g" % (tn, p.x, p.y, v.x, v.y))


def recorded_trace(args):
    """The recorded ego itself: frame k takes the latest recorded odometry at or before k / 30 s."""
    _, s = load(args.bag, args.start)
    odometry, i = s[ODOMETRY], 0
    for k in range(args.frames):
        tn = k * 33333333
        while i + 1 < len(odometry) and odometry[i + 1][0] <= tn * 1e-9:
            i += 1
        d = odometry[i][1]
        p, v = d.pose.pose.position, d.twist.twist.linear
        print("%d %.17g %.17g %.17g %.17g" % (tn, p.x, p.y, v.x, v.y))


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run")
    r.add_argument("--bag", required=True)
    r.add_argument("--start", type=float, required=True)
    r.add_argument("--trace", required=True)
    t = sub.add_parser("trace")
    t.add_argument("--psim")
    t.add_argument("--bag", help="the recorded ego of this bag instead of a psim run")
    t.add_argument("--start", type=float, default=0.0)
    t.add_argument("--frames", type=int, default=1800)
    args = parser.parse_args()
    run(args) if args.command == "run" else trace(args)


if __name__ == "__main__":
    main()
