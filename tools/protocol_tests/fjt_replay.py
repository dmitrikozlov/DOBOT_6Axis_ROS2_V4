#!/usr/bin/env python3
"""Replay the joint path a session recorded as FollowJointTrajectory goals, time-stretched. MOTION TEST.

Moves as movj_replay.py. Each becomes one goal through the driver: the
controller's target (q_target) at every feed packet, on times rebuilt from
4 ms cycle counts (swing_ladder.rigid_model, no host jitter), stretched and
resampled every 24 ms as drover sends them. --stretch k stretches every move;
--match START END stretches each to the duration of the move in that window
with the same place in order (the MovJ replay), so both run the same path in
the same time. --shape-hz shapes each move against a resonance at that
frequency (--shaper zv: two copies of the move half a damped period apart,
zvd: three), as the controller's Start/Stop suppression does for MovJ; each
move then ends half a period (zv) or a period (zvd) later. Recordings
(rec_ports.py, imu_record.py) go to --out, and each
move start appends "<monotonic s> <tag><k>:<phase>" to --out/marks.txt.

Dry run by default; --run sends the goals. The arm must be enabled, still,
and within 5 deg of the first move's start; a slow MovJ takes it there.

    python3 fjt_replay.py SESSION --start 13831 --end 13868 --match 14104 14157 --out NEW --run
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dobot_proto as dp  # noqa: E402
from movj_replay import moves, read_marks  # noqa: E402
from swing_ladder import rigid_model  # noqa: E402

PERIOD = 0.024


def load_rows(session, start, end):
    rows = [r for r in csv.DictReader(open(os.path.join(session, 'ports', 'realtime.csv')))
            if start <= float(r['host_t']) <= end]
    t = np.array([float(r['host_t']) for r in rows])
    q = np.array([[float(r['q_target_%d' % i]) for i in range(1, 7)] for r in rows])
    qd = np.array([[float(r['qd_target_%d' % i]) for i in range(1, 7)] for r in rows])
    return rows, t, q, qd


def shaper(kind, hz, zeta):
    """Return the delays (s) and weights of a ZV or ZVD shaper for a mode at hz with damping zeta."""
    if not hz:
        return [0.0], [1.0]
    K = math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))
    half = 0.5 / (hz * math.sqrt(1 - zeta ** 2))
    if kind == 'zv':
        return [0.0, half], [1 / (1 + K), K / (1 + K)]
    return [0.0, half, 2 * half], [1 / (1 + K) ** 2, 2 * K / (1 + K) ** 2, K ** 2 / (1 + K) ** 2]


def path(rows, stretch, shape=([0.0], [1.0])):
    """Return times from 0 and joint positions (deg) every PERIOD over the move's rows, shaped."""
    _, _, _, kept, th = rigid_model(rows)
    q = np.array([[float(r['q_target_%d' % i]) for i in range(1, 7)] for r in kept])
    ts = (th - th[0]) * stretch
    end = ts[-1] + shape[0][-1]
    grid = np.append(np.arange(0.0, end, PERIOD), end)
    # np.interp holds the first and last positions outside the move
    return grid, sum(w * np.stack([np.interp(grid - d, ts, q[:, j]) for j in range(6)], 1)
                     for d, w in zip(*shape))


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('session')
    p.add_argument('--start', type=float, default=0.0, help='monotonic s, recorded moves from')
    p.add_argument('--end', type=float, default=1e12, help='monotonic s, recorded moves until')
    p.add_argument('--stretch', type=float, default=1.0)
    p.add_argument('--match', type=float, nargs=2, metavar=('START', 'END'))
    p.add_argument('--out', help='session the replay is recorded in (default SESSION)')
    p.add_argument('--shape-hz', type=float, default=0.0, help='0 = no shaping')
    p.add_argument('--shaper', choices=('zv', 'zvd'), default='zvd')
    p.add_argument('--damping', type=float, default=0.04, help="the mode's damping ratio")
    p.add_argument('--tag', default='s')
    p.add_argument('--dwell', type=float, default=1.5, help='s between moves')
    p.add_argument('--run', action='store_true')
    args = p.parse_args()
    out = args.out or args.session

    rows, t, q, qd = load_rows(args.session, args.start, args.end)
    found = moves(t, q, qd)
    stretch = [args.stretch] * len(found)
    if args.match:
        _, mt, mq, mqd = load_rows(args.session, *args.match)
        other = moves(mt, mq, mqd)
        if len(other) != len(found):
            raise SystemExit('%d moves to match, %d recorded' % (len(other), len(found)))
        stretch = [(mt[d] - mt[c]) / (t[b] - t[a]) for (a, b), (c, d) in zip(found, other)]
    marks = read_marks(args.session)
    plan = []
    for k, ((a, b), s) in enumerate(zip(found, stretch)):
        under = [n for m, n in marks if m <= t[a + 1]]
        name = '%s%02d:%s' % (args.tag, k, under[-1] if under else '-')
        grid, qs = path(rows[max(a - 2, 0):b + 3], s, shaper(args.shaper, args.shape_hz, args.damping))
        plan.append((name, grid, qs))
        print('%-28s %5.2f s -> %5.2f s (x%.2f), %d points' % (
            name, t[b] - t[a], grid[-1], s, len(grid)))
    if not args.run:
        return

    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from movj_vs_fjt import NAMES, Bench, dur, wait_motion
    from trajectory_msgs.msg import JointTrajectoryPoint
    rt = dp.RealtimeReader(os.environ.get('DOBOT_IP', dp.DEFAULT_IP))
    rt.start()
    rt.wait_first()
    pkt = rt.current(max_age=0.5)
    off = np.abs(np.array(pkt['q_actual']) - plan[0][2][0]).max()
    if pkt['robot_mode'] != 5 or max(abs(v) for v in pkt['qd_actual']) > 0.1 or off > 5.0:
        raise SystemExit('the arm must be enabled, still and at the first move\'s start: %s, '
                         '%.1f deg from it' % (dp.mode_name(pkt['robot_mode']), off))
    if input("Clear workspace, e-stop in hand? Type 'yes': ").strip() != 'yes':
        raise SystemExit('cancelled')
    rclpy.init()
    bench = Bench()
    if not (bench.fjt.wait_for_server(timeout_sec=10) and bench.movj.wait_for_service(timeout_sec=10)):
        raise SystemExit('no FJT server or MovJ service')
    if off > 0.05:          # the driver refuses a goal starting over 0.5 deg from the arm
        r = bench.call_movj(list(plan[0][2][0]), 10, 10)
        if r is None or r.res != 0 or not wait_motion(rt):
            raise SystemExit('the MovJ to the first move\'s start failed')
        time.sleep(1.0)
    for name, grid, qs in plan:
        with open(os.path.join(out, 'marks.txt'), 'a') as f:
            f.write('%.6f %s\n' % (dp.now(), name))
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = NAMES
        g.trajectory.points = [JointTrajectoryPoint(positions=[math.radians(v) for v in qk],
                                                    time_from_start=dur(tk))
                               for tk, qk in zip(grid, qs)]
        sf = bench.fjt.send_goal_async(g)
        rclpy.spin_until_future_complete(bench, sf)
        h = sf.result()
        if not h.accepted:
            raise SystemExit('%s: goal rejected' % name)
        rf = h.get_result_async()
        rclpy.spin_until_future_complete(bench, rf, timeout_sec=grid[-1] + 15)
        r = rf.result().result if rf.result() else None
        if r is None or r.error_code != 0:
            raise SystemExit('%s: %s' % (name, r.error_string if r else 'no result'))
        print('%s done' % name, flush=True)
        time.sleep(args.dwell)
    bench.destroy_node()
    rclpy.shutdown()
    rt.stop()


if __name__ == '__main__':
    main()
