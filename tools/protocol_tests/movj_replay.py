#!/usr/bin/env python3
"""Replay the joint path a session recorded as blended MovJ moves. MOTION TEST.

Reads <session>/ports/realtime.csv (rec_ports.py, whoever drove the arm). A
move is a stretch where some joint's target speed is above 1 deg/s (as
compare_lines.py --joints). Each becomes MovJ commands through the corners of
its joint path (Ramer-Douglas-Peucker on q_target, --tol deg), blended with
cp=--cp, the last one stopping where the move stopped. Each command's v and a
are the recorded peak joint speed and acceleration between its via points, as
% of the controller's program-move limits (controller_limits.yaml), so the
replay runs the same path at about the same speed. Between moves the arm
waits --dwell s.

Each move start appends "<monotonic s> m<k>:<phase>" to <session>/marks.txt,
<phase> being the mark the recorded move started under, so
compare_lines.py lists the recorded and replayed moves side by side. Keep
rec_ports.py and the IMU recording running into the same session.

Dry run by default (prints the plan); --run sends it through the driver's
MovJ service. The arm must be enabled, still, and at the first move's start.

    python3 movj_replay.py SESSION --start 13600 --end 13660 --run
"""
import argparse
import csv
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dobot_proto as dp  # noqa: E402

LIMIT_V = np.array([191, 191, 191, 234, 234, 234], float)    # deg/s, program moves
LIMIT_A = np.array([200, 200, 200, 1000, 1000, 1000], float)  # deg/s^2


def load(session, start, end):
    rows = list(csv.DictReader(open(os.path.join(session, 'ports', 'realtime.csv'))))
    t = np.array([float(r['host_t']) for r in rows])
    keep = (t >= start) & (t <= end)
    t = t[keep]

    def arr(name):
        return np.array([[float(r['%s_%d' % (name, i)]) for i in range(1, 7)] for r in rows])[keep]
    return t, arr('q_target'), arr('qd_target'), arr('qdd_target')


def rdp(q, tol):
    """Indices of the points that keep q (samples x joints) within tol of the
    chords between them."""
    keep = {0, len(q) - 1}
    stack = [(0, len(q) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        chord = q[b] - q[a]
        n = np.linalg.norm(chord)
        rel = q[a + 1:b] - q[a]
        if n > 1e-9:
            rel = rel - np.outer(rel @ chord / n ** 2, chord)
        d = np.linalg.norm(rel, axis=1)
        k = int(np.argmax(d))
        if d[k] > tol:
            keep.add(a + 1 + k)
            stack += [(a, a + 1 + k), (a + 1 + k, b)]
    return sorted(keep)


def moves(t, q, qd):
    moving = np.abs(qd).max(axis=1) > 1.0
    edges = np.flatnonzero(np.diff(moving.astype(int)))
    out = []
    for e in edges:
        if not moving[e]:                       # a start; its end is the next edge
            later = edges[edges > e]
            if len(later) and np.abs(q[later[0] + 1] - q[e]).max() > 0.5:
                out.append((e, later[0] + 1))
    return out


def plan(t, q, qd, qdd, tol):
    """Per move: (start index, [(via index, v %, a %), ...])."""
    out = []
    for a, b in moves(t, q, qd):
        idx = [a + i for i in rdp(q[a:b + 1], tol)]
        vias = []
        for i0, i1 in zip(idx, idx[1:]):
            v = 100 * (np.abs(qd[i0:i1 + 1]) / LIMIT_V).max()
            acc = 100 * (np.abs(qdd[i0:i1 + 1]) / LIMIT_A).max()
            vias.append((i1, float(np.clip(np.ceil(v), 1, 100)), float(np.clip(np.ceil(acc), 1, 100))))
        out.append((a, vias))
    return out


def read_marks(session):
    path = os.path.join(session, 'marks.txt')
    if not os.path.exists(path):
        return []
    return [(float(a), b) for a, b in (line.split() for line in open(path) if line.strip())]


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('session')
    p.add_argument('--start', type=float, default=0.0, help='monotonic s, recorded moves from')
    p.add_argument('--end', type=float, default=1e12, help='monotonic s, recorded moves until')
    p.add_argument('--tol', type=float, default=1.0, help='deg, via points within this of the path')
    p.add_argument('--cp', type=int, default=50, help='MovJ blending, 0-100')
    p.add_argument('--dwell', type=float, default=1.5, help='s between moves')
    p.add_argument('--run', action='store_true')
    args = p.parse_args()

    t, q, qd, qdd = load(args.session, args.start, args.end)
    marks = read_marks(args.session)
    moves_ = plan(t, q, qd, qdd, args.tol)
    names = []
    for k, (a, vias) in enumerate(moves_):
        under = [n for m, n in marks if m <= t[a + 1]]     # its first moving packet
        names.append('m%02d:%s' % (k, under[-1] if under else '-'))
        print('%-28s %5.2f s, %d via: %s' % (
            names[-1], t[vias[-1][0]] - t[a], len(vias),
            ' '.join('v%g/a%g' % (v, acc) for _, v, acc in vias)))
    if not args.run:
        return

    import rclpy
    from dobot_msgs_v4.srv import MovJ
    from movj_vs_fjt import Bench, wait_motion
    rt = dp.RealtimeReader(os.environ.get('DOBOT_IP', dp.DEFAULT_IP))
    rt.start()
    rt.wait_first()
    pkt = rt.current(max_age=0.5)
    first = q[moves_[0][0]]
    off = np.abs(np.array(pkt['q_actual']) - first).max()
    if pkt['robot_mode'] != 5 or max(abs(v) for v in pkt['qd_actual']) > 0.1 or off > 1.0:
        raise SystemExit('the arm must be enabled, still and at the first move\'s start: %s, '
                         '%.1f deg from it' % (dp.mode_name(pkt['robot_mode']), off))
    if input("Clear workspace, e-stop in hand? Type 'yes': ").strip() != 'yes':
        raise SystemExit('cancelled')
    rclpy.init()
    bench = Bench()
    if not bench.movj.wait_for_service(timeout_sec=10):
        raise SystemExit('no MovJ service')
    marks_path = os.path.join(args.session, 'marks.txt')
    for name, (a, vias) in zip(names, moves_):
        with open(marks_path, 'a') as f:
            f.write('%.6f %s\n' % (dp.now(), name))
        for n, (i, v, acc) in enumerate(vias):
            req = MovJ.Request(
                mode=True, a=q[i][0], b=q[i][1], c=q[i][2], d=q[i][3], e=q[i][4], f=q[i][5],
                param_value=['v=%g' % v, 'a=%g' % acc] + (['cp=%d' % args.cp] if n < len(vias) - 1 else []))
            fut = bench.movj.call_async(req)
            rclpy.spin_until_future_complete(bench, fut, timeout_sec=5.0)
            r = fut.result()
            if r is None or r.res != 0:
                raise SystemExit('%s: MovJ refused: %s' % (name, r.robot_return if r else 'no reply'))
        if not wait_motion(rt):
            raise SystemExit('%s did not finish (mode %s)' % (name, rt.current()['robot_mode']))
        print('%s done' % name, flush=True)
        time.sleep(args.dwell)
    bench.destroy_node()
    rclpy.shutdown()
    rt.stop()


if __name__ == '__main__':
    main()
