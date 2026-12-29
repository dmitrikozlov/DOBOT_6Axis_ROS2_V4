#!/usr/bin/env python3
"""T27: one drover leg as drover's ServoJ stream and as one MovS, at full speed. MOTION TEST.

  legs SESSION [--pick N --leg LEG.json]        Mac or VM (drover's kinematics)
      The fruit legs of a Start that rec_ports.py recorded into SESSION/ports:
      moves whose commanded tool tip ends in a hard_stop_m line along the
      tool's axis. Each with how close the commanded path and the arm passed T,
      and how far from H the arm came to rest. --pick writes one leg: its
      commanded joints every 24 ms, T, H and the MovS points.
  servoj LEG.json                               Pi; drover-arm up, drover-harvester stopped
      The leg as one FollowJointTrajectory goal, as drover streams it. A stop
      run cancels the goal as the arm passes T, as drover's touch stop does.
  movs LEG.json                                 Pi; every drover service stopped
      The leg as one MovS through the leg's joint points. A stop run sends
      Stop() as the arm passes T. A first run at --check-v must stay within
      --max-off deg of the leg, or nothing faster runs.
  report LEG.json DIR...                        Mac or VM
      Per run: how close the tool tip passed T and came to rest from H, the
      move's time, and after a stop signal the speed then, the reaction (the
      speed 10 % under the same method's full runs there), the time and travel
      to rest; peak joint acceleration and jerk over Level 2's limits.

H is where the commanded leg ends, T is hard_stop_m before it along the
tool's axis (create_touch_pose). The commanded path cuts the corner at T
(the jerk limit averages over 0.2 s), so the MovS points are the commanded
path's, placed by its bends, up to CUT_S before T, then T, two points on the
line and H, solved with drover's kinematics. Between runs the arm goes back
along the leg, reversed and --back times slower.
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dobot_proto as dp  # noqa: E402

SRC = os.path.normpath(os.path.join(HERE, '..', '..', '..'))       # ros2_ws/src
TASK_PARAMS = os.path.join(SRC, 'drover', 'config', 'task_params.yaml')
URDF = os.path.join(SRC, 'dobot_ros2_driver', 'dobot_rviz', 'urdf', 'cr5_robot.urdf')
TOOL_INDEX = 2              # drover's controller tool (arm_control tool_index)
PERIOD = 0.024              # the driver's command period, s
CUT_S = 0.1                 # half the jerk limit's averaging window, s
LINE_POINTS = (0.01, 0.02)  # m past T: MovS points on the line between T and H
MAX_POINTS = 50             # MovS's limit
MAX_CHARS = 1448            # one TCP segment: the controller parses each segment it receives as a command
DENSE = 0.002               # s between points of the path the arm is tracked along
STILL_MM_S = 2.0
MOVING_MM_S = 5.0


# --- kinematics and the leg (Mac or VM) ---

def kinematics(arm_model):
    """Return drover's tool tip FK (joints rad, N x 6 -> tips m, flange rotations), hard_stop_m and the model id.

    arm_model is the arm's arm_kinematics.yaml, the correction MoveIt plans with; a missing file is the nominal URDF.
    """
    sys.path.insert(0, os.path.join(SRC, 'drover'))
    from drover import arm_kinematics
    text = open(TASK_PARAMS).read()

    def value(key):
        return float(re.search(r'^\s*%s:\s*([-\d.eE]+)' % key, text, re.M).group(1))
    tool = np.array([value('tool_offset_' + c) for c in 'xyz'])
    chain, kin = arm_kinematics.active_chain(URDF, arm_model)

    def fk(q):
        R, t = chain.frames(np.atleast_2d(q))
        return t + np.einsum('nij,j->ni', R, tool), R
    return fk, value('hard_stop_m'), arm_kinematics.model_id(kin)


def solve(fk, q_deg, p, R_goal):
    """Return joints (deg) near q_deg that put the tool tip at p (m) with flange rotation R_goal."""
    from scipy.spatial.transform import Rotation
    q, eps = np.radians(np.asarray(q_deg, float)), 1e-7
    for _ in range(50):
        P, R = fk(q)
        e = np.concatenate([p - P[0], Rotation.from_matrix(R_goal @ R[0].T).as_rotvec()])
        if np.linalg.norm(e) < 1e-10:
            break
        Ps, Rs = fk(q + np.vstack([np.zeros(6), np.eye(6) * eps]))
        J = np.vstack([(Ps[1:] - Ps[0]).T,
                       np.array([Rotation.from_matrix(r @ Rs[0].T).as_rotvec() for r in Rs[1:]]).T]) / eps
        q = q + np.linalg.lstsq(J, e, rcond=None)[0]
    if np.linalg.norm(e) > 1e-8:
        raise SystemExit('no joints for the tool tip at %s' % np.round(p, 4))
    return np.degrees(q)


def joints(q):
    """Return MovS's joint point list for joint rows q (deg).

    The first row, the arm's position, goes to 0.0001 deg: MovS refuses a start 0.0005 deg off it (alarm 149).
    """
    return ','.join('joint={%s}' % ','.join(('%.4f' if k == 0 else '%.3f') % v for v in p) for k, p in enumerate(q))


def densify(t, q, step=DENSE):
    """Return times and joints every step s along the timed joints."""
    td = np.append(np.arange(0.0, t[-1], step), t[-1])
    return td, np.stack([np.interp(td, t, q[:, j]) for j in range(q.shape[1])], 1)


def by_bends(q, n, k=0.3):
    """Return n points (deg) along joint path q, closer where it bends, its ends among them."""
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(np.radians(q), axis=0), axis=1))])
    keep = np.concatenate([[True], np.diff(s) > 1e-9])
    s, q = s[keep], q[keep]
    u = np.linspace(0, s[-1], 2000)
    Q = np.stack([np.interp(u, s, np.radians(q[:, j])) for j in range(6)], 1)
    w = 1.0 + k * np.linalg.norm(np.gradient(np.gradient(Q, u, axis=0), u, axis=0), axis=1)
    cum = np.concatenate([[0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(u))])
    us = np.interp(np.linspace(0, cum[-1], n), cum, u)
    return np.stack([np.interp(us, s, q[:, j]) for j in range(6)], 1)


def fruit_line(fk, hard_stop, q):
    """Return T, H (m) and the tool's axis at H if joint path q (deg) ends in a fruit's line, else None."""
    tips, R = fk(np.radians(q))
    H, z = tips[-1], R[-1][:, 2]
    rel = tips[np.linalg.norm(tips - H, axis=1) <= 0.6 * hard_stop] - H
    if len(rel) < 3 or np.linalg.norm(rel, axis=1).max() < 0.4 * hard_stop:
        return None
    off = np.linalg.norm(rel - np.outer(rel @ z, z), axis=1).max()
    # the jerk limit's 0.2 s average bends drover's line by up to ~2 mm; survey moves are 7 mm or more off
    return (H - hard_stop * z, H, z) if off < 3e-3 and (rel @ z).min() < -0.4 * hard_stop else None


def read_feed(path):
    """Return a realtime.csv's columns, repeated packets dropped; 't' on the controller's clock in host s.

    The controller's ms stamp, put on the host clock by its least delayed packet.
    """
    rows = list(csv.DictReader(open(path)))
    c = np.array([float(r['controller_timer']) for r in rows]) / 1000.0
    keep = np.concatenate([[True], np.diff(c) > 0])
    rows, c = [r for r, k in zip(rows, keep) if k], c[keep]
    h = np.array([float(r['host_t']) for r in rows])
    out = {'t': c + np.min(h - c), 'host_t': h, 'rows': rows}
    for name in ('q_target', 'qd_target', 'qdd_target', 'q_actual'):
        out[name] = np.array([[float(r['%s_%d' % (name, i)]) for i in range(1, 7)] for r in rows])
    return out


def tip_speed(t, tips):
    """Return the tool tip's speed (mm/s) at each sample, by differences over four samples."""
    v = np.zeros(len(t))
    if len(t) > 4:
        v[2:-2] = 1000 * np.linalg.norm(tips[4:] - tips[:-4], axis=1) / (t[4:] - t[:-4])
    return v


def cmd_legs(args):
    import fjt_replay
    from movj_replay import moves
    fk, hard_stop, model = kinematics(args.arm_model)
    print('arm model', model)
    feed = read_feed(os.path.join(args.session, 'ports', 'realtime.csv'))
    found = moves(feed['host_t'], feed['q_target'], feed['qd_target'])
    print('%3s %10s %6s %8s %9s %9s %9s' % (
        'n', 'host s', 'move s', 'peak', 'cmd at T', 'arm at T', 'arm at H'))
    legs = {}
    for n, (a, b) in enumerate(found):
        grid, qs = fjt_replay.path(feed['rows'][max(a - 2, 0):b + 3], 1.0)
        line = fruit_line(fk, hard_stop, qs)
        if line is None:
            continue
        T, H, z = line
        end = min(found[n + 1][0] if n + 1 < len(found) else len(feed['t']), b + 60)
        tips = fk(np.radians(feed['q_actual'][a:end]))[0]
        v = tip_speed(feed['t'][a:end], tips)
        rest = min(int(np.flatnonzero(v > STILL_MM_S)[-1]) + 1 if (v > STILL_MM_S).any() else 0, len(v) - 1)
        cmd = fk(np.radians(densify(grid, qs)[1]))[0]
        legs[n] = (grid, qs, line)
        print('%3d %10.2f %6.2f %8.0f %9.2f %9.2f %9.2f' % (
            n, feed['host_t'][a], feed['t'][a + rest] - feed['t'][a], v.max(),
            1000 * np.linalg.norm(cmd - T, axis=1).min(), 1000 * np.linalg.norm(tips - T, axis=1).min(),
            1000 * np.linalg.norm(tips[rest] - H)))
    print('peak: the tool tip, mm/s; at T: closest pass, mm; at H: rest, mm')
    if args.pick is None:
        return
    grid, qs, (T, H, z) = legs[args.pick]
    td, qd = densify(grid, qs)
    kT = int(np.argmin(np.linalg.norm(fk(np.radians(qd))[0] - T, axis=1)))
    R_H = fk(np.radians(qs[-1]))[1][0]
    line = [solve(fk, qd[kT], T, R_H)]
    for d in LINE_POINTS:
        line.append(solve(fk, line[-1], T + d * z, R_H))
    line.append(qs[-1])
    tail = 'MovS(,user=0,tool=%d,a=100,speed=100,freq=1)' % TOOL_INDEX
    for n in range(MAX_POINTS - len(line), 1, -1):
        cross = by_bends(qs[grid <= td[kT] - CUT_S], n)
        points = np.vstack([cross, line])
        if len(joints(points)) + len(tail) <= MAX_CHARS:
            break
    tips = fk(np.radians(points))[0]
    leg = {'source': os.path.abspath(args.session), 'move': args.pick, 'period': PERIOD, 'arm_model': model,
           't': grid.tolist(), 'q': qs.tolist(), 't_T': float(td[kT]),
           'T': T.tolist(), 'H': H.tolist(), 'axis': z.tolist(), 'movs': points.tolist(),
           'movs_T': len(cross)}
    json.dump(leg, open(args.leg, 'w'), indent=1)
    print('leg %d -> %s: %.2f s, %d MovS points (%d on the crossing), T at %.3f s; '
          'the MovS points off T and H by %.3f and %.3f mm' % (
              args.pick, args.leg, grid[-1], len(points), len(cross), td[kT],
              1000 * np.linalg.norm(tips[len(cross)] - T), 1000 * np.linalg.norm(tips[-1] - H)))


# --- on the arm (Pi) ---

class Track:
    """Follow the arm along the leg's commanded joint path."""

    def __init__(self, leg):
        td, self.q = densify(np.array(leg['t']), np.array(leg['q']))
        self.k_T = int(np.searchsorted(td, leg['t_T']))
        self.k = 0

    def passed_T(self, q_actual):
        """Return whether q_actual (deg) is at or past T along the path."""
        lo, hi = max(self.k - 10, 0), min(self.k + 300, len(self.q))
        self.k = lo + int(np.argmin(np.linalg.norm(self.q[lo:hi] - q_actual, axis=1)))
        return self.k >= self.k_T

    def off(self, packets):
        """Return the arm's largest distance (deg, all joints) from the path in packets."""
        qa = np.array([p['q_actual'] for _, p in packets])
        return float(max(np.linalg.norm(self.q - x, axis=1).min() for x in qa))


def backward(t, q, q_now, slower):
    """Return times and joints from q_now back along the timed path to its start, slower times slower."""
    k = max(int(np.argmin(np.linalg.norm(q - q_now, axis=1))), 1)
    return (np.concatenate([[0.0], slower * (t[k] - t[k - 1::-1])]),
            np.vstack([q_now, q[k - 1::-1]]))


def wait_still(rt, timeout=10.0):
    """Wait until every joint has moved under 0.2 deg/s for 0.3 s (at rest the feed reads up to ~0.11)."""
    deadline, since = dp.now() + timeout, None
    while dp.now() < deadline:
        pkt = rt.current(max_age=0.5)
        if pkt['robot_mode'] in dp.ERROR_MODES:
            raise RuntimeError(dp.mode_name(pkt['robot_mode']))
        if max(abs(v) for v in pkt['qd_actual']) < 0.2:
            since = since or dp.now()
            if dp.now() - since > 0.3:
                return
        else:
            since = None
        time.sleep(0.005)
    raise RuntimeError('the arm did not come to rest')


def save_run(s, results, name, kind, packets, **times):
    dp.write_realtime_csv(os.path.join(s.run_dir(name), 'realtime.csv'), packets)
    results.append({'run': name, 'kind': kind, **times})
    s.log('  %s: %d packets%s' % (name, len(packets), '' if times.get('t_sig') is None else
                                  ', signal %.0f ms after the send' % (1000 * (times['t_sig'] - times['t_send']))))


def cmd_servoj(args, leg):
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from movj_vs_fjt import NAMES, Bench, dur, wait_motion
    from trajectory_msgs.msg import JointTrajectoryPoint

    def send(bench, t, q):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = NAMES
        g.trajectory.points = [JointTrajectoryPoint(positions=[math.radians(v) for v in qk],
                                                    time_from_start=dur(tk)) for tk, qk in zip(t, q)]
        f = bench.fjt.send_goal_async(g)
        rclpy.spin_until_future_complete(bench, f, timeout_sec=5.0)
        if f.result() is None or not f.result().accepted:
            raise RuntimeError('goal rejected')
        return f.result()

    def follow(bench, handle, timeout, track=None):
        """Spin until the goal ends; with track, cancel it as the arm passes T and return when."""
        done, t_sig, start = handle.get_result_async(), None, dp.now()
        while not done.done() and dp.now() - start < timeout:
            rclpy.spin_once(bench, timeout_sec=0.002)
            if track and t_sig is None and track.passed_T(rt.current(max_age=0.5)['q_actual']):
                t_sig = dp.now()
                handle.cancel_goal_async()
        return t_sig

    t, q = np.array(leg['t']), np.array(leg['q'])
    s = dp.Session(args.out, 't27_servoj', args)
    rt = dp.RealtimeReader(args.ip)
    rt.start()
    rt.wait_first()
    pkt = rt.current(max_age=0.5)
    if pkt['robot_mode'] != 5:
        raise SystemExit('the arm must be enabled and idle: %s' % dp.mode_name(pkt['robot_mode']))
    off = np.abs(np.array(pkt['q_actual']) - q[0]).max()
    dp.confirm(['leg %s from %s: %.2f s, %d points every %.0f ms' % (
        leg['move'], leg['source'], t[-1], len(t), 1000 * PERIOD),
        'runs: %s; back along the leg %g times slower' % (' '.join(args.runs), args.back),
        'the arm is %.2f deg from the leg\'s start%s' % (off, ': MovJ there at v=10 a=10' if off > 0.05 else '')],
        args.yes, s.log)
    rclpy.init()
    bench = Bench()
    if not (bench.fjt.wait_for_server(timeout_sec=10) and bench.movj.wait_for_service(timeout_sec=10)):
        raise SystemExit('no FJT server or MovJ service: is drover-arm running?')
    results = []
    try:
        if off > 0.05:
            r = bench.call_movj(list(q[0]), 10, 10)
            if r is None or r.res != 0 or not wait_motion(rt):
                raise RuntimeError('the MovJ to the leg\'s start failed')
            wait_still(rt)
        for k, kind in enumerate(args.runs):
            name = '%02d_%s' % (k, kind)
            i0, t_send = rt.index(), dp.now()
            t_sig = follow(bench, send(bench, t, q), t[-1] + 10, Track(leg) if kind == 'stop' else None)
            wait_still(rt)
            save_run(s, results, name, kind, rt.slice(i0), t_send=t_send, t_sig=t_sig)
            tb, qb = backward(t, q, np.array(rt.current(max_age=0.5)['q_actual']), args.back)
            follow(bench, send(bench, tb, qb), tb[-1] + 10)
            wait_still(rt)
    except (KeyboardInterrupt, RuntimeError) as e:
        s.log('stopping: %s' % (e or 'interrupted'))
    finally:
        dp.write_json(os.path.join(s.dir, 'results.json'), results)
        bench.destroy_node()
        rclpy.shutdown()
        rt.stop()


def cmd_movs(args, leg):
    def angles():
        reply = dash.query('GetAngle()')
        q = [float(x) for x in reply.raw[reply.raw.find('{') + 1:reply.raw.find('}')].split(',')]
        if reply.err != 0 or len(q) != 6:
            raise RuntimeError('GetAngle failed: %s' % reply.raw)
        return np.array(q)

    def send(cmd):
        if len(cmd) > MAX_CHARS:
            raise RuntimeError('command of %d characters, over %d' % (len(cmd), MAX_CHARS))
        reply = dash.query(cmd)
        s.log('  %s -> %s' % (cmd if len(cmd) < 200 else cmd[:80] + ' ... ' + cmd[-60:], reply.raw[:120]))
        if reply.err != 0:
            raise RuntimeError('refused: %s' % reply.raw[:120])

    def wait_done(started):
        """Wait for a queued move to start (unless started), then for ENABLE."""
        deadline = dp.now() + (0.0 if started else 2.0)
        while dp.now() < deadline and rt.current(max_age=0.5)['robot_mode'] == 5:
            time.sleep(0.005)
        mode = dp.wait_idle(dash, rt, timeout=30.0, log=s.log)
        if mode in dp.ERROR_MODES:
            raise RuntimeError('%s: %s' % (dp.mode_name(mode), dash.query('GetErrorID()').raw))
        wait_still(rt)

    def movs(q, v, slow):
        if args.mm_s:
            return 'MovS(%s,user=0,tool=%d,a=%d,speed=%g,freq=1)' % (joints(q), TOOL_INDEX, 20 if slow else 100, v)
        return 'MovS(%s,user=0,tool=%d,a=%g,v=%g,freq=1)' % (joints(q), TOOL_INDEX, v, v)

    points = np.array(leg['movs'])
    s = dp.Session(args.out, 't27_movs', args)
    dash, rt = dp.connect(args, s.log)
    q0 = np.array(dp.preflight(dash, rt, s.log))
    s.log('SpeedFactor(100): %s' % dash.query('SpeedFactor(100)').raw)
    off = np.abs(q0 - points[0]).max()
    near = max(int(np.argmin(np.linalg.norm(points - q0, axis=1))), 3)
    on_leg = np.abs(points[near] - q0).max() < 0.05
    runs = ['check'] + args.runs
    dp.confirm(['leg %s from %s: MovS through %d joint points, %d characters' % (
        leg['move'], leg['source'], len(points), len(movs(points, 100, False))),
        'runs: %s (check at %g, the rest at %g); back by MovS at %g (%s)' % (
            ' '.join(runs), args.check_v, args.v, args.back_v, 'mm/s' if args.mm_s else 'v=a= %'),
        'the arm is %.2f deg from the leg\'s start%s' % (off, ': back along the leg by MovS' if off > 0.05 and on_leg
                                                         else ': MovJ there at v=10 a=10' if off > 0.05 else '')],
        args.yes, s.log)
    results, name, i0 = [], None, None
    try:
        if off > 0.05 and on_leg:
            send(movs(np.vstack([q0, points[near - 1::-1]]), args.back_v, True))
            wait_done(False)
        elif off > 0.05:
            send('MovJ(joint={%s},a=10,v=10,cp=0)' % ','.join('%.4f' % v for v in points[0]))
            wait_done(False)
        for k, kind in enumerate(runs):
            name = '%02d_%s' % (k, kind)
            track = Track(leg)
            i0, t_send, t_sig = rt.index(), dp.now(), None
            send(movs(np.vstack([angles(), points[1:]]), args.check_v if kind == 'check' else args.v, kind == 'check'))
            while kind == 'stop' and dp.now() - t_send < 30:
                pkt = rt.current(max_age=0.5)
                if pkt['robot_mode'] in dp.ERROR_MODES:
                    break
                if track.passed_T(pkt['q_actual']):
                    t_sig = dp.now()
                    send('Stop()')
                    break
                time.sleep(0.001)
            wait_done(kind == 'stop')
            packets = rt.slice(i0)
            save_run(s, results, name, kind, packets, t_send=t_send, t_sig=t_sig)
            name = None
            if kind == 'check':
                worst = track.off(packets)
                s.log('  off the leg by up to %.3f deg (limit %.3f)' % (worst, args.max_off))
                if worst > args.max_off:
                    raise RuntimeError('the MovS left the leg')
            q_now = angles()
            j = max(int(np.argmin(np.linalg.norm(points - q_now, axis=1))), 3)
            send(movs(np.vstack([q_now, points[j - 1::-1]]), args.back_v, True))
            wait_done(False)
    except (KeyboardInterrupt, RuntimeError) as e:
        s.log('stopping: %s; Stop(): %s' % (e or 'interrupted', dash.query('Stop()').raw))
        if name:
            save_run(s, results, name + '_failed', kind, rt.slice(i0), t_send=t_send, t_sig=t_sig)
    finally:
        dp.write_json(os.path.join(s.dir, 'results.json'), results)
        if any(r['kind'] == 'stop' for r in results):
            s.log('A MovS was halted by Stop(): disable and enable the arm before drover streams again.')
        rt.stop()
        dash.close()


# --- report (Mac or VM) ---

def joint_peaks(t, qdd):
    """Return the peak joint acceleration and jerk over Level 2's limits."""
    from t26_blend_stop import ACCEL_LIMIT, JERK_LIMIT, JERK_STRIDE
    k = JERK_STRIDE
    jerk = np.abs(qdd[k:] - qdd[:-k]) / (t[k:] - t[:-k])[:, None]
    return (round(float((np.abs(qdd) / ACCEL_LIMIT).max()), 2),
            round(float((jerk / JERK_LIMIT).max()), 2) if len(t) > k else None)


def analyse(fk, leg, ref, feed, run):
    """Return one run's numbers; ref holds the leg's commanded tips and their arc (m)."""
    T, H = np.array(leg['T']), np.array(leg['H'])
    tips = fk(np.radians(feed['q_actual']))[0]
    target = fk(np.radians(feed['q_target']))[0]
    t, v = feed['t'], tip_speed(feed['t'], tips)
    moving = np.flatnonzero(v > MOVING_MM_S)
    if not len(moving):
        return {'error': 'the arm did not move'}, None
    start, rest = moving[0], int(np.flatnonzero(v > STILL_MM_S)[-1]) + 1
    rest = min(rest, len(t) - 1)
    near = np.array([np.argmin(np.linalg.norm(ref['tips'] - p, axis=1)) for p in tips])
    along = ref['arc'][near]
    out = {'target_at_T_mm': round(1000 * np.linalg.norm(target - T, axis=1).min(), 2),
           'arm_at_T_mm': round(1000 * np.linalg.norm(tips - T, axis=1).min(), 2),
           'start_ms': round(1000 * (t[start] - run['t_send'])),
           'move_s': round(t[rest] - t[start], 3),
           'peak_mm_s': round(float(v.max())),
           'accel_x': None, 'jerk_x': None}
    out['accel_x'], out['jerk_x'] = joint_peaks(t, feed['qdd_target'])
    t_sig = run.get('t_sig')
    if t_sig is None:
        out['arm_at_H_mm'] = round(1000 * np.linalg.norm(tips[rest] - H), 2)
    else:
        k = int(np.searchsorted(t, t_sig))
        out.update({'v_signal_mm_s': round(float(np.interp(t_sig, t, v))),
                    'stop_ms': round(1000 * (t[rest] - t_sig)),
                    'travel_mm': round(1000 * (along[rest] - np.interp(t_sig, t, along)), 1),
                    'rest_past_T_mm': round(1000 * (along[rest] - ref['arc_T']), 1),
                    'react_ms': None})
        if run.get('ref') is not None:
            a_ref, v_ref = run['ref']
            slow = np.flatnonzero(v[k:rest + 1] < 0.9 * np.interp(along[k:rest + 1], a_ref, v_ref))
            if len(slow):
                out['react_ms'] = round(1000 * (t[k + slow[0]] - t_sig))
    return out, (along[start:rest + 1], v[start:rest + 1])


def cmd_report(args):
    leg = json.load(open(args.leg))
    fk, _, model = kinematics(args.arm_model)
    if model != leg['arm_model']:
        sys.exit('arm model %s, the leg was made with %s' % (model, leg['arm_model']))
    td, qd = densify(np.array(leg['t']), np.array(leg['q']))
    tips = fk(np.radians(qd))[0]
    arc = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(tips, axis=0), axis=1))])
    ref = {'tips': tips, 'arc': arc, 'arc_T': float(np.interp(leg['t_T'], td, arc))}
    for d in args.dirs:
        runs = json.load(open(os.path.join(d, 'results.json')))
        feeds = {r['run']: read_feed(os.path.join(d, r['run'], 'realtime.csv')) for r in runs}
        curves = [analyse(fk, leg, ref, feeds[r['run']], r)[1] for r in runs if r['kind'] == 'full']
        curves = [c for c in curves if c is not None]
        print('\n%s' % d)
        for r in runs:
            if r['kind'] == 'stop' and curves:
                a, v = curves[0]
                r['ref'] = (a[np.argsort(a)], v[np.argsort(a)])
            out, _ = analyse(fk, leg, ref, feeds[r['run']], r)
            print('  %-10s %s' % (r['run'], ', '.join('%s %s' % kv for kv in out.items())))


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest='step', required=True)
    a = sub.add_parser('legs')
    a.add_argument('session')
    a.add_argument('--pick', type=int, help='the leg (n) to write')
    a.add_argument('--leg', default='leg.json')
    for step in ('servoj', 'movs'):
        a = sub.add_parser(step)
        a.add_argument('leg')
        a.add_argument('--ip', default=dp.DEFAULT_IP)
        a.add_argument('--out', default='results')
        a.add_argument('--runs', nargs='*', default=['full'] * 3 + ['stop'] * 3, choices=('full', 'stop'))
        a.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    sub.choices['servoj'].add_argument('--back', type=float, default=3.0, help='times slower back')
    m = sub.choices['movs']
    m.add_argument('--v', type=float, default=100.0, help='MovS v= and a= (%%)')
    m.add_argument('--mm-s', action='store_true',
                   help='--v, --check-v and --back-v are speed= in mm/s; a= is 100, or 20 for the check and back')
    m.add_argument('--check-v', type=float, default=20.0, help='the first run\'s v= and a= (%%)')
    m.add_argument('--max-off', type=float, default=0.3, help='deg off the leg allowed in the check')
    m.add_argument('--back-v', type=float, default=20.0, help='v= and a= of the MovS back (%%)')
    a = sub.add_parser('report')
    a.add_argument('leg')
    a.add_argument('dirs', nargs='+')
    for step in ('legs', 'report'):
        sub.choices[step].add_argument('--arm-model', default='/etc/drover/calibration/arm_kinematics.yaml',
                                       help="the arm's arm_kinematics.yaml (a copy from the Pi)")
    args = p.parse_args()
    if args.step == 'legs':
        cmd_legs(args)
    elif args.step == 'report':
        cmd_report(args)
    else:
        leg = json.load(open(args.leg))
        (cmd_servoj if args.step == 'servoj' else cmd_movs)(args, leg)


if __name__ == '__main__':
    main()
