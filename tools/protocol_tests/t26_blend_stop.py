#!/usr/bin/env python3
"""T26: blending between queued MovL and MovJ, MovS, and how fast Stop() and Pause() halt them. MOTION TEST.

Answers what Dobot's documents leave open (V4.6.5, 平滑过渡参数):
  - does a MovL blend into the next MovL with r= (radius, mm) or cp= (ratio),
    how far does the tool pass from the via point, and does cp's corner change
    with speed;
  - does a MovJ blend into a MovL, a MovL into a MovJ, a MovJ into a MovJ;
  - how long Stop() and Pause() take to halt a MovL, MovJ or MovS, and how far
    the tool goes after them;
  - does the firmware take MovS, and does its path pass its points.

All moves start where the tool stands, P0, and stay in a horizontal square of
--side mm: a corner run queues P0 -> P1 = P0 + side*u1 -> P2 = P1 + side*u2;
a stop run goes P0 -> P1 and is halted once the tool is --stop-at of the way;
a MovS run follows four points from P0 to P1, bowed toward u2 by side/5.
Joint targets come from the controller's InverseKin nearest the arm's joints.
After each run a MovJ (no blend) takes the arm back to its start joints.

A run is "<moves>:<blend>@<speed>", the speed in mm/s for MovL and MovS
(MovJ takes --movj-v):
    LL:r20@250    MovL to P1 with r=20, then MovL to P2
    JL:cp100      MovJ to P1 with cp=100, then MovL to P2 (at --speed-default)
    stop:L@250    MovL to P1, Stop() on the way (pause:... sends Pause())
    S@100         MovS through four points (stop:S@100 halts it)

    python3 t26_blend_stop.py --dir1=1,0,0 --dir2=0,1,0 --side 100

drover-arm must be stopped (port 29999 takes one client). A MovJ ended by
Stop() has made a later ServoJ stream move toward zero
(docs/dobot_servoj_first_stream.md): disable and enable the arm before drover
runs again.
"""
import math
import re
import time

import dobot_proto as dp

CORNER_RUNS = ['LL:cp0@250', 'LL:r10@250', 'LL:r30@250', 'LL:cp50@100', 'LL:cp50@250',
               'LL:cp100@100', 'LL:cp100@250', 'JL:cp100', 'LJ:cp100@250', 'JJ:cp100']
STOP_RUNS = ['stop:L@250', 'pause:L@250', 'stop:J', 'pause:J']
MOVS_RUNS = ['S@100', 'stop:S@100']
STILL_MM_S = 2.0        # the tool slower than this has stopped
MOVING_MM_S = 5.0       # and faster than this moves
JERK_STRIDE = 3         # feed packets (~8.2 ms each) per difference, as drover's 24 ms commands
# Level 2 playback limits (settings/playback/safeJoint.json), deg/s^2 and deg/s^3
ACCEL_LIMIT = (200, 200, 200, 1000, 1000, 1000)
JERK_LIMIT = (2000, 2000, 2000, 10000, 10000, 10000)


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def scale(a, k):
    return [x * k for x in a]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(text):
    v = [float(x) for x in text.split(',')]
    return scale(v, 1.0 / norm(v))


def numbers(text):
    return [float(v) for v in re.findall(r'-?\d+(?:\.\d+)?(?:[eE]-?\d+)?', text)]


def to_segment(p, a, b):
    """Return p's distance from the segment a-b."""
    ab = sub(b, a)
    k = max(0.0, min(1.0, dot(sub(p, a), ab) / dot(ab, ab)))
    return norm(sub(p, add(a, scale(ab, k))))


def parse_run(text, speed_default):
    """Return (kind, moves, blend, speed) from a run's text."""
    body, _, speed = text.partition('@')
    speed = float(speed) if speed else speed_default
    if body.startswith(('stop:', 'pause:')):
        kind, moves = body.split(':')
        return kind, moves, 'cp0', speed
    moves, _, blend = body.partition(':')
    if moves == 'S':
        return 'movs', moves, 'cp0', speed
    if len(moves) != 2 or set(moves) - set('LJ') or not re.fullmatch(r'(cp|r)\d+', blend or ''):
        raise SystemExit(f'cannot read run {text!r}')
    if moves[0] == 'J' and blend.startswith('r'):
        raise SystemExit(f'{text}: MovJ takes no r= (Dobot: joint moves blend by cp only)')
    return 'corner', moves, blend, speed


def speeds(packets):
    """Return the tool's speed (mm/s) at each packet, from its neighbours."""
    out = [0.0] * len(packets)
    for i in range(1, len(packets) - 1):
        (t0, a), (t1, b) = packets[i - 1], packets[i + 1]
        if t1 > t0:
            out[i] = norm(sub(b['tool_vector_actual'][:3], a['tool_vector_actual'][:3])) / (t1 - t0)
    return out


def joint_peaks(packets):
    """Return the controller's target acceleration and jerk peaks over the Level 2 limits.

    From the feed's qdd_target: differencing q_target amplifies its sampling noise many times.
    """
    k = JERK_STRIDE
    acc, jerk = 0.0, 0.0
    for i, (t, p) in enumerate(packets):
        acc = max(acc, max(abs(a) / lim for a, lim in zip(p['qdd_target'], ACCEL_LIMIT)))
        if i + k < len(packets) and packets[i + k][0] > t:
            h = packets[i + k][0] - t
            later = packets[i + k][1]['qdd_target']
            jerk = max(jerk, max(abs(b - a) / h / lim for a, b, lim in zip(p['qdd_target'], later, JERK_LIMIT)))
    return round(acc, 2), round(jerk, 2)


def timing(packets, v, t_send):
    """Return the move's start delay, its motion time and the RUNNING tail after it (ms)."""
    moving = [i for i, (t, _) in enumerate(packets) if t >= t_send and v[i] > MOVING_MM_S]
    if not moving:
        return None
    first, last = moving[0], moving[-1]
    end = next((i for i in range(last, len(packets)) if v[i] < STILL_MM_S), last)
    idle = next((t for t, p in packets[end:] if p['robot_mode'] == 5), None)
    return {'start_ms': round((packets[first][0] - t_send) * 1e3, 1),
            'motion_ms': round((packets[end][0] - packets[first][0]) * 1e3, 1),
            'tail_ms': None if idle is None else round((idle - packets[end][0]) * 1e3, 1)}


def analyse_corner(packets, t_send, p0, p1, p2):
    """Return how a queued corner ran: did it stop at P1, how far it passed P1 and left the lines."""
    v = speeds(packets)
    if max(v, default=0.0) < MOVING_MM_S:
        return {'error': 'the tool did not move'}
    path = [p['tool_vector_actual'][:3] for _, p in packets]
    near = [norm(sub(p, p1)) for p in path]
    via = min(near)
    corner = [v[i] for i, d in enumerate(near) if d <= via + 10.0 and 0 < i < len(v) - 1]
    out = {'via_mm': round(via, 2),
           'corner_speed_mm_s': round(min(corner), 1) if corner else None,
           'off_lines_mm': round(max(min(to_segment(p, p0, p1), to_segment(p, p1, p2))
                                     for p in path), 2),
           'peak_mm_s': round(max(v), 1)}
    out['stops_at_via'] = out['corner_speed_mm_s'] is not None and out['corner_speed_mm_s'] < STILL_MM_S
    out.update(timing(packets, v, t_send) or {})
    out['accel_over_limit'], out['jerk_over_limit'] = joint_peaks(packets)
    return out


def analyse_stop(packets, t_sig, p0, u1):
    """Return how a move halted after the signal at t_sig: time, travel, speed then."""
    v = speeds(packets)
    i_sig = next((i for i, (t, _) in enumerate(packets) if t >= t_sig), None)
    if i_sig is None:
        return {'error': 'no feed after the signal'}
    i_still = next((i for i in range(i_sig, len(packets)) if v[i] < STILL_MM_S), None)
    if i_still is None:
        return {'error': 'still moving at the end of the record'}
    path = [p['tool_vector_actual'][:3] for _, p in packets]
    i0 = max(i_sig - 1, 0)
    t0, t1 = packets[i0][0], packets[i_sig][0]
    k = (t_sig - t0) / (t1 - t0) if t1 > t0 else 1.0
    at_sig = add(path[i0], scale(sub(path[i_sig], path[i0]), k))
    travel = norm(sub(path[i_sig], at_sig))
    travel += sum(norm(sub(path[i + 1], path[i])) for i in range(i_sig, len(path) - 1))
    speed = v[i0] if i0 > 0 else v[i_sig]
    return {'speed_at_signal_mm_s': round(speed, 1),
            'along_at_signal_mm': round(dot(sub(at_sig, p0), u1), 1),
            'stop_ms': round((packets[i_still][0] - t_sig) * 1e3, 1),
            'travel_mm': round(travel, 2),
            'mean_decel_mm_s2': round(speed ** 2 / (2 * travel), 0) if travel > 0.01 else None}


def analyse_points(packets, points):
    """Return the path's closest approach (mm) to each point."""
    path = [p['tool_vector_actual'][:3] for _, p in packets]
    return [round(min(norm(sub(p, q[:3])) for p in path), 2) for q in points]


class Bench:
    """The controller, the start pose and the moves in the square."""

    def __init__(self, dash, rt, args, log):
        self.dash, self.rt, self.args, self.log = dash, rt, args, log
        self.q0 = dp.idle_q(rt)
        self.p0 = self.get_pose()
        feed = rt.current(max_age=0.2)['tool_vector_actual'][:3]
        if norm(sub(feed, self.p0[:3])) > 0.5:
            raise SystemExit('the feed\'s tool position is %.1f mm from GetPose: the feed does '
                             'not report --tool\'s point' % norm(sub(feed, self.p0[:3])))
        self.u1, self.u2 = unit(args.dir1), unit(args.dir2)
        if abs(dot(self.u1, self.u2)) > 1e-6:
            raise SystemExit('--dir1 and --dir2 must be perpendicular')
        self.p1 = self.pose(scale(self.u1, args.side))
        self.p2 = self.pose(add(scale(self.u1, args.side), scale(self.u2, args.side)))
        self.q1 = self.inverse_kin(self.p1, self.q0)
        self.q2 = self.inverse_kin(self.p2, self.q1)
        s = [k / 3.0 for k in (1, 2, 3)]
        self.bow = [self.p0] + [self.pose(add(scale(self.u1, k * args.side),
                                              scale(self.u2, args.side / 5.0 * math.sin(math.pi * k))))
                                for k in s]

    def pose(self, offset):
        return add(self.p0[:3], offset) + self.p0[3:]

    def get_pose(self):
        reply = self.dash.query(f'GetPose(user=0,tool={self.args.tool})')
        values = numbers(reply.value)
        if reply.err != 0 or len(values) != 6:
            raise SystemExit(f'GetPose failed: {reply.raw}')
        return values

    def inverse_kin(self, pose, near):
        """Return the controller's joints (deg) for pose, the solution nearest near."""
        reply = self.dash.query('InverseKin(%s,user=0,tool=%d,useJointNear=1,jointNear={%s})' % (
            ','.join('%.3f' % v for v in pose), self.args.tool, ','.join('%.3f' % v for v in near)))
        # The echo carries jointNear={...} too: take the first {...} only.
        q = numbers(reply.raw[reply.raw.find('{') + 1:reply.raw.find('}')])
        if reply.err != 0 or len(q) != 6:
            raise SystemExit(f'InverseKin failed at {pose}: {reply.raw}')
        return q

    def excursion(self):
        """Return the largest joint change (deg) from the start to P1 or P2."""
        return max(abs(a - b) for q in (self.q1, self.q2) for a, b in zip(q, self.q0))

    def move(self, kind, target, joints, speed, blend):
        """Return the command for a MovL (to target) or MovJ (to joints) with its blend."""
        b = blend.replace('cp', 'cp=').replace('r', 'r=')
        if kind == 'L':
            return 'MovL(pose={%s},a=%g,speed=%g,%s)' % (
                ','.join('%.3f' % v for v in target), self.args.movl_a, speed, b)
        return 'MovJ(joint={%s},a=%g,v=%g,%s)' % (
            ','.join('%.3f' % v for v in joints), self.args.movj_a, self.args.movj_v, b)

    def movs(self, speed):
        """Return the MovS command through the four bowed points at speed (mm/s).

        MovS must start where the arm stands (alarm otherwise), and its user and
        tool default to none rather than the global ones: both are given here.
        """
        points = [self.get_pose()] + self.bow[1:]
        return 'MovS(%s,user=0,tool=%d,a=%g,speed=%g,freq=1)' % (
            ','.join('pose={%s}' % ','.join('%.3f' % v for v in p) for p in points),
            self.args.tool, self.args.movl_a, speed)

    def send(self, cmd):
        reply = self.dash.query(cmd)
        self.log(f'  {cmd} -> {reply.raw}')
        return reply

    def wait_idle(self, timeout=20.0, start_timeout=2.0):
        """Wait for a queued move to start (up to start_timeout s), then for ENABLE."""
        deadline = dp.now() + start_timeout
        while dp.now() < deadline and self.rt.current(max_age=0.5)['robot_mode'] == 5:
            time.sleep(0.005)
        mode = dp.wait_idle(self.dash, self.rt, timeout=timeout, log=self.log)
        if mode in dp.ERROR_MODES:
            raise RuntimeError(f'{dp.mode_name(mode)}: {self.dash.query("GetErrorID()").raw}')
        time.sleep(0.2)

    def back(self):
        """Return the arm to its start joints with an unblended MovJ."""
        if max(abs(a - b) for a, b in zip(dp.idle_q(self.rt), self.q0)) < 0.01:
            return
        self.send('MovJ(joint={%s},a=20,v=%g,cp=0)' % (
            ','.join('%.3f' % v for v in self.q0), self.args.return_v))
        self.wait_idle()

    def halt_when_along(self, fraction, cmd, timeout=10.0):
        """Send cmd once the tool is fraction of the way along u1; return when it was sent."""
        goal = fraction * self.args.side
        deadline = dp.now() + timeout
        while dp.now() < deadline:
            pkt = self.rt.current(max_age=0.5)
            if dot(sub(pkt['tool_vector_actual'][:3], self.p0[:3]), self.u1) >= goal:
                t = dp.now()
                self.send(cmd)
                return t
            if pkt['robot_mode'] in dp.ERROR_MODES:
                raise RuntimeError(dp.mode_name(pkt['robot_mode']))
            time.sleep(0.002)
        return None


def run_corner(b, moves, blend, speed):
    """Queue the two moves of a corner run, wait for the arm, and return the analysis and feed."""
    targets = ((b.p1, b.q1, blend), (b.p2, b.q2, 'cp0'))
    i0 = b.rt.index()
    t_send = dp.now()
    for kind, (pose, joints, bl) in zip(moves, targets):
        if b.send(b.move(kind, pose, joints, speed, bl)).err != 0:
            b.wait_idle()
            return {'error': 'rejected'}, b.rt.slice(i0)
    b.wait_idle()
    packets = b.rt.slice(i0)
    return analyse_corner(packets, t_send, b.p0[:3], b.p1[:3], b.p2[:3]), packets


def run_stop(b, how, moves, speed):
    """Run one move, halt it with Stop() or Pause() on the way, and return the analysis and feed.

    After Pause() the queue is cleared with Stop(), which also leaves PAUSE.
    """
    i0 = b.rt.index()
    cmd = b.movs(speed) if moves == 'S' else b.move(moves, b.p1, b.q1, speed, 'cp0')
    if b.send(cmd).err != 0:
        return {'error': 'rejected'}, b.rt.slice(i0)
    t_sig = b.halt_when_along(b.args.stop_at, 'Stop()' if how == 'stop' else 'Pause()')
    time.sleep(1.5)
    if how == 'pause':
        b.log(f"  mode after Pause(): {dp.mode_name(b.rt.current(max_age=0.5)['robot_mode'])}")
        b.send('Stop()')
    b.wait_idle(start_timeout=0.0)
    packets = b.rt.slice(i0)
    if t_sig is None:
        return {'error': f'never {b.args.stop_at:.0%} of the way'}, packets
    return analyse_stop(packets, t_sig, b.p0[:3], b.u1), packets


def run_movs(b, speed):
    """Run the MovS, and return how close it passed its points, with the feed."""
    i0 = b.rt.index()
    t_send = dp.now()
    if b.send(b.movs(speed)).err != 0:
        return {'error': 'rejected'}, b.rt.slice(i0)
    b.wait_idle()
    packets = b.rt.slice(i0)
    v = speeds(packets)
    out = {'closest_to_points_mm': analyse_points(packets, b.bow),
           'peak_mm_s': round(max(v), 1) if v else None}
    out.update(timing(packets, v, t_send) or {})
    out['accel_over_limit'], out['jerk_over_limit'] = joint_peaks(packets)
    return out, packets


def main():
    p = dp.base_parser(__doc__.splitlines()[0], motion=True)
    p.add_argument('--runs', nargs='+', default=CORNER_RUNS + STOP_RUNS + MOVS_RUNS)
    p.add_argument('--dir1', default='1,0,0', help='first leg, base frame (user 0)')
    p.add_argument('--dir2', default='0,1,0', help='second leg, perpendicular to the first')
    p.add_argument('--side', type=float, default=100.0, help='leg length, mm')
    p.add_argument('--tool', type=int, default=1)
    p.add_argument('--speed-default', type=float, default=250.0, help='MovL mm/s for runs without @')
    p.add_argument('--movl-a', type=float, default=50.0, help='MovL/MovS a= (%% of 10000 mm/s^2)')
    p.add_argument('--movj-v', type=float, default=50.0, help='MovJ v= (%% of the playback speed)')
    p.add_argument('--movj-a', type=float, default=50.0, help='MovJ a= (%% of the playback acceleration)')
    p.add_argument('--return-v', type=float, default=20.0, help='MovJ v= back to the start')
    p.add_argument('--stop-at', type=float, default=0.5, help='fraction of the leg before Stop/Pause')
    p.add_argument('--max-side', type=float, default=150.0)
    p.add_argument('--max-tool-speed', type=float, default=300.0, help='mm/s')
    p.add_argument('--force', action='store_true', help='allow more than the max- limits')
    args = p.parse_args()
    runs = [(text, parse_run(text, args.speed_default)) for text in args.runs]
    if not args.force:
        if args.side > args.max_side:
            raise SystemExit(f'--side over {args.max_side:g} mm: pass --force')
        if max(r[3] for _, r in runs) > args.max_tool_speed:
            raise SystemExit(f'a speed over {args.max_tool_speed:g} mm/s: pass --force')
        if max(args.movj_v, args.movj_a, args.movl_a) > 60:
            raise SystemExit('a v= or a= over 60 %: pass --force')

    s = dp.Session(args.out, 't26_blend_stop', args)
    dash, rt = dp.connect(args, s.log)
    dp.preflight(dash, rt, s.log)
    for cmd in ('SpeedFactor(100)', 'User(0)', f'Tool({args.tool})'):
        s.log(f'{cmd}: {dash.query(cmd).raw}')
    deadline = dp.now() + 3.0       # Tool() keeps the controller RUNNING for ~0.6 s
    while dp.now() < deadline and rt.current(max_age=0.5)['robot_mode'] != 5:
        time.sleep(0.02)
    b = Bench(dash, rt, args, s.log)
    s.log('P0 [%s]; P1, P2 %.0f mm along [%s] then [%s]' % (
        ', '.join('%.1f' % v for v in b.p0), args.side, args.dir1, args.dir2))
    if b.excursion() > args.max_excursion:
        raise SystemExit('the square turns a joint %.1f deg (limit %.0f, --max-excursion)'
                         % (b.excursion(), args.max_excursion))
    dp.confirm(['', f'Plan: {len(runs)} runs in a {args.side:.0f} mm square from the tool '
                f'(joints move up to {b.excursion():.1f} deg), back to the start after each:']
               + [f'  {t}' for t, _ in runs], args.yes, s.log)

    results = []
    try:
        for text, (kind, moves, blend, speed) in runs:
            s.log(f'run {text}')
            if kind == 'corner':
                out, packets = run_corner(b, moves, blend, speed)
            elif kind == 'movs':
                out, packets = run_movs(b, speed)
            else:
                out, packets = run_stop(b, kind, moves, speed)
            s.log('  ' + ', '.join(f'{k} {v}' for k, v in out.items()))
            results.append({'run': text, **out})
            dp.write_realtime_csv(f"{s.run_dir(re.sub(r'[^A-Za-z0-9]+', '_', text))}/realtime.csv",
                                  packets)
            b.back()
    except (KeyboardInterrupt, RuntimeError) as e:
        s.log(f'stopping: {e or "interrupted"}; Stop(): {dash.query("Stop()").raw}')
    finally:
        dp.write_json(f'{s.dir}/results.json', results)
        if any(k in ('stop', 'pause') for _, (k, *_) in runs):
            s.log('A MovJ or MovL was halted: disable and enable the arm before drover streams again.')
        rt.stop()
        dash.close()


if __name__ == '__main__':
    main()
