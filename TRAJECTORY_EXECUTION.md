# Trajectory Execution via ServoJ Streaming

## Problem

The Dobot CR5 driver exposes every dashboard command as a ROS service but has no trajectory execution capability.
A possible workaround — planning in MoveIt with `plan_only=True` then sending individual MovJ commands — causes the robot to cut corners because the Dobot controller plans its own interpolation between waypoints, ignoring the collision-free path MoveIt computed.

## Solution

A C++ `TrajectoryExecutor` class added directly to the `dobot_bringup_v4` node. It streams ServoJ commands over the dashboard TCP in step with the controller's cycle, following the MoveIt-planned path faithfully.

## What Changed

### New files

| File | Purpose |
|---|---|
| `dobot_bringup_v4/include/dobot_bringup/trajectory_executor.h` | TrajectoryExecutor class declaration |
| `dobot_bringup_v4/src/trajectory_executor.cpp` | Servo loop, interpolation, error handling |

### Modified files

| File | Change |
|---|---|
| `dobot_bringup_v4/include/dobot_bringup/command.h` | Added `sendServoCommand()` (low-overhead TCP send) and `dash_mutex_` for thread safety |
| `dobot_bringup_v4/src/command.cpp` | Implemented `sendServoCommand()`. Added `dash_mutex_` locking to all `callRosService` overloads |
| `dobot_bringup_v4/include/dobot_bringup/cr_robot_ros2.h` | Added FollowJointTrajectory action server, TrajectoryExecutor member, action callbacks |
| `dobot_bringup_v4/src/cr_robot_ros2.cpp` | Servo parameters, executor init, action server creation, goal/cancel/execute callbacks |
| `dobot_bringup_v4/CMakeLists.txt` | Added `trajectory_executor.cpp` source, `control_msgs` and `trajectory_msgs` dependencies |
| `dobot_bringup_v4/package.xml` | Added `control_msgs`, `trajectory_msgs`, `sensor_msgs` dependencies |

## Architecture

```
MoveIt (plan_only)
    │
    ▼ JointTrajectory (radians, variable-time waypoints)
┌──────────────────────────────────────────────────┐
│ CRRobotRos2 node                                 │
│                                                  │
│  FollowJointTrajectory action server             │
│    ├─ handleGoalFJT()    → accept                │
│    ├─ handleCancelFJT()  → halt executor         │
│    └─ executeTrajectory() (own thread, joined)    │
│         checks the goal, one at a time            │
│         │                                        │
│         ▼                                        │
│  TrajectoryExecutor                              │
│    ├─ loadTrajectory()  rad→deg, store waypoints │
│    ├─ start()           spawn servoLoop thread   │
│    ├─ servoLoop()                                │
│    │    ├─ interpolate(t) → target joints (deg)  │
│    │    ├─ check robot_mode from real-time data  │
│    │    ├─ sendServoCommand() → dashboard TCP    │
│    │    └─ wait for the controller's next cycle  │
│    ├─ hold              arrival, then hold_s     │
│    ├─ append()          continue the segment     │
│    ├─ halt()            slow to rest on the path │
│    └─ stop()            send Stop(), join thread │
│                                                  │
│  Existing services (MovJ, MovL, etc.)            │
│    └─ callRosService() → dashboard TCP (locked)  │
└──────────────────────────────────────────────────┘
         │                          │
    port 29999                 port 30004
   (dashboard TCP)          (real-time feedback)
         │                          │
         ▼                          ▼
       Dobot CR5 Controller
```

## How It Works

1. MoveIt plans a trajectory with variable-time waypoints in joint space (radians).
2. The `FollowJointTrajectory` action server receives the trajectory and checks it before any
   motion. The goal is aborted, with the reason in `error_string`, when:
   - another trajectory is executing (`INVALID_GOAL`): the running one carries on;
   - its `joint_names` are not `joint1`…`joint6` in any order (`INVALID_JOINTS`); points are
     reordered by name;
   - it has no points, a point with the wrong number of positions or a non-finite one, or
     times that go backwards (`INVALID_GOAL`);
   - its first point is more than 0.5° from the arm on any joint (`INVALID_GOAL`);
   - the realtime feed is stale, or the controller is in alarm (`PATH_TOLERANCE_VIOLATED`).

   The controller need not be in ENABLE yet: after a stream it stays RUNNING for ~1.7 s, and
   the executor waits up to 10 s for ENABLE before the first ServoJ.

   Every stream is a new ServoJ segment and starts with a `MovJ` to the arm's own joints, sent
   once the goal has passed its checks and the controller is in ENABLE; the stream starts as
   soon as the MovJ's reply arrives (ServoJ queues behind it). Dobot: a MovJ comes before every
   ServoJ segment, including after a `Stop()` or an interrupted stream, with no wait on the feed.
   Without it a stream moved every joint toward 0° (alarm 225) after a power-on, and ran ahead
   of the commands after a mid-move `Stop()` (bench, 2026-10-27). If the MovJ fails the goal
   aborts (`PATH_TOLERANCE_VIOLATED`, "could not start the stream: …") with nothing streamed.
   The `ServoJ` service sends the same MovJ before a ServoJ that finds the controller idle.

   The first segment of each controller boot is preceded by `DisableRobot()` and
   `EnableRobot()` (`controller_boot.h`): after a power-on with the arm enabled on the pendant
   or in the app, a stream moved every joint toward 0° even behind the MovJ (2026-11-11), and
   re-enabling the arm over port 29999 prevented that (2 of 2, 2026-10-27). A boot is told
   apart by its start time, the driver's clock minus the feed's `run_time`. The driver only
   re-enables an arm that is already in ENABLE; one that is disabled stays as it is and the goal
   aborts as before.

3. `TrajectoryExecutor::loadTrajectory()` converts radians to degrees and stores the waypoints.
4. `servoLoop()` runs in a dedicated thread:
   - Takes its slot's trajectory time (command index × command period).
   - Linearly interpolates the target joint positions at that time.
   - Checks robot mode from the 125 Hz real-time feedback channel — aborts on ERROR (9) or COLLISION (11).
   - Formats a `ServoJ(j1,j2,...,j6,t=T,aheadtime=A,gain=G)` command.
   - Sends it via `sendServoCommand()` — direct TCP with minimal overhead, no per-call logging.
   - Waits for the feed packet the next command is due on: one ServoJ right after every
     `servo_packets_per_command`-th realtime packet (3: ~24.5 ms), with `t` that many feed periods
     (averaged from the packets' arrival). The controller takes the latest command once per its own
     ~8.2 ms cycle; commands timed by the Pi's clock (a 20 ms timer before) drift against it and
     some land a cycle early or late, which made a ~4 % ripple in the arm's speed, varying from run
     to run. In step with the feed it was ~1.8 % (t24, 2026-10-29). A command held up past its
     packet (a slow reply) delays the rest of the stream instead of being made up.
   - With `servo_cycle_tracking` (default), it paces on the controller's 4 ms motion cycle
     instead (`cycle_clock.h`): one ServoJ every `servo_cycles_per_command` cycles of the
     motion module's log port 65511, `t` = that many × 4 ms. The controller divides each step
     by min(`t`, the gap since the previous command in whole 4 ms cycles), so the feed's 6- and
     7-cycle gaps make a velocity ripple at ~6.5 Hz, the arm's own mode; whole 6-cycle gaps
     remove it (2026-11-03). Blocks arrive late and bunched, so the cycles come from the
     earliest arrivals over 10 s, on the Pi's clock, and each moving command goes
     `servo_send_ms` after its cycle's block: just after the point where the controller stops
     taking a command in the earlier cycle, since it takes commands late now and then but
     almost never early. Field 84 of each block, the queue number being executed, shows the
     cycle each command was taken in; the commands of a hold after a stream sweep the cycle in
     0.25 ms steps to measure that point, and a warning gives the value to set when it is over
     0.5 ms from `servo_send_ms`. 65511 is an
     undocumented debug port: a stream that starts without its blocks paces on the feed, with a
     warning, and one that loses them continues on the feed with the same `t`. All of it is in
     `cycle_clock.h/.cpp` and the `cycle_clock_` branches of `TrajectoryExecutor`, to remove
     once Dobot gives a supported way.
   - With `servo_shaper_hz` above 0, each command is a ZVD input shaper's output: the
     trajectory at t, t − T/2 and t − T, T the damped period of a resonance at that frequency,
     weighted 1 : 2K : K² (K = exp(−ζπ/√(1−ζ²)), ζ = 0.04, the CR5's), so the ringing each
     copy starts cancels the others'. The controller does the same for MovJ (Start/Stop
     suppression); ServoJ bypasses it. Every trajectory ends T later, on the same first and
     last points; speeds and accelerations are weighted averages of the plan's, so never above
     them. The CR5 rings at 5.9–8.1 Hz depending on pose; `tools/protocol_tests/ring_hz.py`
     measures it. A harvest cycle's approaches replayed at harvest speed, shaped at 6.4 Hz
     (2026-12-07, `fjt_replay.py --shape-hz 6.4`), gave 0.11–0.15 m/s² flange acceleration in
     4–8 Hz instead of 0.81–1.45, 0.03–0.13 s longer to standstill.
   - Sends `Stop()` and aborts when the feed is more than 100 ms old: the arm would be moving
     unwatched. A packet's age is the time since it arrived plus how late it was read, from
     its `controller_timer` stamp, so packets queued in the socket count as old.
   - For the first 0.2 s, checks that the controller's own target (`q_target`) stays within
     0.05° of the range of the commands sent so far and its target before the stream. On the
     CR5 it sometimes leaves it at once (every case so far within 80 ms): every joint toward
     0° by the same fraction of its angle, or, after `Stop()` on a stream whose arm had
     arrived, one joint against the commanded direction. The window is short because the
     controller's target follows the commands with a lag and runs a little past a joint that
     turns round at speed (0.06° at 20°/s). The controller raises its own alarm (225, 227) within ~75 ms. The
     driver stops sending and aborts with what the target did, how far into the stream and
     the controller's uptime, and logs the last commands. It sends no `Stop()` and does not
     retry: the alarm and the `ClearError` after it are what reset the controller.
5. After the last point the stream holds it: the same ServoJ every period, no `Stop()` (which
   halts the arm ~0.1° short). The goal succeeds once every joint has stayed within its goal
   tolerance of the last point for 50 ms; the bench arm arrives 0.2–0.6 s after the last point,
   the controller's own target overshooting by ~0.075° and creeping back (t18, 2026-10-22; t18
   also showed a held final point arrives as well as one sent once). The hold goes on for
   `hold_s` after arrival. A goal accepted meanwhile whose first point is within 0.5° of the
   held point continues the same ServoJ segment from the next period: no MovJ, the command
   rhythm unbroken (Dobot: a ServoJ while the controller is RUNNING continues its segment only
   if the interval stays the same). Otherwise the hold ends, the controller's servo mode runs
   out (~1.7 s), and the next goal starts a new segment with its MovJ. A MovJ or MovL service
   call ends the hold first: the controller would otherwise keep it back until the servo mode
   ends. A halt is held the same way, so a retract can follow it at once.
6. The action server publishes feedback at 20 Hz (stamped; desired/actual/error positions and
   velocities in radians; `time_from_start` the trajectory time of the latest command). It reports
   success only once the arm has arrived; `GOAL_TOLERANCE_VIOLATED` if it does not arrive in
   time; `PATH_TOLERANCE_VIOLATED` for an alarm, a rejected ServoJ or a stale feed during the
   stream. A cancel during the stream halts along the path: the trajectory's time slows so
   that the tool decelerates at `halt_decel_mm_s2` (from the feed's `tcp_speed_target` at the
   cancel, over no less than one period), the stream ends at rest on its last command, the
   arm settles on it, and the goal reports `CANCELED` ("halted"). No `Stop()` is sent; the
   next stream starts with its own MovJ. A cancel before the stream starts ends it with nothing
   sent, and a cancel while waiting for arrival ends the wait. On the bench a halt at
   2000 mm/s² stopped the tool ~2.4 mm past the cancel at 40 mm/s, where `Stop()` took ~6 mm
   (t23, 2026-10-27). `Stop()` stays for aborts: a stale feed, a shutdown.
7. The Stop service while a stream runs does what a cancel does and sends no `Stop()`: a
   stream halts along its path, a hold ends. Without a stream (a MovJ or MovL, or nothing
   moving) it sends the controller's `Stop()` as before. A client's cancel and Stop together
   make one halt. The controller's `Stop()` mid-stream ramps the arm down over ~250 ms and
   holds the dashboard for ~0.7 s; the stream's commands queued behind it then went out and
   pulled the arm back by up to ~1.5° (drover's Stop button, 2026-11-10).

## Thread Safety

A `dash_mutex_` in `CRCommanderRos2` serialises all dashboard TCP access. Both `callRosService()` (used by ROS service handlers) and `sendServoCommand()` (used by the servo thread) acquire this mutex. This means:

- Service calls during trajectory execution will briefly block the servo loop (and vice versa).
- For smooth execution, avoid calling dashboard services while a trajectory is running.
- The real-time feedback channel (port 30004) is read-only and unaffected.

Each goal runs in its own thread, and the status publisher in another; the node
keeps both and joins them. On shutdown a pre-shutdown callback stops a running
stream (`Stop()` halts the arm), lets the goal report its result (aborted, "the
trajectory was interrupted") while ROS can still send it, and joins both threads.
A goal handle left without a result would throw from its destructor once ROS is
down, and that terminates the process.

## ROS Parameters

Added to the `dobot_bringup_ros2` node:

| Parameter | Default | Description |
|---|---|---|
| `servo_packets_per_command` | 3 | A ServoJ right after every this many realtime packets (~8.2 ms each); `t` is that many feed periods |
| `servo_cycle_tracking` | true | Pace on the controller's 4 ms motion cycle from its debug port 65511, falling back to the feed without it |
| `servo_cycles_per_command` | 6 | With cycle tracking: a ServoJ every this many 4 ms cycles; `t` is that many × 4 ms |
| `servo_send_ms` | 2.7 | With cycle tracking: moving commands this long after their cycle's block, in [0, 4) |
| `servo_aheadtime` | 50.0 | Controller lookahead / D-term [20..100] |
| `servo_gain` | 500.0 | Controller proportional gain [200..1000] |
| `servo_rt_priority` | 80 | SCHED_FIFO priority of the servo thread; 0 keeps normal scheduling |
| `goal_tolerance_deg` | 0.01 | Arrival tolerance (°) for every joint the goal's `goal_tolerance` leaves at 0. A negative goal tolerance leaves that joint unchecked |
| `goal_time_tolerance` | 1.0 | Time (s) after the last point to arrive in, when the goal's `goal_time_tolerance` is 0 |
| `halt_decel_mm_s2` | 2000.0 | Tool deceleration (mm/s²) of the halt a cancel starts during a stream |
| `hold_s` | 1.0 | How long (s) the stream holds a goal's last point after arrival, so a goal starting there continues the segment; 0: no hold |
| `servo_shaper_hz` | 0.0 | Shape every trajectory against a resonance at this frequency (ZVD); 0: no shaping |

## Action Server Interface

**Topic:** `/{robot_type}_group_controller/follow_joint_trajectory`

Where `{robot_type}` comes from the `robot_type` parameter (default: `cr5`).

**Type:** `control_msgs/action/FollowJointTrajectory`

- **Goal:** `trajectory` (JointTrajectory, positions in radians, joints by name);
  `goal_tolerance` (position, rad, by joint name) and `goal_time_tolerance` are honoured
- **Feedback:** `header.stamp`; `desired`, `actual`, `error` (TrajectoryPoint: positions and
  velocities in radians, `time_from_start`) at 20 Hz
- **Result:** `SUCCESSFUL` (0), `INVALID_GOAL` (-1), `INVALID_JOINTS` (-2),
  `PATH_TOLERANCE_VIOLATED` (-4) or `GOAL_TOLERANCE_VIOLATED` (-5), with the reason in
  `error_string`

## Tuning

The ServoJ parameters control how the Dobot's internal controller tracks the commanded positions:

- **`servo_packets_per_command`** — Controller cycles per command. 3 (~24.5 ms) leaves room for the controller's slowest ServoJ replies (~16 ms); 2 was as smooth (t24).
- **`servo_aheadtime`** — Lookahead time (derivative-like). Higher = smoother but more lag. Range: 20–100.
- **`servo_gain`** — Proportional gain. Higher = stiffer tracking but can oscillate. Range: 200–1000.

Start with defaults. If the robot oscillates or is jerky, reduce `servo_gain`. If it lags behind the trajectory, increase `servo_aheadtime`.

## What Still Works

All existing functionality is preserved:

- ROS services (MovJ, MovL, ServoJ, EnableRobot, ClearError, Stop, etc.); Stop during a
  stream halts it instead (Execution, 7)
- Joint state publishing
- Robot status publishing
- Real-time feedback topic

The `execute_movj()` method in drover's `arm_control.py` still works for blended approach+touch sequences where CP blending with follow-up MovL commands is needed.

## Dependencies

Packages required (install if missing):

```
sudo apt install ros-humble-control-msgs ros-humble-trajectory-msgs
```

## Future

The `TrajectoryExecutor` design supports a future `updateTrajectory()` method that swaps the trajectory buffer under the mutex, enabling real-time path adjustment for wind compensation without stopping the servo loop.

Migration to `ros2_control` (a proper `SystemInterface` hardware plugin) is possible later — the servo loop translates directly into a `write()` method, and the real-time feedback reading into `read()`.
