/**
 * TrajectoryExecutor — streams ServoJ commands from a JointTrajectory.
 *
 * Resamples a MoveIt-planned trajectory to a fixed rate and sends ServoJ
 * commands directly over the dashboard TCP, bypassing the ROS service layer
 * for minimal latency.  Robot mode is monitored from the real-time feedback
 * channel; the loop aborts on ERROR (9) or COLLISION (11), or when the feed
 * stalls.  After the last point it waits for the arm to settle on it.
 */

#ifndef TRAJECTORY_EXECUTOR_H
#define TRAJECTORY_EXECUTOR_H

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <dobot_bringup/command.h>
#include <dobot_bringup/cycle_clock.h>

class TrajectoryExecutor
{
public:
    // The driver's joints, in the order ServoJ takes them.
    static const std::array<std::string, 6> kJointNames;

    // When a trajectory counts as arrived: every joint within its tolerance
    // of the last point, within time_s of the end of the stream.
    struct GoalTolerance
    {
        std::array<double, 6> position_deg{0.01, 0.01, 0.01, 0.01, 0.01, 0.01};
        double time_s = 1.0;
    };

    // A ServoJ goes out right after every packets_per_command-th realtime
    // packet: the controller takes the latest command once per its own cycle,
    // and commands timed by the Pi's clock drift against it, some landing a
    // cycle early or late. That made a ~4 % ripple in the arm's speed at a
    // 20 ms timer, ~1.8 % in step with the feed (t24, 2026-10-29).
    TrajectoryExecutor(std::shared_ptr<CRCommanderRos2> commander,
                       int packets_per_command = 3,
                       double aheadtime = 50.0,
                       double gain = 500.0,
                       int rt_priority = 0);

    ~TrajectoryExecutor();

    // Pace on the controller's 4 ms motion cycle instead (cycle_clock.h): a
    // ServoJ every cycles_per_command cycles, t = cycles_per_command x 4 ms. A
    // stream that starts while the clock has no blocks paces on the feed, and
    // one that loses them continues on the feed with the same t. Moving
    // commands go send_ms after their cycle's block, in [0, 4).
    void setCycleClock(std::shared_ptr<CycleClock> clock, int cycles_per_command,
                       double send_ms);

    // Load a new trajectory.  Stops current execution if running.
    // Joint positions must be in radians (ROS convention) and in the order of
    // kJointNames (see toDriverOrder); they are converted to degrees for the
    // Dobot controller internally.
    void loadTrajectory(const trajectory_msgs::msg::JointTrajectory &traj,
                        const GoalTolerance &tolerance);
    void loadTrajectory(const trajectory_msgs::msg::JointTrajectory &traj);

    // Why joint_names cannot be mapped onto kJointNames, or an empty string;
    // from[j] is then the index of kJointNames[j] in joint_names.
    static std::string jointOrder(const std::vector<std::string> &joint_names,
                                  std::array<size_t, 6> &from);

    // Copy traj into out with its points in kJointNames order. Returns an
    // empty string, or why the trajectory cannot be executed.
    static std::string toDriverOrder(const trajectory_msgs::msg::JointTrajectory &traj,
                                     trajectory_msgs::msg::JointTrajectory &out);

    // Start streaming ServoJ commands. movj_id: the queue number of a MovJ just
    // sent; the stream starts while the controller runs it and holds the first
    // point until the feed shows the controller past it. 0: the stream waits for
    // ENABLE.
    void start(uint64_t movj_id = 0);

    // Stop streaming and send Dobot Stop(): the arm halts where it is. After
    // the last point has been sent, only the wait for arrival is abandoned.
    void stop();

    // Decelerate along the path to a standstill and end the stream, without
    // Stop(): the trajectory's time slows so that the tool decelerates at the
    // halt deceleration, then the arm settles on the last command. Before the
    // stream starts it ends with nothing sent; while waiting for arrival, the
    // wait ends. Returns at once; the stream ends with State::halted.
    void halt();
    void setHaltDecel(double mm_s2) { halt_decel_mm_s2_ = mm_s2; }

    // After the last point (or a halt's last command) the stream keeps
    // sending it every period: through the wait for arrival, then for hold_s
    // after arrival, so that a following trajectory can continue the same
    // ServoJ segment without a MovJ. Ends at once if hold_s is 0.
    void setHold(double s) { hold_s_ = s; }
    // Continue the segment with traj (its first point at the held point) from
    // the next period. False if the stream is not holding: the next
    // trajectory then needs a new segment.
    bool append(const trajectory_msgs::msg::JointTrajectory &traj,
                const GoalTolerance &tolerance);
    bool isHolding() const { return holding_; }

    // A ZVD input shaper against a resonance at hz: each command is the
    // trajectory at t, t - T/2 and t - T, T the resonance's damped period,
    // weighted 1 : 2K : K^2 so that the ringing each starts cancels the
    // others', as the controller's Start/Stop suppression does for MovJ.
    // Every trajectory then ends T later, on the same first and last points.
    // hz <= 0: no shaping. Set before streaming.
    struct Shaper
    {
        std::array<double, 3> delay_s{0.0, 0.0, 0.0};
        std::array<double, 3> weight{1.0, 0.0, 0.0};
    };
    // The CR5's damping ratio (tap test, 2026-10-30); the weights barely
    // depend on it (0.25 / 0.50 / 0.25 at 0, 0.32 / 0.49 / 0.19 at 0.08).
    static constexpr double kShaperDamping = 0.04;
    static Shaper zvd(double hz);
    void setShaper(double hz);
    // The point being held (deg), valid while isHolding().
    std::array<double, 6> heldPoint() const;
    // Stop holding: the stream ends without Stop(), the arm being at rest.
    void endHold();
    // The Stop service while a stream runs: a hold ends, a stream halts along
    // its path (halt()); no Stop(), which would hold the dashboard for ~0.7 s
    // and leave the stream's queued commands to pull the arm back. False if no
    // stream runs: the caller sends Stop().
    bool stopStream();

    // How much the trajectory's time rate (1 = as planned) falls per period in
    // a halt from tool_speed (mm/s) at decel (mm/s^2): to 0 over
    // tool_speed / decel, and over no less than one period.
    static double haltRateStep(double tool_speed_mm_s, double decel_mm_s2, double period);

    bool isRunning() const;

    struct State
    {
        double elapsed = 0.0;
        double total_duration = 0.0;
        std::array<double, 6> desired{};  // current target (degrees)
        std::array<double, 6> actual{};   // from real-time feedback (degrees)
        std::array<double, 6> error{};    // desired - actual (degrees)
        std::array<double, 6> desired_vel{};  // deg/s, of the commanded target
        std::array<double, 6> actual_vel{};   // deg/s, measured
        bool done = false;
        std::string error_msg;            // non-empty on failure
        bool goal_tolerance_violated = false;  // streamed, but did not arrive
        bool halted = false;              // ended by halt()
    };

    State getState() const;

    // Query the interpolated joint position (degrees) at time t.
    // Thread-safe — acquires mutex internally.  Useful for testing
    // and for external code that needs to preview the trajectory.
    std::array<double, 6> interpolateAt(double t) const;

    static constexpr double kPi = 3.14159265358979323846;
    static inline double rad2Deg(double rad) { return rad * 180.0 / kPi; }
    static inline double deg2Rad(double deg) { return deg * kPi / 180.0; }

    // At a stream's start the controller's target follows the commands, behind
    // them, so it stays within the range of the commands sent so far and its
    // own target before the stream ([lo, hi] per joint, deg). On the CR5 it
    // can instead leave that range at once: every joint toward 0 by the same
    // fraction of its angle, or one joint against the commanded direction
    // (after Stop() on an arrived stream). Returns what the target did, or an
    // empty string while it stays within kStartFaultDeg of the range. start:
    // the stream's first point.
    static std::string startFault(const std::array<double, 6> &start,
                                  const std::array<double, 6> &lo,
                                  const std::array<double, 6> &hi,
                                  const std::array<double, 6> &ctrl_target);
    static constexpr double kStartFaultDeg = 0.05;
    // How long into a stream it is checked. The faults seen left within 80 ms.
    // Later, a joint turning round at speed carries the controller's target a
    // little past the commands (0.06 deg at 20 deg/s, 480 ms in, 2026-12-04).
    static constexpr double kStartWatchS = 0.2;
    static constexpr double kMovjWaitS = 1.0;     // longest hold on the first point behind a MovJ

    // Arrival: true once every joint's offset from the last point has stayed
    // within its tolerance for kSettleS of feed time.
    class ArrivalCheck
    {
    public:
        explicit ArrivalCheck(const std::array<double, 6> &tolerance_deg)
            : tolerance_(tolerance_deg) {}
        bool update(double t, const std::array<double, 6> &offset_deg);

    private:
        std::array<double, 6> tolerance_;
        double within_since_ = -1.0;
    };
    static constexpr double kSettleS = 0.05;

private:
    void servoLoop();
    void fail(const std::string &msg);
    std::array<double, 6> interpolate(double t) const;  // caller must hold mutex_; shaped
    std::array<double, 6> pointAt(double t) const;      // caller must hold mutex_; unshaped

    std::shared_ptr<CRCommanderRos2> commander_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> settling_{false};  // streamed: arrival wait or hold
    std::atomic<bool> holding_{false};   // arrived; a trajectory may be appended
    double hold_s_ = 1.0;
    // A trajectory append() passed to the stream; guarded by mutex_.
    bool pending_ = false;
    std::vector<double> pending_times_;
    std::vector<std::array<double, 6>> pending_joints_;
    GoalTolerance pending_tol_;
    uint64_t movj_id_ = 0;               // start(): the MovJ the stream starts behind
    std::atomic<bool> halt_requested_{false};
    double halt_decel_mm_s2_ = 2000.0;   // tool deceleration of a halt
    Shaper shaper_;                      // none unless setShaper()
    mutable std::mutex mutex_;  // guards trajectory data and state_

    // Trajectory data — stored in degrees (Dobot convention)
    std::vector<double> timestamps_;
    std::vector<std::array<double, 6>> joints_deg_;
    GoalTolerance tolerance_;

    // Configuration
    int packets_per_command_;
    double aheadtime_;
    double gain_;
    int rt_priority_;               // SCHED_FIFO priority of the servo thread; 0: none
    std::shared_ptr<CycleClock> cycle_clock_;   // null: feed pacing only
    int cycles_per_command_ = 6;
    double send_ms_ = 0.0;          // moving commands: this long after their cycle's block
    CyclePhaseTracker phase_;       // probes kept across streams
    bool cycles_warned_ = false;    // the last stream started without cycles

    // Current execution state
    State state_;
};

#endif  // TRAJECTORY_EXECUTOR_H
