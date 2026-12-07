#include <dobot_bringup/trajectory_executor.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>

#include <pthread.h>
#include <sched.h>

static const rclcpp::Logger kLogger = rclcpp::get_logger("trajectory_executor");
// The controller pushes a realtime packet every ~8 ms. Half a second is 60
// missed packets — comfortably past any jitter, and short of the ~3 s a
// reconnect takes, so a genuine blip still gets the full 10 s wait below.
static constexpr int64_t kRealtimeStaleMs = 500;
// While streaming, a feed this old means the arm is moving unwatched.
static constexpr int64_t kStreamStaleMs = 100;

namespace
{
// One sent ServoJ, kept so a controller rejection can be traced to the
// commands just before it.
struct SentServo
{
    double elapsed;                 // trajectory time of the target (s)
    double gap_ms;                  // wall time since the previous send
    std::array<double, 6> target;   // deg
    std::array<double, 6> actual;   // deg, controller feedback at send time
    std::array<double, 6> ctrl_target;  // deg, the controller's own target then
    double tcp_target;              // mm/s, the controller's target tool speed
    double tcp_actual;              // mm/s, its measured tool speed
};

// The linear part of the feed's TCP speed (x, y, z; mm/s).
double linearSpeed(const double *v)
{
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

constexpr size_t kRecentSends = 8;
// The controller's target further than this from the arm before a stream is
// worth a warning.
constexpr double kTargetOffsetWarnDeg = 0.5;

std::string joints(const std::array<double, 6> &v, const char *fmt = "%.3f")
{
    std::string out = "[";
    char buf[32];
    for (size_t j = 0; j < 6; j++)
    {
        std::snprintf(buf, sizeof(buf), fmt, v[j]);
        out += buf;
        if (j < 5)
            out += ", ";
    }
    return out + "]";
}

// The commands before a failure: target, actual, and the joint speed the
// controller derives from consecutive targets (step / t).
void logRecentSends(const std::deque<SentServo> &sends, double servo_t)
{
    RCLCPP_ERROR(kLogger, "Last %zu ServoJ commands (deg; speed = step / t=%.3f s):",
                 sends.size(), servo_t);
    for (size_t i = 0; i < sends.size(); i++)
    {
        const SentServo &s = sends[i];
        std::array<double, 6> speed{};
        if (i > 0)
            for (size_t j = 0; j < 6; j++)
                speed[j] = (s.target[j] - sends[i - 1].target[j]) / servo_t;
        RCLCPP_ERROR(kLogger, "  t=%.3f gap=%.1f ms target=%s actual=%s speed=%s deg/s "
                     "controller target=%s tool speed target %.0f actual %.0f mm/s",
                     s.elapsed, s.gap_ms, joints(s.target).c_str(),
                     joints(s.actual).c_str(), joints(speed, "%.1f").c_str(),
                     joints(s.ctrl_target).c_str(), s.tcp_target, s.tcp_actual);
    }
}
}  // namespace

const std::array<std::string, 6> TrajectoryExecutor::kJointNames{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

std::string TrajectoryExecutor::jointOrder(const std::vector<std::string> &joint_names,
                                          std::array<size_t, 6> &from)
{
    if (joint_names.size() != kJointNames.size())
        return "the trajectory names " + std::to_string(joint_names.size()) +
               " joints; the arm has " + std::to_string(kJointNames.size());
    for (size_t j = 0; j < kJointNames.size(); j++)
    {
        auto it = std::find(joint_names.begin(), joint_names.end(), kJointNames[j]);
        if (it == joint_names.end())
            return "the trajectory has no " + kJointNames[j];
        from[j] = static_cast<size_t>(it - joint_names.begin());
    }
    return "";
}

std::string TrajectoryExecutor::toDriverOrder(
    const trajectory_msgs::msg::JointTrajectory &traj,
    trajectory_msgs::msg::JointTrajectory &out)
{
    std::array<size_t, 6> from{};
    std::string why = jointOrder(traj.joint_names, from);
    if (!why.empty())
        return why;
    if (traj.points.empty())
        return "the trajectory has no points";

    out = trajectory_msgs::msg::JointTrajectory{};
    out.header = traj.header;
    out.joint_names.assign(kJointNames.begin(), kJointNames.end());
    double previous = 0.0;
    for (size_t i = 0; i < traj.points.size(); i++)
    {
        const auto &pt = traj.points[i];
        if (pt.positions.size() != kJointNames.size())
            return "point " + std::to_string(i) + " has " + std::to_string(pt.positions.size()) +
                   " positions";
        double t = pt.time_from_start.sec + pt.time_from_start.nanosec / 1e9;
        if (t < previous)
            return "point " + std::to_string(i) + " is earlier than the one before it";
        previous = t;
        trajectory_msgs::msg::JointTrajectoryPoint p;
        p.time_from_start = pt.time_from_start;
        for (size_t j = 0; j < kJointNames.size(); j++)
        {
            double q = pt.positions[from[j]];
            if (!std::isfinite(q))
                return "point " + std::to_string(i) + " has a non-finite position";
            p.positions.push_back(q);
        }
        out.points.push_back(p);
    }
    return "";
}

std::string TrajectoryExecutor::startFault(const std::array<double, 6> &start,
                                          const std::array<double, 6> &lo,
                                          const std::array<double, 6> &hi,
                                          const std::array<double, 6> &ctrl_target)
{
    size_t worst_j = 0;
    double worst = 0.0;
    for (size_t j = 0; j < 6; j++)
    {
        double out = std::max(lo[j] - ctrl_target[j], ctrl_target[j] - hi[j]);
        if (out > worst)
        {
            worst = out;
            worst_j = j;
        }
    }
    if (worst <= kStartFaultDeg)
        return "";

    // Every joint that is not near 0 moved toward 0 by a fraction of its angle.
    std::vector<double> fractions;
    bool toward_zero = true;
    for (size_t j = 0; j < 6; j++)
    {
        if (std::fabs(start[j]) < 1.0)
            continue;
        double f = (start[j] - ctrl_target[j]) / start[j];
        toward_zero = toward_zero && f > 0.0;
        fractions.push_back(f);
    }
    char buf[200];
    if (toward_zero && fractions.size() >= 3)
    {
        std::sort(fractions.begin(), fractions.end());
        std::snprintf(buf, sizeof(buf),
                      "every joint moved toward 0 deg by %.3f %% of its angle (%.3f-%.3f %%)",
                      fractions[fractions.size() / 2] * 100.0, fractions.front() * 100.0,
                      fractions.back() * 100.0);
    }
    else
    {
        std::snprintf(buf, sizeof(buf),
                      "%s moved to %.3f deg, %.2f deg outside the commanded %.3f..%.3f deg",
                      kJointNames[worst_j].c_str(), ctrl_target[worst_j], worst,
                      lo[worst_j], hi[worst_j]);
    }
    return buf;
}

bool TrajectoryExecutor::ArrivalCheck::update(double t, const std::array<double, 6> &offset_deg)
{
    for (size_t j = 0; j < 6; j++)
    {
        if (std::fabs(offset_deg[j]) > tolerance_[j])
        {
            within_since_ = -1.0;
            return false;
        }
    }
    if (within_since_ < 0.0)
        within_since_ = t;
    return t - within_since_ >= kSettleS;
}

TrajectoryExecutor::TrajectoryExecutor(
    std::shared_ptr<CRCommanderRos2> commander,
    int packets_per_command,
    double aheadtime, double gain, int rt_priority)
    : commander_(commander),
      packets_per_command_(std::max(1, packets_per_command)),
      aheadtime_(aheadtime),
      gain_(gain),
      rt_priority_(rt_priority)
{
}


TrajectoryExecutor::~TrajectoryExecutor()
{
    stop();
}

void TrajectoryExecutor::setCycleClock(std::shared_ptr<CycleClock> clock, int cycles_per_command,
                                       double send_ms)
{
    if (!(send_ms >= 0.0 && send_ms < CycleClock::kCycleS * 1000.0))
        throw std::invalid_argument("servo_send_ms must be in [0, 4) ms");
    cycle_clock_ = std::move(clock);
    cycles_per_command_ = std::max(1, cycles_per_command);
    send_ms_ = send_ms;
}

// Point times (s) and joint positions (deg) of traj.
static void toDegrees(const trajectory_msgs::msg::JointTrajectory &traj,
                      std::vector<double> &times, std::vector<std::array<double, 6>> &joints)
{
    times.clear();
    joints.clear();
    for (const auto &pt : traj.points)
    {
        times.push_back(pt.time_from_start.sec + pt.time_from_start.nanosec / 1e9);
        std::array<double, 6> q{};
        for (size_t i = 0; i < 6 && i < pt.positions.size(); i++)
            q[i] = TrajectoryExecutor::rad2Deg(pt.positions[i]);
        joints.push_back(q);
    }
}

void TrajectoryExecutor::loadTrajectory(const trajectory_msgs::msg::JointTrajectory &traj)
{
    loadTrajectory(traj, GoalTolerance{});
}

void TrajectoryExecutor::loadTrajectory(
    const trajectory_msgs::msg::JointTrajectory &traj,
    const GoalTolerance &tolerance)
{
    stop();

    std::lock_guard<std::mutex> lock(mutex_);
    tolerance_ = tolerance;
    toDegrees(traj, timestamps_, joints_deg_);

    state_ = State{};
    if (!timestamps_.empty())
    {
        state_.total_duration = timestamps_.back() + shaper_.delay_s.back();
    }
}

void TrajectoryExecutor::start(uint64_t movj_id)
{
    if (running_)
        return;
    movj_id_ = movj_id;
    halt_requested_ = false;

    // Join a previously completed thread before creating a new one.
    // Without this, assigning to thread_ destroys the old joinable
    // std::thread, which calls std::terminate().
    if (thread_.joinable())
        thread_.join();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (timestamps_.empty())
        {
            state_.done = true;
            return;
        }
        state_.done = false;
        state_.error_msg.clear();
        state_.goal_tolerance_violated = false;
        state_.halted = false;
        state_.elapsed = 0.0;
    }

    running_ = true;
    thread_ = std::thread(&TrajectoryExecutor::servoLoop, this);
}

void TrajectoryExecutor::stop()
{
    if (!running_)
        return;

    // Once streamed, the arm is settling on the last point and Stop() has
    // nothing to halt. It would only end the servo session early, which on the
    // CR5 can make a later stream lurch the wrong way (Stop() on an arrived
    // session, then MovL, then MovJ: alarms 225/227; bench, 2026-10-22).
    bool streamed = settling_;
    running_ = false;

    if (thread_.joinable())
        thread_.join();

    if (commander_ && !streamed)
    {
        int32_t err_id = 0;
        commander_->sendServoCommand("Stop()", err_id);
    }
}

double TrajectoryExecutor::haltRateStep(double tool_speed_mm_s, double decel_mm_s2, double period)
{
    double stop_s = decel_mm_s2 > 0.0 ? tool_speed_mm_s / decel_mm_s2 : 0.0;
    return period / std::max(stop_s, period);
}

void TrajectoryExecutor::halt()
{
    // Only the first call acts: once a halt is under way, its settle wait is
    // what tells that the arm has stopped.
    if (!running_ || halt_requested_.exchange(true))
        return;
    // Streamed to the end: the arm is settling and there is nothing to slow.
    if (settling_)
        running_ = false;
}

bool TrajectoryExecutor::append(const trajectory_msgs::msg::JointTrajectory &traj,
                                const GoalTolerance &tolerance)
{
    if (traj.points.empty())
        return false;
    std::lock_guard<std::mutex> lock(mutex_);
    // Under the mutex: the stream ends its hold only under it too.
    if (!holding_ || !running_)
        return false;
    toDegrees(traj, pending_times_, pending_joints_);
    pending_tol_ = tolerance;
    pending_ = true;
    halt_requested_ = false;
    // The goal that called this watches state_ from now on.
    std::array<double, 6> held = state_.desired;
    state_ = State{};
    state_.total_duration = pending_times_.back() + shaper_.delay_s.back();
    state_.desired = held;
    return true;
}

std::array<double, 6> TrajectoryExecutor::heldPoint() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.desired;
}

void TrajectoryExecutor::endHold()
{
    if (holding_)
        stop();      // settling: no Stop(), only the end of the stream
}

bool TrajectoryExecutor::stopStream()
{
    if (!running_)
        return false;
    endHold();
    // Still running: streaming, or a trajectory appended to the hold meanwhile.
    halt();
    return true;
}

bool TrajectoryExecutor::isRunning() const
{
    return running_;
}

void TrajectoryExecutor::fail(const std::string &msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    state_.error_msg = msg;
    state_.done = true;
    RCLCPP_ERROR(kLogger, "%s", msg.c_str());
}

TrajectoryExecutor::State TrajectoryExecutor::getState() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

std::array<double, 6> TrajectoryExecutor::interpolateAt(double t) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return interpolate(t);
}

TrajectoryExecutor::Shaper TrajectoryExecutor::zvd(double hz)
{
    Shaper s;
    if (hz <= 0.0)
        return s;
    const double root = std::sqrt(1.0 - kShaperDamping * kShaperDamping);
    const double k = std::exp(-kShaperDamping * kPi / root);
    const double half = 0.5 / (hz * root);      // half the damped period
    const double sum = (1.0 + k) * (1.0 + k);
    s.delay_s = {0.0, half, 2.0 * half};
    s.weight = {1.0 / sum, 2.0 * k / sum, k * k / sum};
    return s;
}

void TrajectoryExecutor::setShaper(double hz)
{
    std::lock_guard<std::mutex> lock(mutex_);
    shaper_ = zvd(hz);
    if (hz > 0.0)
        RCLCPP_INFO(kLogger, "Streams shaped against %.2f Hz (ZVD): each trajectory ends "
                    "%.0f ms later", hz, shaper_.delay_s.back() * 1e3);
}

// The commanded position at trajectory time t: the trajectory at each of the
// shaper's delays, weighted. Caller must hold mutex_.
std::array<double, 6> TrajectoryExecutor::interpolate(double t) const
{
    std::array<double, 6> result{};
    for (size_t i = 0; i < shaper_.weight.size(); i++)
    {
        if (shaper_.weight[i] == 0.0)
            continue;
        const auto p = pointAt(t - shaper_.delay_s[i]);
        for (size_t j = 0; j < 6; j++)
            result[j] += shaper_.weight[i] * p[j];
    }
    return result;
}

// MoveIt trajectories have waypoints at irregular time intervals.
// Linearly interpolate joint positions (degrees) at time t between
// the two surrounding trajectory waypoints.  Caller must hold mutex_.
std::array<double, 6> TrajectoryExecutor::pointAt(double t) const
{
    // Caller must hold mutex_.
    if (joints_deg_.empty())
        return {};

    if (timestamps_.size() == 1 || t <= timestamps_.front())
        return joints_deg_.front();

    if (t >= timestamps_.back())
        return joints_deg_.back();

    // Find the segment containing t.
    size_t seg = 0;
    for (size_t i = 0; i < timestamps_.size() - 1; i++)
    {
        if (timestamps_[i + 1] >= t)
        {
            seg = i;
            break;
        }
    }

    double t0 = timestamps_[seg];
    double t1 = timestamps_[seg + 1];
    double alpha = (t1 > t0) ? (t - t0) / (t1 - t0) : 1.0;
    alpha = std::min(1.0, std::max(0.0, alpha));

    std::array<double, 6> result{};
    for (size_t j = 0; j < 6; j++)
    {
        result[j] = joints_deg_[seg][j] +
                     alpha * (joints_deg_[seg + 1][j] - joints_deg_[seg][j]);
    }
    return result;
}

void TrajectoryExecutor::servoLoop()
{
    // A late wake-up delays a ServoJ; the controller has nothing new to aim
    // at meanwhile and the arm dips. Ahead of the camera and planning threads
    // on a busy Pi, the servo thread wakes on time. Needs RLIMIT_RTPRIO
    // (LimitRTPRIO= in the systemd unit) or CAP_SYS_NICE.
    if (rt_priority_ > 0)
    {
        sched_param sp{};
        sp.sched_priority = rt_priority_;
        int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        static std::atomic<bool> warned{false};
        if (err != 0 && !warned.exchange(true))
            RCLCPP_WARN(kLogger, "Servo thread stays at normal priority: SCHED_FIFO %d refused (%s)",
                        rt_priority_, std::strerror(err));
    }

    // Each command covers packets_per_command_ feed packets, or
    // cycles_per_command_ motion cycles: its t, and the trajectory time
    // between commands.
    bool on_cycles = cycle_clock_ && cycle_clock_->alive();
    if (cycle_clock_ && on_cycles == cycles_warned_)
    {
        cycles_warned_ = !on_cycles;
        if (on_cycles)
            RCLCPP_INFO(kLogger, "Port %d gives the motion cycle again: pacing on it",
                        CycleClock::kPort);
        else
            RCLCPP_WARN(kLogger, "Port %d gives no motion cycle: pacing on the realtime feed, "
                        "whose commands the controller takes unevenly (more vibration)",
                        CycleClock::kPort);
    }
    const double period = on_cycles ? cycles_per_command_ * CycleClock::kCycleS
                                    : packets_per_command_ * commander_->realtimePeriodS();
    if (on_cycles)
        RCLCPP_INFO(kLogger,
                    "Servo loop started: a ServoJ every %d motion cycles (%.2f ms), %.2f ms "
                    "after the block, aheadtime=%.1f, gain=%.1f, points=%zu",
                    cycles_per_command_, period * 1e3, send_ms_, aheadtime_, gain_,
                    joints_deg_.size());
    else
        RCLCPP_INFO(kLogger,
                    "Servo loop started: a ServoJ every %d feed packets (%.2f ms), "
                    "aheadtime=%.1f, gain=%.1f, points=%zu",
                    packets_per_command_, period * 1e3, aheadtime_, gain_,
                    joints_deg_.size());

    // Wait for robot to be in ENABLE mode (5) before streaming ServoJ.
    // ServoJ is rejected if the robot is still RUNNING (7) from a
    // previous command.
    auto wait_start = std::chrono::steady_clock::now();
    while (running_)
    {
        if (halt_requested_)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.done = true;
            state_.halted = true;
            running_ = false;
            RCLCPP_INFO(kLogger, "Halted before the stream started: nothing sent");
            return;
        }
        // robot_mode comes off the realtime feed (TCP 30004), not the
        // dashboard. When that feed stalls the struct keeps whatever it last
        // held, so "the robot will not enable" and "we have no idea what the
        // robot is doing" arrive here looking identical — and the operator
        // chasing the resulting "current: 0" goes and stares at the arm
        // instead of the link. Tell them apart.
        int64_t age_ms = commander_->realtimeAgeMs();
        bool stale = age_ms < 0 || age_ms > kRealtimeStaleMs;

        uint64_t mode = 0;
        if (!stale)
        {
            RealTimeData rd = commander_->getRealData();
            mode = rd.robot_mode;
            if (mode == 5 || (movj_id_ != 0 && mode == 7))
                break;
            if (mode == 9 || mode == 11)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                state_.error_msg =
                    "Robot in error mode " + std::to_string(mode) +
                    " before trajectory start";
                state_.done = true;
                RCLCPP_ERROR(kLogger, "Robot mode %lu before start — aborting",
                             static_cast<unsigned long>(mode));
                running_ = false;
                return;
            }
        }
        if (std::chrono::steady_clock::now() - wait_start >
            std::chrono::seconds(10))
        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.error_msg =
                stale ? "Realtime feedback stale (" +
                            (age_ms < 0 ? std::string("no packet ever received")
                                        : std::to_string(age_ms) + " ms old") +
                            ") — robot mode unknown; check the TCP 30004 link"
                      : "Timeout waiting for ENABLE mode (current: " +
                            std::to_string(mode) + ")";
            state_.done = true;
            RCLCPP_ERROR(kLogger, "%s", state_.error_msg.c_str());
            running_ = false;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Where the controller is aiming before the first command. A target away
    // from the arm means it still holds an earlier motion's, and streaming
    // may start by driving towards it.
    std::array<double, 6> lo{}, hi{}, first{};  // the start-of-stream check (startFault)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        first = joints_deg_.front();
    }
    {
        RealTimeData rd = commander_->getRealData();
        std::array<double, 6> ctrl{}, actual{};
        double worst = 0.0;
        for (size_t j = 0; j < 6; j++)
        {
            ctrl[j] = rd.q_target[j];
            actual[j] = rd.q_actual[j];
            worst = std::max(worst, std::fabs(ctrl[j] - actual[j]));
        }
        if (worst > kTargetOffsetWarnDeg)
            RCLCPP_WARN(kLogger, "Before streaming: the controller's target %s is %.2f deg "
                        "from the arm %s", joints(ctrl).c_str(), worst, joints(actual).c_str());
        else
            RCLCPP_INFO(kLogger, "Before streaming: the controller's target is on the arm "
                        "(within %.3f deg)", worst);
        lo = hi = ctrl;
    }
    // Why the controller's target left the commanded path, with when and the
    // controller's uptime; empty past kStartWatchS or while it follows.
    auto start_fault = [&](double elapsed, const RealTimeData &rd) -> std::string {
        if (elapsed > kStartWatchS)
            return "";
        std::array<double, 6> ctrl{};
        for (size_t j = 0; j < 6; j++)
            ctrl[j] = rd.q_target[j];
        std::string what = startFault(first, lo, hi, ctrl);
        if (what.empty())
            return "";
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "%.0f ms into the stream (controller up %llu s) the controller's target "
                      "left the commanded path: ",
                      elapsed * 1e3, static_cast<unsigned long long>(rd.run_time));
        return buf + what + " — a controller fault, not the trajectory";
    };

    auto start_time = std::chrono::steady_clock::now();
    auto since_start = [&start_time](std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double>(t - start_time).count();
    };

    double total_duration;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        total_duration = state_.total_duration;
    }

    uint64_t iteration = 0;
    uint64_t base = 0;              // iteration at which the current trajectory began
    std::deque<SentServo> recent;
    auto last_send = start_time;
    double max_gap_ms = 0.0;
    auto traj_start = start_time;   // when the current trajectory began
    uint64_t sent_on = 0;           // the feed packet the latest command followed
    bool probe = false;             // the latest command probes the motion cycle
    std::chrono::steady_clock::time_point send_at;  // when the latest command was due out
    double max_send_late_ms = 0.0;  // moving commands on cycles: the latest after its time
    int sends_late_1ms = 0;
    int measured = phase_.measurements();
    int late_sends = 0;             // commands sent a packet or more late
    double max_reply_ms = 0.0;      // the controller's slowest ServoJ reply
    bool final_sent = false;        // the last point (or a halt's) has been sent
    double sent_elapsed = 0.0;      // trajectory time of the latest command
    bool halting = false;
    double rate = 1.0;              // trajectory time per wall time; falls in a halt
    double rate_step = 0.0;
    double halt_t = 0.0;
    bool watch_start = true;        // the start-of-stream check: the segment's first trajectory
    bool behind_movj = movj_id_ != 0;  // holding the first point until the MovJ has run
    // After the last command: arrival on it, then the hold window.
    std::array<double, 6> held{};
    double held_since = 0.0;        // s from the start, when it was sent
    double arrived_at = -1.0;       // s from the start; < 0 before arrival
    std::optional<ArrivalCheck> arrival;
    GoalTolerance tolerance;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        tolerance = tolerance_;
    }

    while (running_)
    {
        // In step with the controller: right after the motion cycle, or the
        // feed packet, this command is due on. A command held up a cycle past
        // it (a slow reply) delays the rest of the stream instead of being made up.
        if (on_cycles)
        {
            if (!cycle_clock_->alive())
            {
                // Same t on the feed: the trajectory runs a few % slower.
                RCLCPP_WARN(kLogger, "Port %d stopped giving the motion cycle: the stream "
                            "continues on the realtime feed", CycleClock::kPort);
                on_cycles = false;
                cycles_warned_ = true;
                sent_on = 0;
            }
            else
            {
                // On the predicted cycle, not the block's arrival: blocks arrive
                // late and bunched, which would turn 6-cycle gaps into 7 or 8.
                // A held command (its target not moving) probes the cycle instead.
                const auto now = std::chrono::steady_clock::now();
                phase_.update([this](uint64_t q) { return cycle_clock_->takenIn(q); });
                if (phase_.measurements() != measured)
                {
                    measured = phase_.measurements();
                    const auto &b = *phase_.boundary();
                    const double off_ms = std::remainder(b.send_ms - send_ms_,
                                                         CycleClock::kCycleS * 1000.0);
                    RCLCPP_INFO(kLogger, "Motion cycle measured from %zu held commands: taken a "
                                "block later from %.2f ms after the block (%zu on the wrong side "
                                "of it), the latest before it at %.2f ms; moving commands "
                                "belong at %.2f ms, sent at %.2f ms",
                                b.probes, b.phase_ms, b.misfits, b.edge_ms, b.send_ms, send_ms_);
                    if (std::abs(off_ms) > 0.5)
                        RCLCPP_WARN(kLogger, "Moving commands go %.2f ms from where the motion "
                                    "cycle puts them: set servo_send_ms to %.2f",
                                    -off_ms, b.send_ms);
                }
                probe = final_sent;
                const auto delay = std::chrono::microseconds(static_cast<int64_t>(
                    (probe ? phase_.nextProbeMs() : send_ms_) * 1e3));
                uint64_t want = sent_on == 0 ? cycle_clock_->dueAt(now) + 1
                                             : sent_on + cycles_per_command_;
                if (now > cycle_clock_->due(want + 1) + delay)
                {
                    late_sends++;
                    want = cycle_clock_->dueAt(now) + 1;
                }
                sent_on = want;
                send_at = cycle_clock_->due(want) + delay;
                std::this_thread::sleep_until(send_at);
            }
        }
        if (!on_cycles)
        {
            uint64_t want = sent_on == 0 ? commander_->realtimePackets() + 1
                                         : sent_on + packets_per_command_;
            uint64_t got = commander_->waitRealtimePacket(want - 1, std::chrono::milliseconds(200));
            if (got > want)
                late_sends++;
            if (got != 0)
                sent_on = got;      // none for 200 ms: the stale-feed check below stops the arm
        }

        // A trajectory appended during the hold continues the segment from
        // this period: same rhythm, no MovJ.
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (final_sent && pending_)
            {
                timestamps_ = std::move(pending_times_);
                joints_deg_ = std::move(pending_joints_);
                tolerance = tolerance_ = pending_tol_;
                pending_ = false;
                holding_ = false;
                settling_ = false;
                total_duration = timestamps_.back() + shaper_.delay_s.back();
                base = iteration;
                traj_start = std::chrono::steady_clock::now();
                final_sent = false;
                halting = false;
                rate = 1.0;
                arrived_at = -1.0;
                watch_start = false;
                RCLCPP_INFO(kLogger, "Appended a %.2f s trajectory: the segment continues",
                            total_duration);
            }
        }

        // Behind the segment's MovJ, the first point until the feed shows the
        // controller past it: it drops the ServoJ that arrive while the MovJ
        // runs (up to ~180 ms), and a trajectory already under way would start
        // with a jump.
        if (behind_movj)
        {
            uint64_t now_id = commander_->getRealData().currentCommandId;
            double waited = since_start(std::chrono::steady_clock::now());
            if (now_id > movj_id_)
            {
                behind_movj = false;
                RCLCPP_INFO(kLogger, "The MovJ ended %.0f ms into the stream", waited * 1e3);
            }
            else if (waited > kMovjWaitS)
            {
                behind_movj = false;
                RCLCPP_WARN(kLogger, "The controller is still on command %llu, not past the "
                            "MovJ (%llu), %.0f ms into the stream: moving on",
                            static_cast<unsigned long long>(now_id),
                            static_cast<unsigned long long>(movj_id_), waited * 1e3);
            }
            else
            {
                base = iteration;
            }
        }

        // The trajectory point for this command's slot, whenever it is sent.
        // The first slot at or after the end carries the last point itself.
        double elapsed = static_cast<double>(iteration - base) * period;
        if (!halting && !final_sent && halt_requested_)
        {
            if (iteration == 0)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                state_.done = true;
                state_.halted = true;
                RCLCPP_INFO(kLogger, "Halted before the first ServoJ: nothing sent");
                break;
            }
            double tool = linearSpeed(commander_->getRealData().TCP_speed_target);
            rate_step = haltRateStep(tool, halt_decel_mm_s2_, period);
            halting = true;
            halt_t = sent_elapsed;
            RCLCPP_INFO(kLogger, "Halting at %.2f s of %.2f s: tool %.0f mm/s, to a standstill "
                        "in %.0f ms at %.0f mm/s^2", sent_elapsed, total_duration, tool,
                        period / rate_step * 1e3, halt_decel_mm_s2_);
        }
        // In a halt the trajectory's time slows to a stop along the same path
        // (the average of the rate over the period: a linear deceleration).
        if (halting && !final_sent)
        {
            double before = rate;
            rate = std::max(0.0, rate - rate_step);
            halt_t += 0.5 * (before + rate) * period;
            elapsed = halt_t;
        }
        bool last = elapsed >= total_duration;
        if (last)
            elapsed = total_duration;
        bool halt_end = halting && rate <= 0.0;

        // Streamed to the end, or halted: the last command again, every period.
        std::array<double, 6> target;
        if (final_sent)
        {
            target = held;
        }
        else
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target = interpolate(elapsed);
        }

        // The feed is how the stream sees the arm; without it, stop the arm.
        int64_t age_ms = commander_->realtimeAgeMs();
        if (age_ms < 0 || age_ms > kStreamStaleMs)
        {
            int32_t stop_err = 0;
            commander_->sendServoCommand("Stop()", stop_err);
            fail("Realtime feedback stale (" + std::to_string(age_ms) +
                 " ms old) during the trajectory; the arm was stopped. "
                 "Check the TCP 30004 link");
            logRecentSends(recent, period);
            break;
        }

        // Check robot mode from real-time data.
        RealTimeData real_data = commander_->getRealData();
        uint64_t mode = real_data.robot_mode;
        std::string fault = watch_start && !final_sent ? start_fault(elapsed, real_data) : "";
        if (mode == 9 || mode == 11)
        {
            fail("Robot entered error mode " + std::to_string(mode) +
                 (fault.empty() ? "" : "; " + fault));
            logRecentSends(recent, period);
            break;
        }
        // The controller alarms by itself within ~75 ms, and that alarm and the
        // ClearError after it are what reset its state: no Stop(), no retry.
        if (!fault.empty())
        {
            fail(fault);
            logRecentSends(recent, period);
            break;
        }
        for (size_t j = 0; j < 6; j++)
        {
            lo[j] = std::min(lo[j], target[j]);
            hi[j] = std::max(hi[j], target[j]);
        }

        // Holding: arrival on the last command, the arrival limit, the hold window.
        if (final_sent)
        {
            double t = since_start(std::chrono::steady_clock::now()) - held_since;
            std::array<double, 6> offset{};
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (size_t j = 0; j < 6; j++)
                {
                    offset[j] = real_data.q_actual[j] - held[j];
                    state_.actual[j] = real_data.q_actual[j];
                    state_.actual_vel[j] = real_data.qd_actual[j];
                    state_.error[j] = -offset[j];
                }
            }
            if (arrived_at < 0.0)
            {
                bool now_arrived = arrival->update(t, offset);
                // A halt has no goal to reach: the arm stops where it stops.
                if (!now_arrived && t > tolerance.time_s && !halting)
                {
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        state_.goal_tolerance_violated = true;
                    }
                    char limit[32];
                    std::snprintf(limit, sizeof(limit), "%.2f", tolerance.time_s);
                    fail("The arm did not settle within " + joints(tolerance.position_deg) +
                         " deg of the last point in " + limit + " s: offset " + joints(offset) +
                         " deg");
                    break;
                }
                if (now_arrived || t > tolerance.time_s)
                {
                    arrived_at = since_start(std::chrono::steady_clock::now());
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_.done = true;
                    holding_ = hold_s_ > 0.0;
                    RCLCPP_INFO(kLogger, "%s %.0f ms after the last %s: offset %s deg%s",
                                now_arrived ? "Arrived" : "Halted, still settling",
                                t * 1e3, halting ? "command of the halt" : "point",
                                joints(offset).c_str(),
                                holding_ ? "; holding it for a following trajectory" : "");
                }
            }
            if (arrived_at >= 0.0 &&
                since_start(std::chrono::steady_clock::now()) - arrived_at >= hold_s_)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!pending_)
                {
                    if (holding_)
                        RCLCPP_INFO(kLogger, "Hold ended: no following trajectory");
                    holding_ = false;
                    break;
                }
            }
        }

        // Format and send ServoJ command.
        char cmd[256];
        std::snprintf(cmd, sizeof(cmd),
                      "ServoJ(%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                      "t=%.4f,aheadtime=%.1f,gain=%.1f)",
                      target[0], target[1], target[2],
                      target[3], target[4], target[5],
                      period, aheadtime_, gain_);

        int32_t err_id = 0;
        uint64_t queue = 0;
        auto send_time = std::chrono::steady_clock::now();
        bool ok = commander_->sendServoCommand(std::string(cmd), err_id, &queue);
        if (on_cycles && !probe)
        {
            double late_ms = std::chrono::duration<double, std::milli>(send_time - send_at).count();
            max_send_late_ms = std::max(max_send_late_ms, late_ms);
            sends_late_1ms += late_ms > 1.0;
        }
        if (on_cycles && probe && queue != 0)
            phase_.probed(queue, sent_on,
                          std::chrono::duration<double, std::milli>(
                              send_time - cycle_clock_->due(sent_on)).count());
        auto reply_time = std::chrono::steady_clock::now();
        max_reply_ms = std::max(
            max_reply_ms, std::chrono::duration<double, std::milli>(reply_time - send_time).count());

        SentServo sent{elapsed,
                       std::chrono::duration<double, std::milli>(send_time - last_send).count(),
                       target, {}, {}, linearSpeed(real_data.TCP_speed_target),
                       linearSpeed(real_data.TCP_speed_actual)};
        for (size_t j = 0; j < 6; j++)
        {
            sent.actual[j] = real_data.q_actual[j];
            sent.ctrl_target[j] = real_data.q_target[j];
        }
        if (iteration > 0)
            max_gap_ms = std::max(max_gap_ms, sent.gap_ms);
        last_send = send_time;
        recent.push_back(sent);
        if (recent.size() > kRecentSends)
            recent.pop_front();

        if (!ok || err_id != 0)
        {
            // A rejection at the start is how the fault usually shows; the
            // feed tells which.
            std::string why = watch_start ? start_fault(elapsed, commander_->getRealData()) : "";
            fail("ServoJ failed: err_id=" + std::to_string(err_id) +
                 (why.empty() ? "" : "; " + why));
            logRecentSends(recent, period);
            break;
        }

        if (!final_sent)
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (size_t i = 0; i < 6; i++)
                {
                    state_.desired_vel[i] = iteration > base ? (target[i] - state_.desired[i]) / period : 0.0;
                    state_.actual[i] = real_data.q_actual[i];
                    state_.actual_vel[i] = real_data.qd_actual[i];
                    state_.error[i] = target[i] - real_data.q_actual[i];
                }
                state_.elapsed = elapsed;
                state_.desired = target;
            }
            sent_elapsed = elapsed;
            if (last || halt_end)
            {
                final_sent = true;
                held = target;
                held_since = since_start(send_time);
                arrival.emplace(tolerance.position_deg);
                settling_ = true;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_.desired_vel = {};
                    state_.halted = halting;
                }
                RCLCPP_INFO(kLogger, "Trajectory %s: %.2f s (planned %.2f s), longest gap "
                            "between ServoJ commands %.1f ms (nominal %.1f ms), %d sent a "
                            "%s or more late; slowest reply %.1f ms%s",
                            halting ? "halted" : "streamed",
                            std::chrono::duration<double>(send_time - traj_start).count(),
                            total_duration, max_gap_ms,
                            period * 1e3, late_sends, on_cycles ? "cycle" : "packet",
                            max_reply_ms,
                            on_cycles ? ("; sends up to " +
                                         std::to_string(max_send_late_ms).substr(0, 4) +
                                         " ms after their time, " +
                                         std::to_string(sends_late_1ms) + " over 1 ms").c_str()
                                      : "");
            }
        }

        iteration++;
    }

    holding_ = false;
    settling_ = false;
    running_ = false;
}
