// A trajectory action for the arm that takes a new goal while the arm is moving, without a stop.
// It runs next to WMX R2 and sends the position of every engine cycle through the CyclicBuffer of WMX3.
//
// The action /seamless/follow_joint_trajectory has the same type as the action of WMX R2. Every point needs positions.
// Velocities and accelerations are 0 when they are left out, so give them for the points on the way.
// A new goal starts from the position, velocity and acceleration that the arm has at that moment: do not add a point for the
// start, and count time_from_start from there. A goal that would exceed the limits is rejected, and the old one goes on.
// With a time in header.stamp, the arm stays on the old goal until then, and time_from_start counts from that time.
//
// It can also follow a distance sensor. Publish the gap between the tool and the surface to /seamless/gap (std_msgs/msg/Float64)
// in meters, above 0 when the tool is too far, and call /seamless/correct (std_srvs/srv/SetBool) during a goal. With true, the arm
// moves along the tool, on top of the trajectory, until the gap is 0. With false, it goes back to the trajectory. Both take 0.5 s.
// A sensor that looks ahead of the tool publishes the points of the surface to /seamless/surface (geometry_msgs/msg/Point) instead,
// in meters in the frame of the base. Each one is used when the tool gets there, so the correction is not late.
// The correction stays within 3 mm. Without new values it stays as it is. The end of the goal ends it too.
//
// Usage: ros2 run wmx_r2_observe seamless_trajectory --ros-args -p lead_ms:=50 -p priority:=0 -p smoothing_ms:=10 -p tool_mm:=50.0
// lead_ms: how much motion waits in the engine. A new goal takes effect after this time.
// priority: 1 to 99 fills the buffer in a real-time thread (needs root). 0 uses an ordinary one.
// smoothing_ms: more makes the correction calmer when the values of the sensor are not, and slower.
// tool_mm: length of the tool on the flange, for /seamless/surface.
// The WMX R2 launch file must already be running, on the Simulation platform. Do not use the action of WMX R2 at the same time.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <CyclicBufferApi.h>

#include <pthread.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <iostream>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "kinematics.hpp"

using namespace wmx3Api;
using namespace std::chrono_literals;
using Follow = control_msgs::action::FollowJointTrajectory;
using Handle = rclcpp_action::ServerGoalHandle<Follow>;

constexpr int joints = 6;  // joint1 to joint6 are axes 0 to 5.
constexpr double cycle = 0.001;  // [s]
constexpr double max_velocity = 3.0, max_acceleration = 10.0;  // [rad/s], [rad/s^2]
constexpr double cancel_deceleration = 2.0;  // [rad/s^2]
constexpr double max_shift = 0.003, blend_time = 0.5;  // Of the correction: [m], [s].
constexpr int capacity = 1000;  // Cycles that fit in the buffer.

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

using Joints = std::array<double, joints>;
struct State {
    Joints position{}, velocity{}, acceleration{};
};

// A polynomial of degree 5 for each joint, which meets the position, velocity and acceleration at both ends.
class Segment {
public:
    Segment(const State& from, const State& to, double seconds) : seconds_(seconds) {
        const double t = seconds;
        for (int j = 0; j < joints; ++j) {
            const double p = from.position[j], v = from.velocity[j], a = from.acceleration[j];
            const double dp = to.position[j] - p - v * t - a * t * t / 2, dv = to.velocity[j] - v - a * t, da = to.acceleration[j] - a;
            c_[j] = {p, v, a / 2, (10 * dp - 4 * dv * t + da * t * t / 2) / (t * t * t),
                     (-15 * dp + 7 * dv * t - da * t * t) / (t * t * t * t), (6 * dp - 3 * dv * t + da * t * t / 2) / (t * t * t * t * t)};
        }
    }
    double seconds() const { return seconds_; }
    State at(double t) const {
        State s;
        for (int j = 0; j < joints; ++j) {
            const auto& c = c_[j];
            s.position[j] = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
            s.velocity[j] = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])));
            s.acceleration[j] = 2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5]));
        }
        return s;
    }

private:
    double seconds_;
    std::array<std::array<double, 6>, joints> c_;
};

struct Plan {
    std::vector<Segment> segments;
    State last;
    double seconds = 0;

    void add(const State& to, double duration) {
        segments.emplace_back(last, to, duration);
        last = to;
        seconds += duration;
    }
    // The part between two times. A piece of a polynomial of degree 5 is the one that meets its two ends.
    void copy(const Plan& from, double begin, double end) {
        double edge = 0;
        for (const auto& segment : from.segments) {
            edge += segment.seconds();
            if (edge > begin + 1e-6 && edge < end - 1e-6) add(from.at(edge), edge - begin - seconds);
        }
        add(from.at(end), end - begin - seconds);
    }
    State at(double t) const {
        for (const auto& segment : segments) {
            if (t < segment.seconds()) return segment.at(t);
            t -= segment.seconds();
        }
        return last;
    }
    void verify(double acceleration = max_acceleration) const {
        for (double t = 0; t < seconds; t += cycle) {
            const State s = at(t);
            for (int j = 0; j < joints; ++j)
                if (std::abs(s.velocity[j]) > max_velocity || std::abs(s.acceleration[j]) > acceleration)
                    throw std::runtime_error("joint" + std::to_string(j + 1) + " would exceed the limits");
        }
    }
};

// How far the arm is moved along the tool, to follow the sensor. It is always smooth, also when the sensor is not.
class Shift {
public:
    explicit Shift(double smoothing = 0.01) : smoothing_(smoothing) {}
    // A new value of the sensor. now is the shift that the arm had at that moment, so now + gap is where the surface is.
    void measure(double gap, double now) { surface_ = std::clamp(now + gap, -max_shift, max_shift); }
    void follow(bool on) { on_ = on; }
    void forget() { known_.clear(); }  // The times of a new trajectory start from 0 again.
    // A place ahead: the shift that the arm will need at this time of the trajectory. now is the time of the next call of next().
    void expect(double time, double shift, double now) {
        if (known_.empty()) known_.emplace_back(now + 2 * smoothing_, value_);
        if (time > known_.back().first) known_.emplace_back(time, std::clamp(shift, -max_shift, max_shift));
    }
    // The shift for this time of the trajectory.
    double next(double time) {
        if (!known_.empty()) {
            time += 2 * smoothing_;  // The value below comes this much later than the target.
            while (known_.size() > 1 && known_[1].first <= time) known_.pop_front();
            const auto [t, s] = known_[0];
            surface_ = known_.size() == 1 || time < t ? s : s + (known_[1].second - s) * (time - t) / (known_[1].first - t);
        }
        blend_ = std::clamp(blend_ + (on_ ? cycle : -cycle) / blend_time, 0.0, 1.0);
        const double target = surface_ * blend_ * blend_ * (3 - 2 * blend_);
        speed_ += ((target - value_) / smoothing_ - 2 * speed_) / smoothing_ * cycle;
        value_ += speed_ * cycle;
        still_ = (on_ ? blend_ == 1 : blend_ == 0) && std::abs(target - value_) < 1e-7 && std::abs(speed_) < 1e-6;
        if (still_) value_ = target, speed_ = 0;
        return value_;
    }
    bool still() const { return still_; }

private:
    double smoothing_;  // [s]
    double surface_ = 0, blend_ = 0, value_ = 0, speed_ = 0;
    bool on_ = false, still_ = true;
    std::deque<std::pair<double, double>> known_;  // Times and shifts, from the places ahead.
};

class SeamlessTrajectory : public rclcpp::Node {
public:
    SeamlessTrajectory() : Node("seamless_trajectory") {
        lead_ = declare_parameter("lead_ms", 50);
        const int priority = declare_parameter("priority", 0);
        tool_ = declare_parameter("tool_mm", 50.0) / 1000;
        smoothing_ = declare_parameter("smoothing_ms", 10) / 1000.0;
        if (smoothing_ < 0.005 || smoothing_ > 0.5) throw std::runtime_error("Parameter out of range");
        if (lead_ < 5 || lead_ > capacity / 2 || priority < 0 || priority > 99) throw std::runtime_error("Parameter out of range");
        check(api_.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000), "CreateDevice");
        try {
            ModulesInfoA modules;
            check(api_.GetModulesInfo(&modules), "GetModulesInfo");
            for (int i = 0; i < modules.numOfModule; ++i)
                if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
                    throw std::runtime_error("Only the simulation platform is supported");
        } catch (...) {
            api_.CloseDevice();
            throw;
        }
        axes_.axisCount = joints;
        for (int j = 0; j < joints; ++j) axes_.axis[j] = j;
        // Open the buffer once and never close it, because the engine stopped answering now and then when it was closed.
        // It stays in the engine until the engine ends, and the next start of this node uses it again.
        const int opened = buffer_.OpenCyclicBuffer(&axes_, capacity);
        if (opened != 0 && opened != CyclicBufferErrorCode::BufferAlreadyOpened) {
            api_.CloseDevice();
            check(opened, "OpenCyclicBuffer");
        }
        filler_ = std::thread([this] { fill(); });
        const sched_param parameter{priority};
        if (priority > 0 && pthread_setschedparam(filler_.native_handle(), SCHED_FIFO, &parameter) != 0)
            RCLCPP_WARN(get_logger(), "No permission for real-time priority");
        server_ = rclcpp_action::create_server<Follow>(
            this, "seamless/follow_joint_trajectory",
            [this](const rclcpp_action::GoalUUID& id, std::shared_ptr<const Follow::Goal> goal) { return accept(id, *goal); },
            [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](std::shared_ptr<Handle> handle) {
                std::lock_guard lock(mutex_);
                handles_.push_back(handle);
            });
        gap_ = create_subscription<std_msgs::msg::Float64>("seamless/gap", rclcpp::SensorDataQoS().keep_last(1),
            [this](const std_msgs::msg::Float64& message) { measured(message.data); });
        surface_ = create_subscription<geometry_msgs::msg::Point>("seamless/surface", rclcpp::SensorDataQoS().keep_last(10),
            [this](const geometry_msgs::msg::Point& point) { seen({point.x, point.y, point.z}); });
        correct_ = create_service<std_srvs::srv::SetBool>("seamless/correct",
            [this](const std_srvs::srv::SetBool::Request::SharedPtr request, std_srvs::srv::SetBool::Response::SharedPtr response) {
                std::lock_guard lock(mutex_);
                response->success = running_ && !planned();
                if (response->success) shift_.follow(request->data);
                else response->message = "No goal is running";
            });
        RCLCPP_INFO(get_logger(), "ready, lead %d ms, priority %d", lead_, priority);
    }

    ~SeamlessTrajectory() override {
        closing_ = true;
        filler_.join();
        if (running_) buffer_.ExecQuickStop(&axes_);
        if (running_) motion_.motion->Wait(&axes_);
        api_.CloseDevice();
    }

private:
    // The whole trajectory is in the engine.
    bool planned() const { return queued_ >= total(); }
    // Cycles of the trajectory. The small number keeps a rounding error from adding one.
    int total() const { return static_cast<int>(std::ceil(plan_.seconds / cycle - 1e-6)); }

    void measured(double gap) {
        std::lock_guard lock(mutex_);
        if (!running_ || planned() || !std::isfinite(gap)) return;
        CyclicBufferMultiAxisStatus status;
        if (buffer_.GetStatus(&axes_, &status) != 0) return;
        const std::size_t ahead = status.status[0].remainCount;  // Cycles that the arm has not reached yet.
        if (ahead < shifts_.size()) shift_.measure(gap, shifts_[shifts_.size() - 1 - ahead]);
    }

    // A point of the surface ahead. Find when the line of the tool passes it, and how far the tool must be shifted there.
    void seen(const Eigen::Vector3d& point) {
        std::lock_guard lock(mutex_);
        if (!running_ || planned() || !point.allFinite()) return;
        const auto look = [&](int n) {  // Distance from the line of the tool, and along it from the tip.
            const Flange f = flange(plan_.at(n * cycle).position);
            const Eigen::Vector3d away = point - f.position;
            const double along = away.dot(f.orientation.col(2));
            return std::pair((away - along * f.orientation.col(2)).norm(), along - tool_);
        };
        const int last = static_cast<int>(plan_.seconds / cycle);
        CyclicBufferMultiAxisStatus status;
        if (buffer_.GetStatus(&axes_, &status) != 0) return;
        place_ = std::max(place_, queued_ - static_cast<int>(status.status[0].remainCount));
        auto here = look(place_);
        for (int i = 0; i < 300 && place_ < last; ++i) {
            const auto next = look(place_ + 1);
            if (next.first > here.first + 1e-9) break;
            here = next;
            ++place_;
        }
        if (here.first < 0.001) shift_.expect(place_ * cycle, here.second, (queued_ + 1) * cycle);
    }

    State now() {
        CoreMotionStatus status;
        check(motion_.GetStatus(&status), "GetStatus");
        State s;
        for (int j = 0; j < joints; ++j) {
            if (status.axesStatus[j].opState != OperationState::Idle) throw std::runtime_error("The arm is already moving");
            s.position[j] = status.axesStatus[j].posCmd;
        }
        return s;
    }

    // From the first cycle that is not in the engine yet to this time.
    int cycles_until(const builtin_interfaces::msg::Time& stamp) {
        unsigned int left = 0;  // When the arm stands still, the engine begins at once.
        if (running_) {
            CyclicBufferMultiAxisStatus status;
            check(buffer_.GetStatus(&axes_, &status), "GetStatus");
            left = status.status[0].remainCount;
        }
        return static_cast<int>(std::lround((rclcpp::Time(stamp, RCL_ROS_TIME) - get_clock()->now()).seconds() / cycle)) - static_cast<int>(left);
    }

    rclcpp_action::GoalResponse accept(const rclcpp_action::GoalUUID& id, const Follow::Goal& goal) {
        std::lock_guard lock(mutex_);
        try {
            const auto& trajectory = goal.trajectory;
            std::array<std::size_t, joints> column;
            for (int j = 0; j < joints; ++j) {
                const auto found = std::find(trajectory.joint_names.begin(), trajectory.joint_names.end(), "joint" + std::to_string(j + 1));
                if (found == trajectory.joint_names.end()) throw std::runtime_error("A joint is missing");
                column[j] = found - trajectory.joint_names.begin();
            }
            // The first cycle that is not in the engine yet is where the new goal begins.
            Plan plan;
            plan.last = running_ ? plan_.at(queued_ * cycle) : now();
            if (trajectory.header.stamp.sec != 0) {
                const double wait = cycles_until(trajectory.header.stamp) * cycle;
                if (wait < 0 || wait > 10) throw std::runtime_error("The start time is too early or too late");
                if (wait > 0 && running_) plan.copy(plan_, queued_ * cycle, queued_ * cycle + wait);
                else if (wait > 0) plan.add(plan.last, wait);
            }
            const double offset = plan.seconds;
            const auto value = [&](const std::vector<double>& values, int j) {
                if (values.empty()) return 0.0;
                if (values.size() != trajectory.joint_names.size() || !std::isfinite(values[column[j]])) throw std::runtime_error("Bad point");
                return values[column[j]];
            };
            for (const auto& point : trajectory.points) {
                State to;
                if (point.positions.empty()) throw std::runtime_error("A point has no positions");
                for (int j = 0; j < joints; ++j) {
                    to.position[j] = value(point.positions, j);
                    to.velocity[j] = value(point.velocities, j);
                    to.acceleration[j] = value(point.accelerations, j);
                }
                const double duration = rclcpp::Duration(point.time_from_start).seconds() + offset - plan.seconds;
                if (duration < cycle) throw std::runtime_error("The times must rise from above 0");
                plan.add(to, duration);
            }
            if (plan.segments.empty()) throw std::runtime_error("No points");
            for (int j = 0; j < joints; ++j)
                if (plan.last.velocity[j] != 0 || plan.last.acceleration[j] != 0) throw std::runtime_error("The last point must stand still");
            plan.verify();
            start(plan, id);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Rejected: %s", e.what());
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void start(const Plan& plan, const rclcpp_action::GoalUUID& id) {
        plan_ = plan;
        goal_ = id;
        queued_ = 0;
        place_ = 0;
        stopping_ = false;
        if (running_) {
            shift_.forget();
            return;
        }
        running_ = true;
        shift_ = Shift(smoothing_);
        shifts_.assign(1, 0.0);
        extra_ = Joints{};
        try {
            top_up();
            check(buffer_.Execute(&axes_), "Execute");
        } catch (...) {
            buffer_.Abort(&axes_);
            running_ = false;
            throw;
        }
    }

    // Bring the motion that waits in the engine up to the lead. Returns how much was still there.
    unsigned int top_up() {
        CyclicBufferMultiAxisStatus status;
        check(buffer_.GetStatus(&axes_, &status), "GetStatus");
        const unsigned int left = status.status[0].remainCount;
        int count = lead_ - static_cast<int>(left);
        if (shift_.still()) count = std::min(count, total() - queued_);
        if (count <= 0) return left;
        commands_.resize(count);
        for (int i = 0; i < count; ++i) {
            State s = plan_.at((queued_ + i + 1) * cycle);
            shifts_.push_back(shift_.next((queued_ + i + 1) * cycle));
            if (shifts_.size() > capacity) shifts_.pop_front();
            if (shifts_.back() != 0) correct(s);
            for (int j = 0; j < joints; ++j) {
                commands_[i].cmd[j].type = CyclicBufferCommandType::AbsolutePos;
                commands_[i].cmd[j].command = s.position[j];
                commands_[i].cmd[j].intervalCycles = 1;
            }
        }
        check(buffer_.AddCommand(&axes_, commands_.data(), count), "AddCommand");
        queued_ += count;
        return left;
    }

    // Add the shift along the tool to the joint angles.
    void correct(State& s) {
        Joints seed;
        for (int j = 0; j < joints; ++j) seed[j] = s.position[j] + extra_[j];
        const Joints corrected = along_tool(s.position, shifts_.back(), seed);
        for (int j = 0; j < joints; ++j) {
            const double extra = corrected[j] - s.position[j];
            if (std::abs(s.velocity[j] + (extra - extra_[j]) / cycle) > max_velocity) throw std::runtime_error("The correction is too fast");
            extra_[j] = extra;
        }
        s.position = corrected;
    }

    // Slow down from the present speed and acceleration. All joints use the same time, so that the strongest one stays inside
    // cancel_deceleration. If the arm accelerates or brakes harder than that already, its present acceleration is the limit.
    void slow_down() {
        const State from = plan_.at(queued_ * cycle);
        double present = cancel_deceleration;
        for (double a : from.acceleration) present = std::max(present, std::abs(a) + 1e-6);
        for (const double limit : {present, max_acceleration}) {
            for (double seconds = 0.1; seconds < 3; seconds += 0.05) {
                Plan plan;
                plan.last = from;
                State to;
                // With this distance, the speed is a polynomial of degree 3, which does not swing.
                for (int j = 0; j < joints; ++j)
                    to.position[j] = from.position[j] + from.velocity[j] * seconds / 2 + from.acceleration[j] * seconds * seconds / 12;
                plan.add(to, seconds);
                try {
                    plan.verify(limit);
                } catch (const std::exception&) {
                    continue;
                }
                plan_ = plan;
                queued_ = 0;
                place_ = 0;
                shift_.forget();
                stopping_ = true;
                return;
            }
        }
        throw std::runtime_error("No way to slow down");  // Then the engine stops the arm.
    }

    void finish(const std::shared_ptr<Handle>& handle, int code, const std::string& text) {
        auto result = std::make_shared<Follow::Result>();
        result->error_code = code;
        result->error_string = text;
        if (handle->is_canceling()) handle->canceled(result);
        else if (code == Follow::Result::SUCCESSFUL) handle->succeed(result);
        else handle->abort(result);
    }

    void fill() {
        while (!closing_) {
            {
                std::lock_guard lock(mutex_);
                try {
                    step();
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(get_logger(), "%s", e.what());
                    buffer_.ExecQuickStop(&axes_);
                    running_ = false;
                    for (const auto& handle : handles_) finish(handle, Follow::Result::PATH_TOLERANCE_VIOLATED, e.what());
                    handles_.clear();
                }
            }
            std::this_thread::sleep_for(1ms);
        }
    }

    void step() {
        if (!running_) return;
        const unsigned int left = top_up();
        const bool all = planned() && shift_.still();
        lowest_ = all ? lowest_ : std::min(lowest_, left);
        for (auto it = handles_.begin(); it != handles_.end();) {
            const bool present = (*it)->get_goal_id() == goal_;
            if (!present) {
                finish(*it, Follow::Result::INVALID_GOAL, "Replaced by a newer goal");
                it = handles_.erase(it);
                continue;
            }
            if ((*it)->is_canceling() && !stopping_) slow_down();
            ++it;
        }
        if (all && left == 0 && !handles_.empty()) {
            check(buffer_.Abort(&axes_), "Abort");  // The arm stands still. This gives the axes back to WMX R2.
            running_ = false;
            RCLCPP_INFO(get_logger(), "finished, at least %u ms were waiting in the engine", lowest_);
            lowest_ = capacity;
            finish(handles_.front(), Follow::Result::SUCCESSFUL, "");
            handles_.clear();
        }
    }

    WMX3Api api_;
    CoreMotion motion_{&api_};
    CyclicBuffer buffer_{&api_};
    AxisSelection axes_;
    std::mutex mutex_;
    Plan plan_;
    rclcpp_action::GoalUUID goal_{};
    int lead_ = 50, queued_ = 0;  // Cycles.
    unsigned int lowest_ = capacity;
    bool running_ = false, stopping_ = false;
    double smoothing_ = 0.01, tool_ = 0.05;  // [s], [m]
    int place_ = 0;  // The cycle of the trajectory in which the tool gets to the last point of /seamless/surface.
    Shift shift_;
    std::deque<double> shifts_;  // Of the cycles in the engine, and of those before them.
    Joints extra_{};  // What the shift adds to the joint angles.
    std::vector<CyclicBufferMultiAxisCommands> commands_;
    std::vector<std::shared_ptr<Handle>> handles_;
    std::atomic<bool> closing_{false};
    std::thread filler_;
    rclcpp_action::Server<Follow>::SharedPtr server_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gap_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr surface_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr correct_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<SeamlessTrajectory>());
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
