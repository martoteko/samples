// Sends ROS 2 commands to the WMX R2 nodes and records what axes 0 and 1 do in every engine cycle.
// Usage: observe <output directory> <run number> <mode>...
// The WMX R2 launch file must already be running, on the Simulation platform.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <LogApi.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <wmx_r2_message/srv/set_axes.hpp>
#include <wmx_r2_message/srv/start_axes_pose.hpp>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Follow = control_msgs::action::FollowJointTrajectory;

constexpr int axis_count = 2;    // Axes in the log: both wheels, or joint1 and joint2.
constexpr int joint_count = 6;   // Joints of the arm.
constexpr double speed = 0.475;  // m/s, which is 5 rad/s at a wheel of radius 0.095 m.

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

struct Session {
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("wmx_r2_observe");
    WMX3Api api;
    CoreMotion core{&api};
    Log log{&api};
    std::multimap<long long, std::string> events;

    Session() {
        check(api.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000), "CreateDevice");
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        for (int i = 0; i < modules.numOfModule; ++i) {
            if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
                throw std::runtime_error("Only the simulation platform is supported");
        }
        if (status().engineState != EngineState::Communicating) throw std::runtime_error("Start the WMX R2 launch file first");
    }
    ~Session() { api.CloseDevice(); }

    CoreMotionStatus status() {
        CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s;
    }
    void note(const std::string& text) { events.emplace(status().cycleCounter[0], text); }
    // Wait until axis 0 is commanded past a position.
    void until_pos(double position) {
        for (const auto deadline = Clock::now() + 5s; Clock::now() < deadline; std::this_thread::sleep_for(1ms)) {
            const double now = status().axesStatus[0].posCmd;
            if (std::isnan(now)) throw std::runtime_error("The command position is NaN");
            if (now >= position) return;
        }
        throw std::runtime_error("The axis did not reach the position");
    }
    void until_still() {
        for (auto still = Clock::now(); Clock::now() - still < 300ms; std::this_thread::sleep_for(5ms)) {
            const auto s = status();
            for (int i = 0; i < axis_count; ++i) {
                if (std::abs(s.axesStatus[i].actualVelocity) > 1e-6) still = Clock::now();
            }
        }
    }
};

// ---- Wheels: differential_drive_controller ----

// Publish the same velocity at 20 Hz for two seconds, then fall silent.
// The time in the header is shifted by offset_ms from this computer's clock. Without a clock it is left at zero.
void drive_then_silence(Session& s, bool stamped, int offset_ms, bool stop_message = false) {
    auto publisher = s.node->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel_safe", 1);
    const auto deadline = Clock::now() + 5s;
    while (publisher->get_subscription_count() == 0) {
        if (Clock::now() > deadline) throw std::runtime_error("differential_drive_controller is not listening");
        std::this_thread::sleep_for(10ms);
    }
    geometry_msgs::msg::TwistStamped message;
    message.twist.linear.x = speed;
    auto next = Clock::now();
    for (int i = 0; i < 41; ++i) {
        if (stamped) message.header.stamp = s.node->now() + rclcpp::Duration(std::chrono::milliseconds(offset_ms));
        if (i == 0) s.note("first message");
        if (i == 40) {
            if (stop_message) message.twist.linear.x = 0;
            s.note(stop_message ? "stop message" : "last message");
        }
        publisher->publish(message);
        std::this_thread::sleep_until(next += 50ms);
    }
    if (stop_message) std::this_thread::sleep_for(100ms);  // Let it arrive before the publisher disappears.
    std::this_thread::sleep_for(std::chrono::milliseconds(std::max(offset_ms, 0)) + 500ms);
}

// ---- Arm: joint_trajectory_controller ----

struct Point { double seconds, joint1; };

void set_in_pos_width(Session& s, double width) {
    for (int i = 0; i < joint_count; ++i) {
        Config::FeedbackParam p;
        check(s.core.config->GetFeedbackParam(i, &p), "GetFeedbackParam");
        p.inPosWidth = width;
        check(s.core.config->SetFeedbackParam(i, &p), "SetFeedbackParam");
    }
}

void arm_home(Session& s) {
    for (int i = 0; i < joint_count; ++i) {
        Motion::PosCommand home(i, 0, Profile::SetupTrapezoidal(2, 20, 20));
        check(s.core.motion->StartPos(&home), "Return to 0");
    }
    for (int i = 0; i < joint_count; ++i) check(s.core.motion->Wait(i), "Wait");
}

struct Arm {
    Session& s;
    rclcpp_action::Client<Follow>::SharedPtr client;
    explicit Arm(Session& session) : s(session) {
        client = rclcpp_action::create_client<Follow>(s.node, "/movensys_manipulator_arm_controller/follow_joint_trajectory");
        if (!client->wait_for_action_server(5s)) throw std::runtime_error("joint_trajectory_controller is not listening");
    }
    // Only joint1 moves. Returns a future for the result.
    auto send(const std::vector<Point>& points, const std::string& name) {
        Follow::Goal goal;
        for (int i = 1; i <= joint_count; ++i) goal.trajectory.joint_names.push_back("joint" + std::to_string(i));
        for (const auto& p : points) {
            auto& point = goal.trajectory.points.emplace_back();
            point.positions.assign(joint_count, 0.0);
            point.positions[0] = p.joint1;
            point.time_from_start = rclcpp::Duration::from_seconds(p.seconds);
        }
        auto done = std::make_shared<std::promise<void>>();
        rclcpp_action::Client<Follow>::SendGoalOptions options;
        options.result_callback = [this, name, done](const auto& result) {
            const char* text = result.code == rclcpp_action::ResultCode::SUCCEEDED ? " succeeded"
                             : result.code == rclcpp_action::ResultCode::CANCELED ? " canceled" : " aborted";
            s.note(name + text);
            std::cout << "  " << name << text << " code=" << result.result->error_code << ' ' << result.result->error_string << std::endl;
            done->set_value();
        };
        s.note(name + " sent");
        client->async_send_goal(goal, options);
        return done->get_future();
    }
    void call_at(double position, const std::string& service, int value) {
        s.until_pos(position);
        call(service, value);
    }
    // Call a wmx_core_motion_node service for every joint.
    void call(const std::string& service, int value) {
        auto caller = s.node->create_client<wmx_r2_message::srv::SetAxes>(service);
        if (!caller->wait_for_service(5s)) throw std::runtime_error(service + " is not available");
        auto request = std::make_shared<wmx_r2_message::srv::SetAxes::Request>();
        for (int i = 0; i < joint_count; ++i) { request->axis.push_back(i); request->data.push_back(value); }
        s.note(service.substr(service.rfind('/') + 1) + (value ? " 1" : " 0") + " called");
        const auto answer = caller->async_send_request(request).share();
        if (answer.wait_for(5s) != std::future_status::ready) throw std::runtime_error(service + " did not answer");
        std::cout << "  " << service << " success=" << answer.get()->success << ' ' << answer.get()->message << std::endl;
    }
    void run(const std::vector<Point>& points) {
        wait(send(points, "goal"));
    }
    static void wait(const std::future<void>& result) {
        if (result.wait_for(10s) != std::future_status::ready) throw std::runtime_error("No result");
    }
};

// A smooth move from a to b, sampled every 0.1 s as a planner would.
std::vector<Point> smooth(double a, double b, double seconds) {
    std::vector<Point> points;
    const int n = static_cast<int>(std::lround(seconds * 10));
    for (int i = 0; i <= n; ++i) {
        const double t = double(i) / n;
        points.push_back({t * seconds, a + (b - a) * t * t * t * (10 - 15 * t + 6 * t * t)});
    }
    return points;
}

// ---- Single axes: wmx_core_motion_node ----

constexpr double axis_target = 1000, axis_speed = 1000, axis_accel = 10000;

void axes_home(Session& s) {
    for (int i = 0; i < axis_count; ++i) {
        check(s.core.axisControl->SetServoOn(i, 1, 5000), "Servo on");
        Motion::PosCommand home(i, 0, Profile::SetupTrapezoidal(20000, 200000, 200000));
        check(s.core.motion->StartPos(&home), "Return to 0");
    }
    for (int i = 0; i < axis_count; ++i) check(s.core.motion->Wait(i), "Wait");
}

// One request that names both axes.
void service_move(Session& s) {
    auto client = s.node->create_client<wmx_r2_message::srv::StartAxesPose>("/wmx/axes/start_pos");
    if (!client->wait_for_service(5s)) throw std::runtime_error("wmx_core_motion_node is not listening");
    auto request = std::make_shared<wmx_r2_message::srv::StartAxesPose::Request>();
    request->axis = {0, 1};
    request->target = {axis_target, axis_target};
    request->velocity = {axis_speed, axis_speed};
    request->acc = request->dec = {axis_accel, axis_accel};
    s.note("request sent");
    auto answer = client->async_send_request(request);
    if (answer.wait_for(5s) != std::future_status::ready) throw std::runtime_error("No answer");
    const auto response = answer.get();
    s.note(response->success ? "answer: success" : "answer: failure");
    if (!response->success) throw std::runtime_error(response->message);
}

// One WMX3 call that starts both axes.
void api_move(Session& s) {
    Motion::PosCommand moves[axis_count];
    for (int i = 0; i < axis_count; ++i)
        moves[i] = Motion::PosCommand(i, axis_target, Profile::SetupTrapezoidal(axis_speed, axis_accel, axis_accel));
    s.note("StartPos called");
    check(s.core.motion->StartPos(axis_count, moves), "StartPos");
}

// The same move as terminal-pos, from this program.
void api_move_one(Session& s) {
    Motion::PosCommand move(0, axis_target, Profile::SetupTrapezoidal(axis_speed, axis_accel, axis_accel));
    s.note("StartPos called");
    check(s.core.motion->StartPos(&move), "StartPos");
}

// Send nothing. Wait for a move that somebody else starts, for example with "ros2 service call".
void wait_for_terminal(Session& s) {
    std::cout << "  recording, move axis 0 from another terminal within 60 seconds" << std::endl;
    for (const auto deadline = Clock::now() + 60s; Clock::now() < deadline; std::this_thread::sleep_for(1ms)) {
        if (s.status().axesStatus[0].velocityCmd != 0) return;
    }
    throw std::runtime_error("Axis 0 did not move");
}

// Interrupt goal 1 by switching the servos off, return to 0 and send the same goal again.
void next_goals(Session& s, bool stop_first) {
    Arm arm(s);
    auto result = arm.send(smooth(0, 1, 2), "goal 1");
    s.until_pos(0.5);
    if (stop_first) {
        arm.call("/wmx/axes/stop", 0);
        s.until_still();
    }
    arm.call("/wmx/axes/set_servo_on", 0);
    std::this_thread::sleep_for(500ms);
    arm.call("/wmx/axes/set_servo_on", 1);
    arm.wait(result);
    arm_home(s);
    s.note("back at 0");
    result = arm.send(smooth(0, 1, 2), "goal 2");
    if (result.wait_for(4s) == std::future_status::ready) return;
    s.note("no result, cancel requested");
    arm.client->async_cancel_all_goals();
    arm.wait(result);
    arm.call("/wmx/axes/set_servo_on", 0);
    std::this_thread::sleep_for(500ms);
    arm.call("/wmx/axes/set_servo_on", 1);
    arm.wait(arm.send(smooth(0, 1, 2), "goal 3"));
}

struct Mode {
    std::function<void(Session&)> prepare, run;
};
const auto nothing = [](Session&) {};
const auto arm_ready = [](Session& s) {
    set_in_pos_width(s, 0.001);
    arm_home(s);
};
const auto wheels = [](bool stamped, int offset_ms, bool stop_message = false) {
    return Mode{nothing, [=](Session& s) { drive_then_silence(s, stamped, offset_ms, stop_message); }};
};
const auto follow = [](std::vector<Point> points) {
    return Mode{arm_ready, [=](Session& s) { Arm(s).run(points); }};
};
constexpr double midway = 0.5;

const std::map<std::string, Mode> modes = {
    {"service-pos", {axes_home, service_move}},
    {"api-pos", {axes_home, api_move}},
    {"api-one", {axes_home, api_move_one}},
    {"terminal-pos", {axes_home, wait_for_terminal}},
    {"stamp-now", wheels(true, 0)},
    {"stamp-zero", wheels(false, 0)},
    {"stamp-ahead-1000", wheels(true, 1000)},
    {"stamp-ahead-3000", wheels(true, 3000)},
    {"stamp-behind-220", wheels(true, -220)},
    {"stamp-behind-500", wheels(true, -500)},
    {"stop-message", wheels(true, 0, true)},
    {"first-current", follow({{0, 0}, {1, 0.3}, {2, 0.6}, {3, 1}})},
    {"first-missing", follow({{1, 0.3}, {2, 0.6}, {3, 1}})},
    {"first-stale", follow(smooth(0.1, 1, 2))},
    {"first-fresh", follow(smooth(0, 1, 2))},
    {"two-points", follow({{0, 0}, {2, 1}})},
    {"one-point", follow({{2, 1}})},
    {"goal-complete", follow(smooth(0, 1, 2))},
    {"goal-wide", {[](Session& s) { arm_ready(s); set_in_pos_width(s, 1000); }, [](Session& s) { Arm(s).run(smooth(0, 1, 2)); }}},
    {"goal-stopped", {arm_ready, [](Session& s) {
        Arm arm(s);
        auto result = arm.send(smooth(0, 1, 2), "goal");
        arm.call_at(midway, "/wmx/axes/stop", 0);
        arm.wait(result);
    }}},
    {"goal-canceled", {arm_ready, [](Session& s) {
        Arm arm(s);
        auto result = arm.send(smooth(0, 1, 2), "goal");
        s.until_pos(midway);
        s.note("cancel requested");
        arm.client->async_cancel_all_goals();
        arm.wait(result);
    }}},
    {"goal-servo-off", {arm_ready, [](Session& s) {
        Arm arm(s);
        auto result = arm.send(smooth(0, 1, 2), "goal");
        arm.call_at(midway, "/wmx/axes/set_servo_on", 0);
        if (result.wait_for(2s) == std::future_status::ready) throw std::runtime_error("The goal ended early");
        s.note("still no result");
        arm.call("/wmx/axes/set_servo_on", 1);
        arm.wait(result);
    }}},
    // Restart the launch file after these two: the first leaves the engine unable to run a spline.
    {"next-after-servo-off", {arm_ready, [](Session& s) { next_goals(s, false); }}},
    {"next-after-stop", {arm_ready, [](Session& s) { next_goals(s, true); }}},
    {"goal-second", {arm_ready, [](Session& s) {
        Arm arm(s);
        auto first = arm.send(smooth(0, 1, 2), "goal 1");
        s.until_pos(midway);
        auto second = arm.send(smooth(midway, 0, 2), "goal 2");
        arm.wait(second);
        arm.wait(first);
    }}},
};

void record(Session& s, const std::string& mode, const std::filesystem::path& output) {
    if (std::filesystem::exists(output)) throw std::runtime_error("Output exists: " + output.string());
    modes.at(mode).prepare(s);
    s.until_still();
    s.events.clear();

    const int selected[axis_count] = {0, 1};
    AxisSelection axes(axis_count, selected);
    MemoryLogOptions options;
    check(s.log.OpenMemoryLogBuffer(0), "OpenMemoryLogBuffer");
    struct Closer {
        Log& log;
        ~Closer() {
            log.StopMemoryLog(0);
            std::this_thread::sleep_for(20ms);
            log.CloseMemoryLogBuffer(0);
            std::this_thread::sleep_for(20ms);
        }
    } closer{s.log};
    check(s.log.SetMemoryLog(0, &axes, &options), "SetMemoryLog");
    check(s.log.StartMemoryLog(0), "StartMemoryLog");

    std::vector<MemoryLogDatas> frames;
    std::exception_ptr error;
    std::atomic<bool> finished{false};
    std::thread experiment([&] {
        try {
            std::this_thread::sleep_for(200ms);
            modes.at(mode).run(s);
            s.until_still();
        } catch (...) { error = std::current_exception(); }
        finished = true;
    });
    auto data = std::make_unique<MemoryLogData>();
    try {
        for (bool last = false; !last; std::this_thread::sleep_for(5ms)) {
            last = finished;
            do {
                check(s.log.GetMemoryLogData(0, data.get()), "GetMemoryLogData");
                if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                frames.insert(frames.end(), data->logData, data->logData + data->count);
            } while (data->count == constants::maxMemLogDataSize);
        }
    } catch (...) { if (!error) error = std::current_exception(); }
    experiment.join();
    if (error) std::rethrow_exception(error);

    const double cycle_ms = s.status().cycleTimeMilliseconds[0];
    auto temporary = output;
    temporary += ".partial";
    if (output.has_parent_path()) std::filesystem::create_directories(output.parent_path());
    std::ofstream csv(temporary);
    csv << "cycle,cycle_ms";
    for (int i = 0; i < axis_count; ++i)
        for (const char* name : {"command", "feedback", "velocity", "op_state"}) csv << ",axis" << i << '_' << name;
    csv << ",event\n" << std::setprecision(12);
    std::size_t written = 0;
    for (std::size_t n = 0; n < frames.size(); ++n) {
        const auto& f = frames[n];
        if (n && f.cycleCounter != frames[n - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in the memory log");
        csv << f.cycleCounter << ',' << cycle_ms;
        for (int i = 0; i < axis_count; ++i) {
            const auto& a = f.logAxisData[i];
            csv << ',' << a.commandPos << ',' << a.feedbackPos << ',' << a.commandVelocity << ',' << a.opState;
        }
        csv << ',';
        const auto [begin, end] = s.events.equal_range(f.cycleCounter);
        for (auto it = begin; it != end; ++it, ++written) csv << (it == begin ? "" : " / ") << it->second;
        csv << '\n';
    }
    csv.close();
    if (!csv || written != s.events.size()) throw std::runtime_error("Incomplete recording");
    std::filesystem::rename(temporary, output);
    std::cout << output.filename().string() << ": " << frames.size() << " cycles" << std::endl;
}

int main(int argc, char** argv) {
    if (argc < 4) {
        std::cerr << "Usage: observe <output directory> <run number> <mode>...\nModes:";
        for (const auto& [name, mode] : modes) std::cerr << ' ' << name;
        std::cerr << std::endl;
        return 2;
    }
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        Session session;
        std::thread spin([&] { rclcpp::spin(session.node); });
        try {
            for (int i = 3; i < argc; ++i) {
                if (!modes.count(argv[i])) throw std::runtime_error(std::string("Unknown mode ") + argv[i]);
                record(session, argv[i], std::filesystem::path(argv[1]) / (std::string(argv[i]) + '-' + argv[2] + ".csv"));
            }
        } catch (const std::exception& e) {
            std::cerr << e.what() << std::endl;
            code = 1;
        }
        rclcpp::shutdown();
        spin.join();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        code = 1;
    }
    return code;
}
