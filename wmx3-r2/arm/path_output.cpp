// Adds outputs that follow a trajectory to WMX R2. It switches output 1.0 at given times of the next trajectory,
// with events in the WMX3 engine, so no ROS 2 program has to be on time.
//
// The action /path_output/follow_joint_trajectory has the same type as the action of the arm. The goal has one joint,
// "output", and each point says when to switch (time_from_start) and to what (positions: 0 or 1). The last one must be 0.
// Send this goal while the arm stands still, wait until it is accepted, and then send the trajectory of the arm.
// The output also turns off when the arm stops on the way, for example after a cancel.
//
// Usage: ros2 run wmx_r2_observe path_output
// The WMX R2 launch file must already be running, on the Simulation platform.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <EventApi.h>
#include <IOApi.h>

#include <atomic>
#include <chrono>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Follow = control_msgs::action::FollowJointTrajectory;
using Handle = rclcpp_action::ServerGoalHandle<Follow>;

constexpr int axis = 0;  // The first joint of the arm. All joints of a trajectory start in the same cycle.
constexpr int byte_address = 1, bit_address = 0;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

class PathOutput : public rclcpp::Node {
public:
    PathOutput() : Node("path_output") {
        check(api_.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000), "CreateDevice");
        try {
            ModulesInfoA modules;
            check(api_.GetModulesInfo(&modules), "GetModulesInfo");
            for (int i = 0; i < modules.numOfModule; ++i)
                if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
                    throw std::runtime_error("Only the simulation platform is supported");
            CoreMotionEventInput idle;
            idle.inputFunction = CoreMotionEventInput::OpState;
            idle.input.opState = {axis, OperationState::Idle, false};
            off_when_idle_ = reserve(idle, false, false);
        } catch (...) {
            api_.CloseDevice();
            throw;
        }
        server_ = rclcpp_action::create_server<Follow>(
            this, "path_output/follow_joint_trajectory",
            [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Follow::Goal> goal) { return accept(*goal); },
            [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](std::shared_ptr<Handle> handle) {
                if (worker_.joinable()) worker_.join();
                worker_ = std::thread([this, handle] { wait(handle); });
            });
        RCLCPP_INFO(get_logger(), "ready");
    }

    ~PathOutput() override {
        closing_ = true;
        if (worker_.joinable()) worker_.join();
        clear();
        events_.RemoveEvent(off_when_idle_);
        io_.SetOutBit(byte_address, bit_address, 0);
        api_.CloseDevice();
    }

private:
    int reserve(CoreMotionEventInput& input, bool on, bool once) {
        IOEventOutput output;
        output.outputFunction = IOEventOutput::SetIOOutBit;
        output.output.setIOOutBit = {byte_address, bit_address, !on, false};
        EventOption option;
        option.enable = true;
        option.singleShot = once;  // The engine removes the event after it has fired.
        int id = -1;
        check(events_.SetEvent(&id, &input, &output, &option), "SetEvent");
        return id;
    }

    bool moving() {
        CoreMotionStatus status;
        check(motion_.GetStatus(&status), "GetStatus");
        return status.axesStatus[axis].opState != OperationState::Idle;
    }

    // Reserve every switch before the goal is accepted, so the client knows that the arm may start.
    rclcpp_action::GoalResponse accept(const Follow::Goal& goal) {
        const auto& points = goal.trajectory.points;
        try {
            if (busy_ || points.empty() || points.size() > 200) throw std::runtime_error("Busy, or not 1 to 200 points");
            if (moving()) throw std::runtime_error("The arm is moving");
            double last = 0;
            for (const auto& point : points) {
                const double ms = rclcpp::Duration(point.time_from_start).seconds() * 1000;
                if (point.positions.size() != 1 || ms <= last) throw std::runtime_error("Times must rise from above 0, with one position each");
                last = ms;
            }
            // When the arm is stopped on the way, all the remaining events fire at once, in the order of their IDs.
            // The last one decides, so it has to be off.
            if (points.back().positions[0] > 0.5) throw std::runtime_error("The last switch must be off");
            for (const auto& point : points) {
                CoreMotionEventInput time;
                time.inputFunction = CoreMotionEventInput::CompletedTime;
                time.input.completedTime.axis = axis;
                time.input.completedTime.invert = false;
                time.input.completedTime.timeMilliseconds = rclcpp::Duration(point.time_from_start).seconds() * 1000;
                time.input.completedTime.disableIdleAxisTrigger = true;
                ids_.push_back(reserve(time, point.positions[0] > 0.5, true));
                if (ids_.size() > 1 && ids_.back() < ids_[ids_.size() - 2]) throw std::runtime_error("The event IDs do not rise");
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "%s", e.what());
            if (!busy_) clear();
            return rclcpp_action::GoalResponse::REJECT;
        }
        busy_ = true;
        RCLCPP_INFO(get_logger(), "%zu switches reserved", points.size());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    // Until the arm has moved and stopped, or the goal is canceled.
    void wait(const std::shared_ptr<Handle>& handle) {
        auto result = std::make_shared<Follow::Result>();
        bool moved = false;
        while (!closing_ && !handle->is_canceling()) {
            const bool now = moving();
            if (moved && !now) break;
            moved = moved || now;
            std::this_thread::sleep_for(10ms);
        }
        const std::size_t left = clear();
        busy_ = false;
        if (handle->is_canceling()) {
            handle->canceled(result);
        } else if (closing_ || left > 0) {
            result->error_code = Follow::Result::PATH_TOLERANCE_VIOLATED;
            result->error_string = std::to_string(left) + " switches were not reached";
            handle->abort(result);
        } else {
            handle->succeed(result);
        }
        RCLCPP_INFO(get_logger(), "finished, %zu switches not reached", left);
    }

    // Remove the events that have not fired, and return their number.
    std::size_t clear() {
        AllEventID all;
        std::size_t left = 0;
        if (events_.GetAllEventID(&all) == 0)
            for (int id : ids_)
                for (int i = 0; i < all.count; ++i)
                    if (all.id[i] == id && events_.RemoveEvent(id) == 0) ++left;
        ids_.clear();
        return left;
    }

    WMX3Api api_;
    CoreMotion motion_{&api_};
    EventControl events_{&api_};
    IO io_{&api_};
    int off_when_idle_ = -1;
    std::vector<int> ids_;
    std::atomic<bool> busy_{false}, closing_{false};
    std::thread worker_;
    rclcpp_action::Server<Follow>::SharedPtr server_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<PathOutput>());
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
