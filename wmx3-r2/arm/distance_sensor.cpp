// A pretend distance sensor: a beam along the tool that measures the gap between the tip and a sphere.
// The sphere is not where sphere.py expects it. The arm is in Simulation, so the gap is calculated from the command positions.
//
// It publishes /seamless/gap (std_msgs/msg/Float64) in meters. Above 0, the tip is above the surface; below 0, it is inside the sphere.
//
// Usage: ros2 run wmx_r2_observe distance_sensor --ros-args -p offset_mm:="[1.0, 0.0, 0.0]" -p rate:=1000 -p noise_mm:=0.0 -p delay_ms:=0
// offset_mm: how far the sphere is from its place in sphere.py. noise_mm: standard deviation. delay_ms: a value comes out this much later.
#include <WMX3Api.h>
#include <CoreMotionApi.h>

#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <thread>

#include "kinematics.hpp"

using namespace wmx3Api;
using Clock = std::chrono::steady_clock;

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("distance_sensor");
    const auto offset = node->declare_parameter("offset_mm", std::vector<double>{1.0, 0.0, 0.0});
    const int rate = node->declare_parameter("rate", 1000);
    const double noise = node->declare_parameter("noise_mm", 0.0);
    const auto delay = std::chrono::milliseconds(node->declare_parameter("delay_ms", 0));
    if (offset.size() != 3 || rate < 1 || rate > 1000 || noise < 0 || delay.count() < 0) {
        std::cerr << "Parameter out of range" << std::endl;
        return 1;
    }
    // The same sphere and tool as in sphere.py [m].
    const Eigen::Vector3d center = Eigen::Vector3d(0.34, -0.05, 0.17) + Eigen::Vector3d(offset[0], offset[1], offset[2]) / 1000;
    constexpr double radius = 0.08, tool = 0.05;
    const auto publisher = node->create_publisher<std_msgs::msg::Float64>("seamless/gap", rclcpp::SensorDataQoS().keep_last(1));

    WMX3Api api;
    if (const int code = api.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000); code != 0) {
        std::cerr << "CreateDevice: WMX3 error " << code << std::endl;
        return 1;
    }
    CoreMotion motion(&api);
    std::mt19937 random(1);
    std::normal_distribution<double> error(0.0, 1.0);
    std::deque<std::pair<Clock::time_point, double>> waiting;
    RCLCPP_INFO(node->get_logger(), "measuring");
    const auto period = std::chrono::nanoseconds(1000000000 / rate);
    for (auto next = Clock::now(); rclcpp::ok(); next = std::max(next + period, Clock::now())) {
        std::this_thread::sleep_until(next);
        CoreMotionStatus status;
        if (motion.GetStatus(&status) != 0) continue;
        std::array<double, 6> angles;
        for (int j = 0; j < 6; ++j) angles[j] = status.axesStatus[j].posCmd;
        const Flange f = flange(angles);
        const Eigen::Vector3d beam = f.orientation.col(2), away = f.position - center;
        const double along = -away.dot(beam), rest = along * along - away.squaredNorm() + radius * radius;
        if (rest >= 0 && along > 0) waiting.emplace_back(Clock::now(), along - std::sqrt(rest) - tool + noise / 1000 * error(random));
        while (!waiting.empty() && waiting.front().first + delay <= Clock::now()) {
            std_msgs::msg::Float64 message;
            message.data = waiting.front().second;
            publisher->publish(message);
            waiting.pop_front();
        }
    }
    api.CloseDevice();
    rclcpp::shutdown();
}
