// A pretend distance sensor: a beam along the tool that measures the gap between the tip and a sphere.
// The sphere is not where sphere.py expects it. The arm is in Simulation, so the gap is calculated from the command positions.
//
// The sphere can have smooth bumps, as in bumps.py. With ahead_mm, the beam is that far in front of the tip, in the direction of travel.
//
// It publishes /seamless/gap (std_msgs/msg/Float64) in meters. Above 0, the tip is above the surface; below 0, it is inside the sphere.
//
// With ahead_mm, it publishes /seamless/surface (geometry_msgs/msg/Point) instead: the place where the beam meets the surface,
// in meters in the frame of the base, while the tool moves along the surface.
//
// Usage: ros2 run wmx_r2_observe distance_sensor --ros-args -p offset_mm:="[1.0, 0.0, 0.0]" -p rate:=1000 -p noise_mm:=0.0 -p delay_ms:=0
// offset_mm: how far the sphere is from its place in sphere.py. noise_mm: standard deviation. delay_ms: a value comes out this much later.
// Also -p bump_mm:=1.5 (height), -p wave_mm:=30.0 (between two bumps) and -p ahead_mm:=3.0. The defaults are 0, 30 and 0.
#include <WMX3Api.h>
#include <CoreMotionApi.h>

#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <random>
#include <geometry_msgs/msg/point.hpp>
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
    const double bump = node->declare_parameter("bump_mm", 0.0) / 1000, wave = node->declare_parameter("wave_mm", 30.0) / 1000;
    const double ahead = node->declare_parameter("ahead_mm", 0.0) / 1000;
    if (offset.size() != 3 || rate < 1 || rate > 1000 || noise < 0 || delay.count() < 0 || bump < 0 || wave <= 0 || ahead < 0) {
        std::cerr << "Parameter out of range" << std::endl;
        return 1;
    }
    // The same sphere and tool as in sphere.py [m].
    const Eigen::Vector3d center = Eigen::Vector3d(0.34, -0.05, 0.17) + Eigen::Vector3d(offset[0], offset[1], offset[2]) / 1000;
    constexpr double radius = 0.08, tool = 0.05;
    const auto publisher = node->create_publisher<std_msgs::msg::Float64>("seamless/gap", rclcpp::SensorDataQoS().keep_last(1));

    const auto points = node->create_publisher<geometry_msgs::msg::Point>("seamless/surface", rclcpp::SensorDataQoS().keep_last(10));
    // How far a point is outside the surface, in the direction from the center.
    const auto outside = [&](const Eigen::Vector3d& point) {
        const Eigen::Vector3d away = point - center, on = away.normalized() * radius;
        return away.norm() - radius - bump * std::sin(2 * M_PI * on.x() / wave) * std::sin(2 * M_PI * on.y() / wave);
    };

    WMX3Api api;
    if (const int code = api.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000); code != 0) {
        std::cerr << "CreateDevice: WMX3 error " << code << std::endl;
        return 1;
    }
    CoreMotion motion(&api);
    std::mt19937 random(1);
    std::normal_distribution<double> error(0.0, 1.0);
    struct Value {
        Clock::time_point time;
        double gap;
        Eigen::Vector3d point;
    };
    std::deque<Value> waiting;
    RCLCPP_INFO(node->get_logger(), "measuring");
    const auto period = std::chrono::nanoseconds(1000000000 / rate);
    for (auto next = Clock::now(); rclcpp::ok(); next = std::max(next + period, Clock::now())) {
        std::this_thread::sleep_until(next);
        CoreMotionStatus status;
        if (motion.GetStatus(&status) != 0) continue;
        std::array<double, 6> angles;
        for (int j = 0; j < 6; ++j) angles[j] = status.axesStatus[j].posCmd;
        const Flange f = flange(angles);
        const Eigen::Vector3d beam = f.orientation.col(2);
        Eigen::Vector3d from = f.position;
        if (ahead > 0) {
            Eigen::Matrix<double, 6, 1> speed;
            for (int j = 0; j < 6; ++j) speed[j] = status.axesStatus[j].velocityCmd;
            Eigen::Vector3d travel = f.jacobian.topRows<3>() * speed;
            travel += (f.jacobian.bottomRows<3>() * speed).cross(tool * beam);  // At the tip, not at the flange.
            travel -= travel.dot(beam) * beam;
            if (travel.norm() < 0.001) continue;
            from += ahead * travel.normalized();
        }
        const Eigen::Vector3d away = from - center;
        const double along = -away.dot(beam), rest = along * along - away.squaredNorm() + radius * radius;
        if (rest >= 0 && along > 0) {
            double distance = along - std::sqrt(rest);  // To the sphere without bumps.
            for (int i = 0; i < 20 && bump > 0; ++i) distance += outside(from + distance * beam);
            distance += noise / 1000 * error(random);
            waiting.push_back({Clock::now(), distance - tool, from + distance * beam});
        }
        while (!waiting.empty() && waiting.front().time + delay <= Clock::now()) {
            if (ahead > 0) {
                geometry_msgs::msg::Point message;
                message.x = waiting.front().point.x();
                message.y = waiting.front().point.y();
                message.z = waiting.front().point.z();
                points->publish(message);
            } else {
                std_msgs::msg::Float64 message;
                message.data = waiting.front().gap;
                publisher->publish(message);
            }
            waiting.pop_front();
        }
    }
    api.CloseDevice();
    rclcpp::shutdown();
}
