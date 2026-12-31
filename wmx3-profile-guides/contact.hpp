// A simple motor and drive on simulated axis 0, with a workpiece in its way.
// The Simulation platform copies the commands of axis 0 to output bytes 200-210 and takes its feedback from input bytes
// 200-211. This needs wmx3-motion-catalog/motor_model/simu_network.def in place of the file in platform/simu.
#pragma once
#include <CoreMotionApi.h>
#include <IOApi.h>
#include <SimuApi.h>
#include <WMX3Api.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>
#ifndef _WIN32
#include <pthread.h>
#endif

class Contact {
public:
    static constexpr double pulses = 1000;           // Encoder pulses per mm
    static constexpr double response = 60;           // Position loop of the drive, 1/s
    static constexpr double friction = 1;            // Deceleration per velocity, 1/s
    static constexpr double accel_per_percent = 200; // mm/s^2 for 1 % of torque
    static constexpr double max_percent = 100;       // Torque limit of the drive in position and velocity mode
    static constexpr double stiffness = 40000;       // Deceleration for each mm pressed into the workpiece, 1/s^2: 200 % of torque per mm
    static constexpr double damping = 200;           // Deceleration per velocity while touching, 1/s

    Contact(wmx3Api::WMX3Api& api, wmx3Api::CoreMotion& core) : core_(core), io_(&api), simu_(&api) {
        thread_ = std::thread([this] { run(); });
#ifndef _WIN32
        sched_param priority{};
        priority.sched_priority = 10;  // Ahead of the threads that only wait or read the log
        pthread_setschedparam(thread_.native_handle(), SCHED_FIFO, &priority);
#endif
    }
    ~Contact() { running_ = false; thread_.join(); }
    std::atomic<double> surface{1e9};  // Position of the workpiece
    // Longest gap between two updates in cycles since the last call. The model has to answer in every cycle.
    long long gap() { return longest_.exchange(0); }

private:
    wmx3Api::CoreMotion& core_;
    wmx3Api::IO io_;
    wmx3Api::simuApi::Simu simu_;
    std::atomic<bool> running_{true};
    std::atomic<long long> longest_{0};
    std::thread thread_;

    void run() {
        using wmx3Api::AxisCommandMode;
        double position = 0, velocity = 0;
        long long last = 0;
        auto next_mode = AxisCommandMode::Position;
        static wmx3Api::CoreMotionStatus status;
        while (running_) {
            core_.GetStatus(&status);
            const long long cycle = status.cycleCounter[0];
            if (cycle == last) { std::this_thread::sleep_for(std::chrono::microseconds(50)); continue; }
            const long long steps = last ? cycle - last : 1;
            if (steps > longest_) longest_ = steps;
            last = cycle;
            unsigned char out[11];
            io_.GetOutBytes(200, sizeof out, out);
            int command_position, command_velocity;
            short command_torque;
            std::memcpy(&command_position, out, 4);
            std::memcpy(&command_velocity, out + 4, 4);
            std::memcpy(&command_torque, out + 8, 2);
            // The status shows a new command mode one cycle before the output bytes show its first command.
            const auto mode = next_mode;
            next_mode = status.axesStatus[0].axisCommandMode;
            const auto limited = [](double x) { return std::clamp(x, -max_percent, max_percent); };
            double percent = 0;
            for (long long i = 0; i < steps; ++i) {
                if (!(out[10] & 1)) percent = 0;
                else if (mode == AxisCommandMode::Torque) percent = command_torque / 10.0;
                else if (mode == AxisCommandMode::Velocity) percent = limited(command_velocity / pulses - velocity);
                else percent = limited((command_position / pulses - position) * response - velocity);
                const double depth = position - surface;
                double acceleration = percent * accel_per_percent - friction * velocity;
                if (depth > 0) acceleration -= std::max(0.0, stiffness * depth + damping * velocity);  // The workpiece only pushes.
                velocity += acceleration * 0.001;
                position += velocity * 0.001;
            }
            const int raw[3] = {int(std::lround(position * pulses)), int(std::lround(velocity * pulses)), int(std::lround(percent * 10))};
            unsigned char in[sizeof raw];
            std::memcpy(in, raw, sizeof raw);
            simu_.SetInBytes(200, sizeof in, in);
        }
    }
};
