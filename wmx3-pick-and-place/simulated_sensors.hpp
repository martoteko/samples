// Plays the part of the sensors in Simulation: it reads the encoder and switches the signals.
// A real machine has wires instead, so this file is not part of the device program.
#pragma once
#include "device.hpp"

#include <SimuApi.h>

#include <atomic>
#include <exception>
#include <thread>

// Places on the machine in mm. The controller does not know them until homing has finished.
struct Place { double x, z; };

struct SwitchLayout {
    // The home switches are on from 0: X to the left, Z upward. The limit switches are farther out.
    double x_left_end = -10, x_right_end = 400;
    double z_upper_end = 5, z_lower_end = -95;
    bool z_home_works = true;
};

class SimulatedSensors {
public:
    // The axes stand at `start` when this object is created.
    SimulatedSensors(const std::string& sdk, Place start, SwitchLayout layout) : layout_(layout), start_{start.x, start.z} {
        // A connection of its own, like a separate program.
        device::check(api_.CreateDevice((sdk + "/").c_str(), wmx3Api::DeviceType::DeviceTypeNormal, 10000), "CreateDevice for the sensors");
        const auto status = read();
        for (int i : {device::X, device::Z}) origin_[i] = status.axesStatus[i].encoderFeedback;
        update(status);
        thread_ = std::thread([this] {
            try {
                while (running_) update(read());
            } catch (...) { error_ = std::current_exception(); }
        });
    }
    ~SimulatedSensors() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        api_.CloseDevice();
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        if (error_) std::rethrow_exception(error_);
    }
    // Encoder count to a place on the machine.
    double place(int axis, int encoder) const { return start_[axis] + (encoder - origin_[axis]) / device::counts_per_mm; }

private:
    wmx3Api::WMX3Api api_;
    wmx3Api::CoreMotion core_{&api_};
    wmx3Api::simuApi::Simu simu_{&api_};
    SwitchLayout layout_;
    double start_[2];
    int origin_[2] = {};
    int home_[2] = {-1, -1}, negative_[2] = {-1, -1}, positive_[2] = {-1, -1};
    std::atomic<bool> running_{true};
    std::exception_ptr error_;
    std::thread thread_;

    wmx3Api::CoreMotionStatus read() {
        wmx3Api::CoreMotionStatus status;
        device::check(core_.GetStatus(&status), "GetStatus for the sensors");
        return status;
    }
    void update(const wmx3Api::CoreMotionStatus& status) {
        const double x = place(device::X, status.axesStatus[device::X].encoderFeedback);
        const double z = place(device::Z, status.axesStatus[device::Z].encoderFeedback);
        set(device::X, x <= 0, x <= layout_.x_left_end, x >= layout_.x_right_end);
        set(device::Z, layout_.z_home_works && z >= 0, z <= layout_.z_lower_end, z >= layout_.z_upper_end);
    }
    void set(int axis, bool home, bool negative, bool positive) {
        change(home_[axis], home, [&](int on) { return simu_.SetHomeSwitch(axis, on); });
        change(negative_[axis], negative, [&](int on) { return simu_.SetLimitSwitchNegative(axis, on); });
        change(positive_[axis], positive, [&](int on) { return simu_.SetLimitSwitchPositive(axis, on); });
    }
    template <class Write>
    static void change(int& last, int now, Write write) {
        if (last == now) return;
        device::check(write(now), "Switch a simulated signal");
        last = now;
    }
};
