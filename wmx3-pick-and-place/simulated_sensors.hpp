// Plays the part of everything around the device in Simulation: switches, suction, the part, and the operator.
// It reads the encoders and outputs, and switches the inputs. A real machine has wires instead, so this file is not part of the device program.
#pragma once
#include "device.hpp"

#include <SimuApi.h>

#include <atomic>
#include <cmath>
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

constexpr double nowhere = 1e9;

// What happens around the device. The times are settings of this model, not measurements of a real nozzle.
struct Surroundings {
    double part_x = device::pick_x;  // The part lies here at the start, or nowhere.
    int suction_ms = 80;             // From contact with suction on until the part is held
    int release_ms = 40;             // From suction off until the part comes off
    double lose_part_x = nowhere;    // The part drops when X passes this place to the right.
    double stop_z_at = nowhere;      // Another program stops only Z when it has risen to this height.
    int operator_ms = 800;           // From the call lamp until the operator has put a part in the left tray and presses reset
};

// Follows the part from the sensor signal and the place of the nozzle.
struct Part {
    double x, z;
    bool held = false, reset = false;

    explicit Part(double start_x) : x(start_x), z(device::part_top) {}
    bool exists() const { return x != nowhere; }
    void follow(bool now_held, bool now_reset, Place nozzle) {
        if (now_held) {
            x = nozzle.x;
            z = nozzle.z;
        } else if (held) {  // It falls at once. Simulation of the fall is not needed here.
            const bool in_tray = std::abs(x - device::pick_x) < 35 || std::abs(x - device::place_x) < 35;
            z = in_tray ? device::part_top : device::part_top - 10;
        }
        if (now_reset && !reset) {
            x = device::pick_x;
            z = device::part_top;
        }
        held = now_held;
        reset = now_reset;
    }
};

class SimulatedSensors {
public:
    // The axes stand at `start` when this object is created.
    SimulatedSensors(const std::string& sdk, Place start, SwitchLayout layout, Surroundings around)
        : layout_(layout), around_(around), part_(around.part_x), start_{start.x, start.z} {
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
    wmx3Api::IO io_{&api_};
    wmx3Api::simuApi::Simu simu_{&api_};
    SwitchLayout layout_;
    Surroundings around_;
    Part part_;
    long long suction_since_ = -1, release_since_ = -1, lamp_since_ = -1;
    int held_ = -1, reset_ = -1;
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
        react({x, z}, status.cycleCounter[0]);
    }
    // Suction, the operator, and the other program. One cycle is 1 ms.
    void react(Place nozzle, long long cycle) {
        const bool suction = output(device::Suction);
        const bool touching = std::abs(nozzle.x - part_.x) < 15 && std::abs(nozzle.z - part_.z) < 0.5;
        const auto lasts = [cycle](long long& since, bool now) {
            if (!now) since = -1;
            else if (since < 0) since = cycle;
            return now ? cycle - since : -1;
        };
        const long long sucking = lasts(suction_since_, suction && touching), letting_go = lasts(release_since_, !suction), calling = lasts(lamp_since_, output(device::CallLamp));
        bool held = part_.held ? letting_go < around_.release_ms : sucking >= around_.suction_ms;
        if (held && nozzle.x >= around_.lose_part_x) {
            held = false;
            around_.lose_part_x = nowhere;  // Only once
        }
        const bool reset = calling >= around_.operator_ms;
        change(held_, held, [&](int on) { return simu_.SetInBit(0, device::PartHeld, on); });
        change(reset_, reset, [&](int on) { return simu_.SetInBit(0, device::ResetButton, on); });
        part_.follow(held, reset, nozzle);
        if (held && nozzle.z >= around_.stop_z_at) {
            around_.stop_z_at = nowhere;
            device::check(core_.motion->Stop(device::Z), "Stop Z from another program");
        }
    }
    bool output(device::Output bit) {
        unsigned char on = 0;
        device::check(io_.GetOutBit(0, bit, &on), "GetOutBit");
        return on;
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
