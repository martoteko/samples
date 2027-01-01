// The pick-and-place device: axis numbers, settings, and motion.
// Nothing here knows about Simulation. The simulated sensors are in simulated_sensors.hpp.
#pragma once
#include <CoreMotionApi.h>
#include <IOApi.h>
#include <WMX3Api.h>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <thread>

namespace device {
using namespace wmx3Api;

constexpr int X = 0;  // Carries the nozzle to the right. 0 is at the left end.
constexpr int Z = 1;  // Raises the nozzle. 0 is at the top, so a low nozzle has a negative position.
constexpr double counts_per_mm = 1000;  // Encoder counts. One position unit is 1 mm.
constexpr unsigned homing_timeout_ms = 30000;

// Places in mm after homing. The nozzle touches the top of a part at part_top.
constexpr double pick_x = 100, place_x = 300;
constexpr double top = 0, part_top = -80;
constexpr double in_place = 0.05;  // The measured position must be this close to the target. Set it to what the real process needs.

// Bits of output byte 0 and input byte 0.
enum Output { Suction = 0, CallLamp = 1 };
enum Input { PartHeld = 0, ResetButton = 1 };

inline const char* name(int axis) { return axis == X ? "X" : "Z"; }

inline void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

// The suction sensor says that there is no part on the nozzle.
struct PartMissing : std::runtime_error { using std::runtime_error::runtime_error; };

class Device {
public:
    // How far an axis may back away from its limit switch while it looks for the home switch. 0 means no limit.
    double max_limit_reverse_mm = 20;

    // Overlap the moves of X and Z. A held part hangs 10 mm below the nozzle and the wall is 50 mm below the top,
    // so a part clears the wall when the nozzle is above -40.
    bool overlap = false;
    double clear_z = -40;
    double inside_x = 10;  // This close to the target, the part and the nozzle are between the walls of the tray.

    bool watch_part = true;         // Look at the suction sensor all the way, not only when picking.
    unsigned suction_timer_ms = 0;  // For comparison only: wait this long instead of looking at the sensor.

    Device(CoreMotion& core, IO& io) : core_(core), io_(io) {}

    void configure() {
        configure_axis(X, Config::HomeDirection::Negative, 100, 1000);
        configure_axis(Z, Config::HomeDirection::Positive, 50, 500);
    }

    void servo_on() {
        for (int axis : {X, Z}) check(core_.axisControl->SetServoOn(axis, true, 5000), "SetServoOn");
    }

    // Raise the nozzle first. X moves only after Z has found its home.
    void home() {
        home_axis(Z);
        home_axis(X);
    }

    // For comparison only: both axes start together, so the nozzle moves sideways while it is still low.
    void home_together() {
        const int both[] = {X, Z};
        AxisSelection axes(2, both);
        finish_homing(core_.home->StartHome(&axes), axes);
    }

    // Carry one part from the left tray to the right one. It starts and ends with the nozzle up, above the right tray.
    void cycle() {
        travel(pick_x);
        grip();
        travel(place_x);
        release();
        move(Z, top);
    }

    // Repeat a failed cycle from the start, each time after an operator has looked at the device and pressed reset.
    void cycle_until_placed() {
        for (;;) {
            try {
                return cycle();
            } catch (const PartMissing&) {
                make_safe();
                wait_for_reset();
            }
        }
    }

    // Nozzle up, sideways, and down.
    void travel(double x) {
        if (!overlap) {
            move(Z, top);
            move(X, x);
            move(Z, part_top);
            return;
        }
        const bool to_right = x > status(X).posCmd;
        start(Z, top);
        start(X, x, above(Z, clear_z));
        arrive(Z, top);
        start(Z, part_top, to_right ? above(X, x - inside_x) : below(X, x + inside_x));
        arrive(X, x);
        arrive(Z, part_top);
    }

    void grip() {
        write(Suction, true);
        if (suction_timer_ms) {
            std::this_thread::sleep_for(std::chrono::milliseconds(suction_timer_ms));
            return;
        }
        if (!wait_input(PartHeld, true, 500)) throw PartMissing("No part was picked up");
        holding_ = true;
    }

    void release() {
        holding_ = false;
        write(Suction, false);
        if (suction_timer_ms) {
            std::this_thread::sleep_for(std::chrono::milliseconds(suction_timer_ms));
            return;
        }
        if (!wait_input(PartHeld, false, 500)) throw std::runtime_error("The part does not come off");
    }

    // The same order as homing: stop, then nozzle up. X stays where it is until the operator has looked.
    void make_safe() {
        stop();
        holding_ = false;
        write(Suction, false);
        move(Z, top);
    }

    void wait_for_reset() {
        write(CallLamp, true);
        // A button that is stuck on must not restart the device, so look for off first and then on.
        while (!wait_input(ResetButton, false, 1000)) {}
        while (!wait_input(ResetButton, true, 1000)) {}
        write(CallLamp, false);
    }

    void move(int axis, double target) {
        start(axis, target);
        arrive(axis, target);
    }

    void start(int axis, double target) {
        auto command = position(axis, target);
        require(core_.motion->StartPos(&command), "StartPos");
    }
    // The engine starts the axis when the condition is true.
    void start(int axis, double target, TriggerEvents when) {
        auto command = position(axis, target);
        require(core_.motion->StartPos(&command, &when), "StartPos with a condition");
    }
    void start(int axis, double target, Trigger when) {
        auto command = position(axis, target);
        command.SetTrigger(when);
        require(core_.motion->StartPos(&command), "StartPos with a trigger");
    }

    // Conditions on the measured position of an axis.
    static TriggerEvents above(int axis, double place) {
        TriggerEvents when;
        when.numEvents = 1;
        when.event[0].inputFunction = TriggerEventInputFunction::GreaterPos;
        when.event[0].input.greaterPos = {unsigned(axis), place, false, false, true, false};
        when.event[0].outputFunction = TriggerEventOutputFunction::TriggerMotion;
        return when;
    }
    static TriggerEvents below(int axis, double place) {
        TriggerEvents when;
        when.numEvents = 1;
        when.event[0].inputFunction = TriggerEventInputFunction::LessPos;
        when.event[0].input.lessPos = {unsigned(axis), place, false, false, true, false};
        when.event[0].outputFunction = TriggerEventOutputFunction::TriggerMotion;
        return when;
    }

    // Wait until the axis stands at its target, by command and by measurement.
    // Stop both axes if the part is lost, the servo is off, or the axis stops elsewhere.
    void arrive(int axis, double target) {
        const auto begin = std::chrono::steady_clock::now();
        for (;;) {
            if (watch_part && holding_ && !read(PartHeld)) {
                stop();
                throw PartMissing("The part was lost on the way");
            }
            const auto now = status(axis);
            const auto waited = std::chrono::steady_clock::now() - begin;
            if (!now.servoOn || now.ampAlarm) fail(std::string(name(axis)) + " has its servo off or an alarm");
            if (now.opState == OperationState::Idle) {
                const bool commanded = std::abs(now.posCmd - target) < 0.001;
                if (commanded && std::abs(now.actualPos - target) < in_place) return;
                if (!commanded && waited > std::chrono::milliseconds(50)) fail(std::string(name(axis)) + " stopped before its target");
            }
            if (waited > std::chrono::seconds(10)) fail(std::string(name(axis)) + " does not arrive");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    // Stop both axes. This also cancels an axis that is still waiting for its condition.
    void stop() {
        const int both[] = {X, Z};
        AxisSelection axes(2, both);
        check(core_.motion->Stop(&axes), "Stop");
        check(core_.motion->Wait(&axes, 5000), "Wait for the stop");
    }

private:
    CoreMotion& core_;
    IO& io_;
    bool holding_ = false;

    static Motion::PosCommand position(int axis, double target) {
        return axis == X ? Motion::PosCommand(X, target, Profile::SetupTrapezoidal(500, 5000, 5000))
                         : Motion::PosCommand(Z, target, Profile::SetupTrapezoidal(300, 3000, 3000));
    }

    CoreMotionAxisStatus status(int axis) {
        CoreMotionStatus all;
        require(core_.GetStatus(&all), "GetStatus");
        return all.axesStatus[axis];
    }

    [[noreturn]] void fail(const std::string& reason) {
        try {
            stop();
        } catch (const std::exception& e) {  // An axis with its servo off refuses Stop. The other axis still stops.
            throw std::runtime_error(reason + " (" + e.what() + ")");
        }
        throw std::runtime_error(reason);
    }

    // Another axis may already be moving when an operation fails, so stop both axes before reporting the error.
    void require(int code, const std::string& operation) {
        if (code != 0) fail(operation + ": WMX3 error " + std::to_string(code));
    }

    void write(Output bit, bool on) { require(io_.SetOutBit(0, bit, on), "SetOutBit"); }

    bool read(Input bit) {
        unsigned char on = 0;
        require(io_.GetInBit(0, bit, &on), "GetInBit");
        return on;
    }

    bool wait_input(Input bit, bool on, int timeout_ms) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (read(bit) != on) {
            if (std::chrono::steady_clock::now() > deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return true;
    }

    void configure_axis(int axis, Config::HomeDirection::T to_home, double velocity, double acceleration) {
        check(core_.config->SetGearRatio(axis, counts_per_mm, 1), "SetGearRatio");

        Config::HomeParam home;
        check(core_.config->GetHomeParam(axis, &home), "GetHomeParam");
        home.homeType = Config::HomeType::HSHS;  // Find the switch fast, back off, and find it again slowly.
        home.homeDirection = to_home;
        home.homingVelocityFast = velocity;
        home.homingVelocityFastAcc = home.homingVelocityFastDec = acceleration;
        home.homingVelocitySlow = 5;
        home.homingVelocitySlowAcc = home.homingVelocitySlowDec = acceleration;
        home.homeShiftVelocity = 5;
        home.homeShiftAcc = home.homeShiftDec = acceleration;
        home.homeShiftDistance = 0;
        home.homingReverseDistance = 2;
        home.maxHSOnAtStartReverseDistance = 20;
        home.maxLSReverseDistance = max_limit_reverse_mm;
        check(core_.config->SetHomeParam(axis, &home), "SetHomeParam");

        Config::LimitParam limit;
        check(core_.config->GetLimitParam(axis, &limit), "GetLimitParam");
        limit.lsType = Config::LimitSwitchType::Dec;
        limit.lsDec = acceleration;
        check(core_.config->SetLimitParam(axis, &limit), "SetLimitParam");
    }

    void home_axis(int axis) {
        AxisSelection one(1, &axis);
        finish_homing(core_.home->StartHome(axis), one);
    }

    // Wait also returns 0 after homing has failed, so homeDone decides.
    void finish_homing(int started, AxisSelection& axes) {
        check(started, "StartHome");
        const int waited = core_.motion->Wait(&axes, homing_timeout_ms);
        if (waited != 0) {
            core_.motion->Stop(&axes);
            check(waited, "Wait for homing");
        }
        // Right after Wait, homeDone can still read 0. Look again for a moment before calling it a failure.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        for (int i = 0; i < axes.axisCount;) {
            CoreMotionStatus status;
            check(core_.GetStatus(&status), "GetStatus");
            const auto& axis = status.axesStatus[axes.axis[i]];
            if (axis.homeDone) {
                ++i;
            } else if (std::chrono::steady_clock::now() > deadline) {
                throw std::runtime_error(std::string(name(axes.axis[i])) + " is not homed, homeError " + std::to_string(int(axis.homeError)));
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }
};
}  // namespace device
