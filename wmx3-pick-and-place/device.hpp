// The pick-and-place device: axis numbers, settings, and motion.
// Nothing here knows about Simulation. The simulated sensors are in simulated_sensors.hpp.
#pragma once
#include <CoreMotionApi.h>
#include <WMX3Api.h>

#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

namespace device {
using namespace wmx3Api;

constexpr int X = 0;  // Carries the nozzle to the right. 0 is at the left end.
constexpr int Z = 1;  // Raises the nozzle. 0 is at the top, so a low nozzle has a negative position.
constexpr double counts_per_mm = 1000;  // Encoder counts. One position unit is 1 mm.
constexpr unsigned homing_timeout_ms = 30000;

inline const char* name(int axis) { return axis == X ? "X" : "Z"; }

inline void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

class Device {
public:
    // How far an axis may back away from its limit switch while it looks for the home switch. 0 means no limit.
    double max_limit_reverse_mm = 20;

    explicit Device(CoreMotion& core) : core_(core) {}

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

private:
    CoreMotion& core_;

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
