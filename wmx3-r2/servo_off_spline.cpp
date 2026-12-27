// What does a spline do after the servos were switched off in the middle of another spline?
// Usage: servo_off_spline <number of axes> each | all | stop-first
//   each: SetServoOn(axis, 0) one axis at a time.  all: one call for all axes.  stop-first: Stop, Wait, then each.
// Simulation only. This program needs the WMX3 API but not ROS.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <AdvancedMotionApi.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;

constexpr double target = 1000;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void run(int count, const std::string& how) {
    WMX3Api api;
    check(api.CreateDevice("/opt/wmx3/", DeviceType::DeviceTypeNormal, 10000), "CreateDevice");
    CoreMotion core(&api);
    AdvancedMotion advanced(&api);
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
            throw std::runtime_error("Only the simulation platform is supported");
    }
    check(api.StartCommunication(5000), "StartCommunication");

    AxisSelection axes;
    axes.axisCount = count;
    for (int i = 0; i < count; ++i) axes.axis[i] = i;
    const auto servo_each = [&](int on) {
        for (int i = 0; i < count; ++i) check(core.axisControl->SetServoOn(i, on, 5000), "SetServoOn");
    };
    const auto position = [&] {
        CoreMotionStatus status;
        check(core.GetStatus(&status), "GetStatus");
        return status.axesStatus[0].posCmd;
    };
    // Axis 0 moves from 0 to the target in two seconds. The other axes stay at 0.
    const auto start_spline = [&] {
        AdvMotion::PointTimeSplineCommand command;
        AdvMotion::SplinePoint points[21];
        double times[21];
        command.dimensionCount = count;
        for (int i = 0; i < count; ++i) command.axis[i] = i;
        for (int k = 0; k <= 20; ++k) {
            const double t = k / 20.0;
            times[k] = k * 100;
            for (int i = 0; i < count; ++i) points[k].pos[i] = 0;
            points[k].pos[0] = target * t * t * t * (10 - 15 * t + 6 * t * t);
        }
        check(advanced.advMotion->StartCSplinePos(0, &command, 21, points, times), "StartCSplinePos");
    };

    servo_each(1);
    check(advanced.advMotion->CreateSplineBuffer(0, 1000), "CreateSplineBuffer");
    start_spline();
    while (position() < target / 2) std::this_thread::sleep_for(1ms);

    if (how == "stop-first") {
        check(core.motion->Stop(&axes), "Stop");
        check(core.motion->Wait(&axes), "Wait");
    }
    if (how == "all") check(core.axisControl->SetServoOn(&axes, 0, 5000), "SetServoOn");
    else servo_each(0);
    std::this_thread::sleep_for(500ms);
    if (how == "all") check(core.axisControl->SetServoOn(&axes, 1, 5000), "SetServoOn");
    else servo_each(1);

    for (int i = 0; i < count; ++i) {
        Motion::PosCommand home(i, 0, Profile::SetupTrapezoidal(2000, 20000, 20000));
        check(core.motion->StartPos(&home), "StartPos");
    }
    check(core.motion->Wait(&axes), "Wait");

    start_spline();
    bool nan = false;
    for (int k = 0; k < 250; ++k, std::this_thread::sleep_for(10ms)) nan = nan || std::isnan(position());
    std::cout << count << " axes, " << how << ": the next spline "
              << (nan ? "commanded NaN" : "ended at " + std::to_string(position())) << std::endl;
    api.StopCommunication(5000);
    api.CloseDevice();
}

int main(int argc, char** argv) {
    const std::string how = argc == 3 ? argv[2] : "";
    const int count = argc == 3 ? std::atoi(argv[1]) : 0;
    if (count < 1 || count > 6 || (how != "each" && how != "all" && how != "stop-first")) {
        std::cerr << "Usage: servo_off_spline <1 to 6> each | all | stop-first" << std::endl;
        return 2;
    }
    try {
        run(count, how);
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
