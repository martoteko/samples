// Draws the flower of flower.py (or the shapes of shapes.py) with the WMX3 API alone, to compare how the arm and the table are started and stopped.
// Usage: spline_start <CSV file of flower.py> <start> [stop]
//   start: one      one spline for the 8 axes
//          plain    a spline for the arm and one for the table, called one after the other
//          trigger  the same two splines, both waiting for one bit in the user memory (M)
//          three    "trigger" with a second arm on axes 8-13: 14 axes in three splines
//          pvt      one PVT command for the 8 axes
//          waiting  stops a spline that still waits for its trigger. This blocks the engine: restart the launch file.
//          release  lets the waiting spline start and stops it after 5 ms
//   stop, 5 seconds after the start: table (Stop of table_x), all (Stop of the 8 axes), timed (ExecTimedStop of 500 ms),
//          event (Stop of table_x, and an event that stops the arm when the table stops), pause (Pause of the 8 axes)
// "ros2 launch sync.launch.py kind:=table" must be running, on the Simulation platform.
#include <WMX3Api.h>
#include <AdvancedMotionApi.h>
#include <CoreMotionApi.h>
#include <EventApi.h>
#include <UserMemoryApi.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;

constexpr unsigned int start_byte = 10, start_bit = 0;

void check(int code, const std::string& operation) {
    if (code == 0) return;
    char text[256] = "";
    AdvancedMotion::ErrorToString(code, text, sizeof(text));
    throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code) + " " + text);
}

struct Group {
    int channel;
    std::vector<int> axes;
    int column;  // Of the first axis in the CSV file.
};

AxisSelection selection(const std::vector<int>& axes) {
    AxisSelection s;
    s.axisCount = static_cast<int>(axes.size());
    for (std::size_t i = 0; i < axes.size(); ++i) s.axis[i] = axes[i];
    return s;
}

void run(const std::string& path, const std::string& start, const std::string& stop) {
    std::vector<double> ms;
    std::vector<std::vector<double>> rows;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) {
        std::stringstream cells(line);
        std::vector<double> row;
        for (std::string cell; std::getline(cells, cell, ',');) row.push_back(std::stod(cell));
        ms.push_back(row.at(0));
        rows.emplace_back(row.begin() + 1, row.end());
    }
    const auto count = static_cast<unsigned int>(rows.size());
    if (count == 0) throw std::runtime_error("Cannot read " + path);

    WMX3Api api;
    check(api.CreateDevice(WMX3_SDK_PATH, DeviceType::DeviceTypeNormal, 5000), "CreateDevice");
    struct Device {
        WMX3Api& api;
        ~Device() { api.CloseDevice(); }
    } device{api};
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
            throw std::runtime_error("Only the simulation platform is supported");
    }
    CoreMotion core(&api);
    AdvancedMotion advanced(&api);
    EventControl events(&api);
    UserMemory memory(&api);

    std::vector<Group> groups{{1, {0, 1, 2, 3, 4, 5}, 0}, {2, {6, 7}, 6}};
    if (start == "one" || start == "pvt") groups = {{1, {0, 1, 2, 3, 4, 5, 6, 7}, 0}};
    if (start == "three") groups.push_back({3, {8, 9, 10, 11, 12, 13}, 0});
    if (start == "waiting" || start == "release") groups = {{2, {6, 7}, 6}};
    const bool triggered = start == "trigger" || start == "three" || start == "waiting" || start == "release";
    std::vector<int> all;
    for (const Group& g : groups) all.insert(all.end(), g.axes.begin(), g.axes.end());

    // To the first point, each axis for itself.
    CoreMotionStatus status;
    for (const Group& g : groups) {
        for (std::size_t i = 0; i < g.axes.size(); ++i) {
            const int axis = g.axes[i];
            check(core.axisControl->SetServoOn(axis, 1, 5000), "SetServoOn");
            check(core.GetStatus(&status), "GetStatus");
            if (std::abs(status.axesStatus[axis].posCmd - rows[0][g.column + i]) < 1e-9) continue;
            Motion::PosCommand home;
            home.axis = axis;
            home.target = rows[0][g.column + i];
            home.profile.type = ProfileType::Trapezoidal;
            home.profile.velocity = 1;
            home.profile.acc = home.profile.dec = 2;
            check(core.motion->StartPos(&home), "StartPos");
        }
    }
    AxisSelection everything = selection(all);
    check(core.motion->Wait(&everything), "Wait");
    std::cout << "ready" << std::endl;
    std::this_thread::sleep_for(3s);  // Time for the recorder.

    check(memory.SetMBit(start_byte, start_bit, 0), "SetMBit");
    TriggerEvents trigger;
    trigger.numEvents = 1;
    trigger.event[0].inputFunction = TriggerEventInputFunction::MBit;
    trigger.event[0].input.mBit = {start_byte, start_bit, false};
    trigger.event[0].outputFunction = TriggerEventOutputFunction::TriggerMotion;

    std::vector<std::vector<AdvMotion::SplinePoint>> points(groups.size(), std::vector<AdvMotion::SplinePoint>(count));
    std::vector<AdvMotion::PointTimeSplineCommand> splines(groups.size());
    auto pvt = std::make_unique<Motion::PVTIntplCommand>();
    if (start == "pvt") {
        pvt->axisCount = 8;
        for (int a = 0; a < 8; ++a) {
            pvt->axis[a] = a;
            pvt->pointCount[a] = count;
            for (unsigned int n = 0; n < count; ++n) {
                pvt->points[a][n].pos = rows[n][a];
                pvt->points[a][n].velocity = rows[n][8 + a];
                pvt->points[a][n].timeMilliseconds = ms[n];
            }
        }
    } else {
        for (std::size_t k = 0; k < groups.size(); ++k) {
            const Group& g = groups[k];
            splines[k].dimensionCount = static_cast<unsigned int>(g.axes.size());
            for (std::size_t i = 0; i < g.axes.size(); ++i) {
                splines[k].axis[i] = g.axes[i];
                for (unsigned int n = 0; n < count; ++n) points[k][n].pos[i] = rows[n][g.column + i];
            }
            check(advanced.advMotion->CreateSplineBuffer(g.channel, count), "CreateSplineBuffer");
        }
    }

    int event = -1;
    if (stop == "event") {
        CoreMotionEventInput input;
        input.inputFunction = CoreMotionEventInput::OpState;
        input.input.opState = {6, OperationState::Stop, false};
        CoreMotionEventOutput output;
        output.outputFunction = CoreMotionEventOutput::StopMultipleAxis;
        output.output.stopMultipleAxis.axisCount = 6;
        for (int a = 0; a < 6; ++a) output.output.stopMultipleAxis.axis[a] = a;
        EventOption once;
        once.singleShot = true;
        once.disableAfterActivate = false;
        once.enable = true;
        check(events.SetEvent(&event, &input, &output, &once), "SetEvent");
    }

    if (start == "pvt") {
        check(core.motion->StartPVT(pvt.get()), "StartPVT");
    } else {
        for (std::size_t k = 0; k < groups.size(); ++k)
            check(advanced.advMotion->StartCSplinePos(groups[k].channel, &splines[k], count, points[k].data(), ms.data(), triggered ? &trigger : nullptr), "StartCSplinePos");
    }
    if (triggered) std::this_thread::sleep_for(100ms);  // All splines wait now.
    if (start == "waiting") std::cout << "Stop returned " << core.motion->Stop(&everything) << std::endl;
    if (triggered) check(memory.SetMBit(start_byte, start_bit, 1), "SetMBit");
    if (start == "release") {
        std::this_thread::sleep_for(5ms);
        check(core.motion->Stop(&everything), "Stop");
    }

    if (!stop.empty()) {
        std::this_thread::sleep_for(5s);
        AxisSelection eight = selection({0, 1, 2, 3, 4, 5, 6, 7});
        if (stop == "table" || stop == "event") check(core.motion->Stop(6), "Stop");
        else if (stop == "all") check(core.motion->Stop(&eight), "Stop");
        else if (stop == "timed") check(core.motion->ExecTimedStop(&eight, 500), "ExecTimedStop");
        else if (stop == "pause") {  // The splines go on, but Wait() returns only after Resume().
            check(core.motion->Pause(&eight), "Pause");
            std::this_thread::sleep_for(2s);
            check(core.motion->Resume(&eight), "Resume");
        }
    }
    check(core.motion->Wait(&everything), "Wait");
    check(memory.SetMBit(start_byte, start_bit, 0), "SetMBit");
    if (event >= 0) events.RemoveEvent(event);
    if (start != "pvt")
        for (const Group& g : groups) check(advanced.advMotion->FreeSplineBuffer(g.channel), "FreeSplineBuffer");
    std::cout << "done" << std::endl;
}

int main(int argc, char** argv) {
    const std::string starts = " one plain trigger three pvt waiting release ", stops = " table all timed event pause ";
    if (argc < 3 || argc > 4 || starts.find(" " + std::string(argv[2]) + " ") == std::string::npos ||
        (argc == 4 && stops.find(" " + std::string(argv[3]) + " ") == std::string::npos)) {
        std::cerr << "Usage: spline_start <CSV file>" << " <" << starts << "> [" << stops << "]" << std::endl;
        return 2;
    }
    try {
        run(argv[1], argv[2], argc == 4 ? argv[3] : "");
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
