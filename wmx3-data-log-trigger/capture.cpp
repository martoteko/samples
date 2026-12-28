#include <CoreMotionApi.h>
#include <LogApi.h>
#include <EventApi.h>

#include <chrono>
#include <filesystem>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;

namespace {
constexpr auto timeout_ms = 5000;

void check(int result, const char* operation) {
    if (result != ErrorCode::None) {
        throw std::runtime_error(std::string(operation) + ": " + std::to_string(result));
    }
}

struct Device {
    WMX3Api& api;
    bool communicating = false;
    ~Device() {
        if (communicating) api.StopCommunication(timeout_ms);
        api.CloseDevice();
    }
};

struct MemoryLog {
    Log& log;
    unsigned channel;
    bool recording = false;
    ~MemoryLog() {
        if (recording) log.StopMemoryLog(channel);
        log.CloseMemoryLogBuffer(channel);
    }
};

void require_simulation(WMX3Api& api, CoreMotion& core) {
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    int platforms = 0;
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type != ModuleType::Platform) continue;
        if (modules.modules[i].id != ModuleId::SimuPlatform) {
            throw std::runtime_error("Only Simulation is supported");
        }
        ++platforms;
    }
    if (platforms != 1) throw std::runtime_error("Expected one Simulation platform");
    CoreMotionStatus status;
    check(core.GetStatus(&status), "GetStatus");
    if (status.engineState == EngineState::Communicating) {
        throw std::runtime_error("Found an existing communication session");
    }
}

InterruptData interrupt(WMX3Api& api) {
    EngineStatus status;
    check(api.GetEngineStatus(&status), "GetEngineStatus");
    if (status.numOfInterrupts < 1) throw std::runtime_error("No cyclic interrupt");
    return status.interrupts[0];
}

void wait_until(WMX3Api& api, long long target) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (interrupt(api).cycleCounter < target) {
        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("Timed out waiting for engine cycles");
        }
        std::this_thread::sleep_for(1ms);
    }
}

constexpr unsigned file_channel = 0;
constexpr unsigned memory_channel = 1;
constexpr double trigger_position = 10;
constexpr unsigned window_ms = 80;

struct FileLog {
    Log& log;
    bool active = false;
    ~FileLog() {
        if (active) log.StopLog(file_channel);
    }
};

struct Trigger {
    EventControl& events;
    int id = -1;
    ~Trigger() {
        if (id >= 0) events.RemoveEvent(id);
    }
};

struct Servo {
    CoreMotion& core;
    ~Servo() {
        core.axisControl->SetServoOn(0, false, timeout_ms);
    }
};

DetailLogStatus file_status(Log& log) {
    DetailLogStatus status;
    check(log.GetDetailLogStatus(file_channel, &status), "GetDetailLogStatus");
    return status;
}

void wait_for_file(Log& log, DetailLogState::T expected) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    for (;;) {
        const auto state = file_status(log).state;
        if (state == expected) return;
        if (state == DetailLogState::WriteFail || state == DetailLogState::BufferOverflow) {
            throw std::runtime_error("Data log could not write the complete file");
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("Data log did not reach state " + std::to_string(expected) + " (current " + std::to_string(state) + ")");
        }
        std::this_thread::sleep_for(1ms);
    }
}

void save_reference(Log& log, const std::filesystem::path& path) {
    std::ofstream file(path);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file << "cycle,command_position\n" << std::fixed << std::setprecision(9);
    CoreMotionLogOutput output;
    long long previous = 0;
    for (;;) {
        check(log.GetMemoryLogData(memory_channel, &output), "GetMemoryLogData");
        if (output.overflowFlag) throw std::runtime_error("Memory log overflow");
        if (output.count == 0) break;
        for (unsigned i = 0; i < output.count; ++i) {
            const auto cycle = output.cycleCounter[i];
            if (previous && cycle != previous + 1) throw std::runtime_error("Memory log cycle gap");
            file << cycle << ',' << output.axisData[i][0].commandPos << '\n';
            previous = cycle;
        }
    }
    if (previous == 0) throw std::runtime_error("No memory log samples");
    file.close();
}

void capture(WMX3Api& api, CoreMotion& core, Log& log, EventControl& events,
             const std::filesystem::path& folder) {
    const auto tick = interrupt(api);
    if (tick.cycleTimeMicroseconds != 1000) throw std::runtime_error("This example expects a 1 ms cycle");
    CoreMotionStatus axis_status;
    check(core.GetStatus(&axis_status), "GetStatus");
    if (axis_status.axesStatus[0].posCmd != 0) throw std::runtime_error("Start a fresh Simulation at position 0");
    check(core.axisControl->SetServoOn(0, true, timeout_ms), "SetServoOn");
    Servo servo{core};

    CoreMotionEventInput condition;
    condition.inputFunction = CoreMotionEventInput::GreaterPos;
    condition.input.greaterPos = {0, trigger_position, false, false, false, false};
    EventApiEventOutput output;
    output.outputFunction = EventApiEventOutput::None;
    EventOption event_options;
    event_options.enable = true;
    event_options.singleShot = false;
    event_options.disableAfterActivate = false;
    Trigger event{events};
    check(events.SetEvent(&event.id, &condition, &output, &event_options), "SetEvent");

    CoreMotionLogInput input;
    input.axisSelection.axisCount = 1;
    input.axisSelection.axis[0] = 0;
    input.axisOptions.commandPos = true;
    check(log.SetLog(file_channel, &input), "SetLog");
    LogChannelOptions options;
    options.samplingTimeMilliseconds = window_ms;
    options.samplingPeriodInCycles = 1;
    options.stopLoggingOnBufferOverflow = true;
    options.triggerOnCondition = false;
    options.triggerOnEvent = true;
    options.triggerEventID = static_cast<unsigned>(event.id);
    options.cycleCounterOnly = true;
    check(log.SetLogOption(file_channel, &options), "SetLogOption");
    LogFilePathA path;
    const auto directory = std::filesystem::absolute(folder).string();
    if (directory.size() >= sizeof(path.dirPath)) throw std::runtime_error("Log directory is too long");
    std::snprintf(path.dirPath, sizeof(path.dirPath), "%s", directory.c_str());
    std::snprintf(path.fileName, sizeof(path.fileName), "%s", "triggered.txt");
    check(log.SetLogFilePath(file_channel, &path), "SetLogFilePath");

    check(log.OpenMemoryLogBuffer(memory_channel), "OpenMemoryLogBuffer");
    MemoryLog reference{log, memory_channel};
    check(log.SetMemoryLog(memory_channel, &input), "SetMemoryLog");
    check(log.StartMemoryLog(memory_channel), "StartMemoryLog");
    reference.recording = true;
    FileLog file{log};
    check(log.StartLog(file_channel), "StartLog");
    file.active = true;
    wait_for_file(log, DetailLogState::WaitingForTrigger);

    wait_until(api, interrupt(api).cycleCounter + window_ms);
    Motion::PosCommand move(0, 30, Profile::SetupTrapezoidal(100, 1000, 1000));
    check(core.motion->StartPos(&move), "StartPos");
    wait_for_file(log, DetailLogState::Finished);
    file.active = false;

    check(log.StopMemoryLog(memory_channel), "StopMemoryLog");
    reference.recording = false;
    save_reference(log, folder / "reference.csv");
    check(core.motion->Wait(0, timeout_ms), "Wait");
    std::cout << "Finished with " << file_status(log).samplesWritten << " file samples\n";
}
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: capture <WMX3 directory> <new output directory>\n";
        return 2;
    }
    try {
        WMX3Api api;
        const auto sdk = std::filesystem::absolute(argv[1]).string() + '/';
        check(api.CreateDevice(sdk.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice");
        Device device{api};
        CoreMotion core(&api);
        Log log(&api);
        EventControl events(&api);
        require_simulation(api, core);
        if (!std::filesystem::create_directory(argv[2])) throw std::runtime_error("Use a new output directory");
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        device.communicating = true;
        capture(api, core, log, events, argv[2]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
