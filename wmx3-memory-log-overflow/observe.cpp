#include <CoreMotionApi.h>
#include <LogApi.h>

#include <chrono>
#include <filesystem>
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

long long drain(Log& log, unsigned channel, long long previous, unsigned& total) {
    CoreMotionLogOutput output;
    for (;;) {
        check(log.GetMemoryLogData(channel, &output), "GetMemoryLogData");
        if (output.count == 0) return previous;
        const auto first = output.cycleCounter[0];
        const auto last = output.cycleCounter[output.count - 1];
        for (unsigned i = 1; i < output.count; ++i) {
            if (output.cycleCounter[i] != output.cycleCounter[i - 1] + 1) {
                throw std::runtime_error("Missing cycle within a batch");
            }
        }
        std::cout << "batch," << output.count << ',' << first << ',' << last << ','
                  << (previous == 0 ? 0 : first - previous - 1) << ',' << output.overflowFlag << '\n';
        total += output.count;
        previous = last;
    }
}

void observe(WMX3Api& api, Log& log, unsigned channel, const char* mode, int span, bool periodic) {
    check(log.OpenMemoryLogBuffer(channel), "OpenMemoryLogBuffer");
    MemoryLog buffer{log, channel};
    CoreMotionLogInput input;
    input.axisSelection.axisCount = 1;
    input.axisSelection.axis[0] = 0;
    input.axisOptions.commandPos = true;
    check(log.SetMemoryLog(channel, &input), "SetMemoryLog");
    MemoryLogOptions options;
    options.bufferExpandFactor = 1;
    check(log.SetMemoryLogOption(channel, &options), "SetMemoryLogOption");
    check(log.StartMemoryLog(channel), "StartMemoryLog");
    buffer.recording = true;

    std::cout << "mode," << mode << ",period_us," << interrupt(api).cycleTimeMicroseconds
              << "\nbatch,count,first_cycle,last_cycle,gap,read_overflow\n";
    wait_until(api, interrupt(api).cycleCounter + 25);
    unsigned anchor_count = 0;
    long long previous = drain(log, channel, 0, anchor_count);
    if (anchor_count == 0) throw std::runtime_error("No samples for the initial read");
    const long long anchor = previous;
    unsigned total = 0;
    if (periodic) {
        for (int offset = 200; offset < span; offset += 200) {
            wait_until(api, anchor + offset);
            previous = drain(log, channel, previous, total);
        }
    }
    wait_until(api, anchor + span);
    check(log.StopMemoryLog(channel), "StopMemoryLog");
    buffer.recording = false;

    const long long last = drain(log, channel, previous, total);
    std::cout << "total,after_anchor," << total << ",elapsed_cycles," << last - anchor
              << ",missing_cycles," << last - anchor - total << '\n';
}
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: observe <WMX3 directory>\n";
        return 2;
    }
    try {
        WMX3Api api;
        const auto sdk = std::filesystem::absolute(argv[1]).string() + '/';
        check(api.CreateDevice(sdk.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice");
        Device device{api};
        CoreMotion core(&api);
        Log log(&api);
        require_simulation(api, core);
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        device.communicating = true;
        observe(api, log, 0, "short-pause", 300, false);
        observe(api, log, 1, "long-pause", 1600, false);
        observe(api, log, 2, "periodic-read", 1600, true);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
