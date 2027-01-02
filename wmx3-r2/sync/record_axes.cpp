// Writes the command position and velocity of up to 16 axes in every engine cycle (1 ms) to a CSV file,
// from the first motion until some seconds without motion (1 by default). It only reads.
// Usage: record_axes <new CSV file> <number of axes> [seconds]
// One log channel holds 8 axes, so two channels are joined by their cycle number.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <LogApi.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;

constexpr int per_channel = 8;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void record(const std::filesystem::path& path, int axis_count, int still) {
    if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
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

    Log log(&api);
    const int channels = (axis_count + per_channel - 1) / per_channel;
    struct Closer {
        Log& log;
        int channels;
        ~Closer() {
            for (int c = 0; c < channels; ++c) {
                log.StopMemoryLog(c);
                std::this_thread::sleep_for(20ms);
                log.CloseMemoryLogBuffer(c);
                std::this_thread::sleep_for(20ms);
            }
        }
    } closer{log, channels};
    for (int c = 0; c < channels; ++c) {
        int selected[per_channel];
        const int count = std::min(per_channel, axis_count - c * per_channel);
        for (int i = 0; i < count; ++i) selected[i] = c * per_channel + i;
        AxisSelection axes(count, selected);
        MemoryLogOptions options;
        check(log.OpenMemoryLogBuffer(c), "OpenMemoryLogBuffer");
        check(log.SetMemoryLog(c, &axes, &options), "SetMemoryLog");
    }
    for (int c = 0; c < channels; ++c) check(log.StartMemoryLog(c), "StartMemoryLog");
    std::cout << "recording" << std::endl;

    struct Row {
        std::array<double, 2 * per_channel> position{}, velocity{};
        int channels = 0;
    };
    std::map<long long, Row> rows;
    long long moved = -1, latest = 0;
    auto data = std::make_unique<MemoryLogData>();
    while (moved < 0 || latest - moved < still) {
        for (int c = 0; c < channels; ++c) {
            do {
                check(log.GetMemoryLogData(c, data.get()), "GetMemoryLogData");
                if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                for (unsigned int n = 0; n < static_cast<unsigned int>(data->count); ++n) {
                    const auto& frame = data->logData[n];
                    latest = frame.cycleCounter;
                    Row& row = rows[latest];
                    ++row.channels;
                    for (int i = 0; i < per_channel && c * per_channel + i < axis_count; ++i) {
                        row.position[c * per_channel + i] = frame.logAxisData[i].commandPos;
                        row.velocity[c * per_channel + i] = frame.logAxisData[i].commandVelocity;
                        if (std::abs(frame.logAxisData[i].commandVelocity) > 1e-9) moved = latest;
                    }
                }
            } while (data->count == constants::maxMemLogDataSize);
        }
        while (moved < 0 && rows.size() > 1000) rows.erase(rows.begin());
        std::this_thread::sleep_for(5ms);
    }

    std::ofstream csv(path);
    csv << "cycle";
    for (const char* name : {"position", "velocity"})
        for (int i = 0; i < axis_count; ++i) csv << ",axis" << i << '_' << name;
    csv << '\n' << std::fixed << std::setprecision(10);
    long long first = -1, before = -1;
    for (const auto& [cycle, row] : rows) {
        if (row.channels != channels) continue;  // The ends, where only one channel was running.
        if (first < 0) first = cycle;
        if (before >= 0 && cycle != before + 1) throw std::runtime_error("Cycle gap in the memory log");
        before = cycle;
        csv << cycle - first;
        for (int i = 0; i < axis_count; ++i) csv << ',' << row.position[i];
        for (int i = 0; i < axis_count; ++i) csv << ',' << row.velocity[i];
        csv << '\n';
    }
    csv.close();
    if (!csv) throw std::runtime_error("Incomplete recording");
    std::cout << before - first + 1 << " cycles" << std::endl;
}

int main(int argc, char** argv) {
    const int axes = argc > 2 ? std::atoi(argv[2]) : 0;
    const int seconds = argc > 3 ? std::atoi(argv[3]) : 1;
    if (argc < 3 || argc > 4 || axes < 1 || axes > 2 * per_channel || seconds < 1) {
        std::cerr << "Usage: record_axes <new CSV file> <number of axes, up to 16> [seconds]" << std::endl;
        return 2;
    }
    try {
        record(argv[1], axes, seconds * 1000);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
