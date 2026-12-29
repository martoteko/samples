// Writes the command position and velocity of the six joints and output byte 1 in every engine cycle (1 ms) to a CSV file,
// from the first motion until some seconds without motion (2 by default). It only reads.
// Usage: record_cycles <new CSV file> [seconds]
// The WMX R2 launch file must already be running, on the Simulation platform.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <LogApi.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;

constexpr int joint_count = 6;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void record(const std::filesystem::path& path, int still) {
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
    const int selected[joint_count] = {0, 1, 2, 3, 4, 5};
    AxisSelection axes(joint_count, selected);
    MemoryLogOptions options;
    check(log.OpenMemoryLogBuffer(0), "OpenMemoryLogBuffer");
    struct Closer {
        Log& log;
        ~Closer() {
            log.StopMemoryLog(0);
            std::this_thread::sleep_for(20ms);
            log.CloseMemoryLogBuffer(0);
            std::this_thread::sleep_for(20ms);
        }
    } closer{log};
    check(log.SetMemoryLog(0, &axes, &options), "SetMemoryLog");
    IOAddress output(1, 0, 8);  // Address, bit, size in bits.
    check(log.SetMemoryIOLog(0, nullptr, 0, &output, 1), "SetMemoryIOLog");
    check(log.StartMemoryLog(0), "StartMemoryLog");
    std::cout << "recording" << std::endl;

    std::vector<MemoryLogDatas> frames;
    auto data = std::make_unique<MemoryLogData>();
    for (int moved = -1; moved < 0 || static_cast<int>(frames.size()) - moved < still; std::this_thread::sleep_for(5ms)) {
        do {
            check(log.GetMemoryLogData(0, data.get()), "GetMemoryLogData");
            if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
            for (unsigned int n = 0; n < static_cast<unsigned int>(data->count); ++n) {
                frames.push_back(data->logData[n]);
                for (int i = 0; i < joint_count; ++i)
                    if (std::abs(frames.back().logAxisData[i].commandVelocity) > 1e-9) moved = static_cast<int>(frames.size());
            }
            if (moved < 0 && frames.size() > 10) frames.erase(frames.begin(), frames.end() - 10);
        } while (data->count == constants::maxMemLogDataSize);
    }

    std::ofstream csv(path);
    csv << "cycle";
    for (const char* name : {"position", "velocity"})
        for (int i = 1; i <= joint_count; ++i) csv << ",joint" << i << '_' << name;
    csv << ",output\n" << std::fixed << std::setprecision(8);
    for (std::size_t n = 0; n < frames.size(); ++n) {
        if (n && frames[n].cycleCounter != frames[n - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in the memory log");
        csv << n;
        for (int i = 0; i < joint_count; ++i) csv << ',' << frames[n].logAxisData[i].commandPos;
        for (int i = 0; i < joint_count; ++i) csv << ',' << frames[n].logAxisData[i].commandVelocity;
        csv << ',' << static_cast<int>(static_cast<unsigned char>(frames[n].logIOData.output[0])) << '\n';
    }
    csv.close();
    if (!csv) throw std::runtime_error("Incomplete recording");
    std::cout << frames.size() << " cycles" << std::endl;
}

int main(int argc, char** argv) {
    if (argc < 2 || argc > 3 || (argc == 3 && std::atoi(argv[2]) < 1)) {
        std::cerr << "Usage: record_cycles <new CSV file> [seconds]" << std::endl;
        return 2;
    }
    try {
        record(argv[1], argc == 3 ? std::atoi(argv[2]) * 1000 : 2000);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
