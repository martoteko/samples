#include <CoreMotionApi.h>
#include <LogApi.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace wmx3Api;
namespace fs = std::filesystem;

namespace {
constexpr int timeout_ms = 5000;

void check(int result, const char* operation) {
    if (result != ErrorCode::None) {
        throw std::runtime_error(std::string(operation) + ": " + std::to_string(result));
    }
}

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

void record(CoreMotion& core, Log& log, const fs::path& folder, bool responses) {
    if (!fs::create_directory(folder)) {
        throw std::runtime_error("Use a new output directory");
    }
    const auto seed = (fs::absolute(folder) / "apilog.dat").string();
    ApiLogOptions options;
    options.moduleResp[ModuleId::CoreMotion] = responses;
    check(log.SetApiLog(seed.c_str(), &options), "SetApiLog");
    check(log.StartApiLog(), "StartApiLog");

    const int servo = core.axisControl->SetServoOn(0, false, timeout_ms);
    Motion::PosCommand move(0, 100, Profile::SetupTrapezoidal(100, 1000, 1000));
    const int start = core.motion->StartPos(&move);

    check(log.StopApiLog(), "StopApiLog");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    for (;;) {
        ApiLogStatus status;
        check(log.GetApiLogStatus(&status), "GetApiLogStatus");
        if (status.state == ApiLogState::Stopped) break;
        if (status.state == ApiLogState::Error) {
            throw std::runtime_error("API log writer: " + std::to_string(status.errorCode));
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("Timed out waiting for the log writer");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    check(servo, "SetServoOn(false)");
    std::cout << "StartPos returned " << start << '\n';
    if (start != CoreMotionErrorCode::NotServoOn) {
        throw std::runtime_error("Expected StartPos to return NotServoOn");
    }
}

void read_core_log(Log& log, const fs::path& path) {
    FILE* file = nullptr;
    check(log.OpenApiLogFile(path.string().c_str(), &file), "OpenApiLogFile");
    const auto close = [&log](FILE* handle) { log.CloseApiLogFile(handle); };
    const std::unique_ptr<FILE, decltype(close)> guard(file, close);
    std::vector<unsigned char> raw(262164);
    std::vector<char> text(131072);
    for (;;) {
        ApiLogInfo info;
        const int result = log.GetApiLogData(file, raw.data(), raw.size(), &info);
        if (result == LogErrorCode::NoMoreLogData) break;
        check(result, "GetApiLogData");
        if (info.moduleId != ModuleId::CoreMotion) continue;
        check(CoreMotion::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()),
              "CoreMotion::ApiLogToString");
        std::cout << "device=" << info.devId << " id=" << info.logId << ' '
                  << (info.type == ApiLogType::Command ? "command" : "response")
                  << ' ' << text.data() << '\n';
    }
}

void run(const char* sdk, const fs::path& output) {
    if (!fs::create_directory(output)) throw std::runtime_error("Use a new output directory");
    WMX3Api api;
    const std::string directory = fs::absolute(sdk).string() + '/';
    check(api.CreateDevice(directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice");
    struct DeviceGuard {
        WMX3Api& api;
        bool communicating = false;
        ~DeviceGuard() {
            if (communicating) api.StopCommunication(timeout_ms);
            api.CloseDevice();
        }
    } device{api};
    CoreMotion core(&api);
    Log log(&api);
    require_simulation(api, core);
    check(api.StartCommunication(timeout_ms), "StartCommunication");
    device.communicating = true;
    for (const bool responses : {false, true}) {
        const auto folder = output / (responses ? "with-response" : "commands-only");
        std::cout << "\n" << folder.filename().string() << '\n';
        record(core, log, folder, responses);
        bool found = false;
        for (const auto& entry : fs::directory_iterator(folder)) {
            if (entry.is_regular_file() && entry.path().extension() == ".dat") {
                read_core_log(log, entry.path());
                found = true;
            }
        }
        if (!found) throw std::runtime_error("No API log file was written");
    }
}
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: trace <WMX3 directory> <new output directory>\n";
        return 2;
    }
    try {
        run(argv[1], argv[2]);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
