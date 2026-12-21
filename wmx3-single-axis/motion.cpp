#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <LogApi.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;

namespace {
constexpr int axis = 0;
constexpr unsigned channel = 0;
constexpr unsigned timeout_ms = 3000;
constexpr double distance = 1000;

void check(int code, const char* operation) {
    if (code != 0) {
        throw std::runtime_error(std::string(operation) + ": WMX3 error " + std::to_string(code));
    }
}

void report_cleanup(int code, const char* operation) {
    if (code != 0) {
        std::cerr << operation << ": WMX3 error " << code << '\n';
    }
}

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    Log log{&api};
    bool opened = false;
    bool communicating = false;
    bool servo = false;
    bool buffer = false;
    bool recording = false;
    bool feedback_configured = false;
    Config::FeedbackParam original_feedback;

    ~Session() {
        if (servo) {
            report_cleanup(core.motion->Stop(axis), "Stop");
            report_cleanup(core.axisControl->SetServoOn(axis, false, timeout_ms), "Servo off");
        }
        if (recording) report_cleanup(log.StopMemoryLog(channel), "Stop memory log");
        if (buffer) report_cleanup(log.CloseMemoryLogBuffer(channel), "Close memory log");
        if (feedback_configured) {
            report_cleanup(core.config->SetFeedbackParam(axis, &original_feedback), "Restore feedback parameters");
        }
        if (communicating) report_cleanup(api.StopCommunication(timeout_ms), "Stop communication");
        if (opened) report_cleanup(api.CloseDevice(), "Close device");
    }

    void open(const std::filesystem::path& sdk) {
        const auto sdk_directory = sdk.wstring() + L"\\";
        check(api.CreateDevice(sdk_directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms),
              "CreateDevice");
        opened = true;
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        int platforms = 0;
        for (int i = 0; i < modules.numOfModule; ++i) {
            const auto& module = modules.modules[i];
            if (module.type != ModuleType::Platform) continue;
            if (module.id != ModuleId::SimuPlatform) {
                throw std::runtime_error("Only the simulation platform is supported");
            }
            ++platforms;
        }
        if (platforms != 1) throw std::runtime_error("Expected exactly one simulation platform");
        CoreMotionStatus status;
        check(core.GetStatus(&status), "GetStatus");
        if (status.engineState == EngineState::Communicating) {
            throw std::runtime_error("Stop existing communication before running this sample");
        }
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        communicating = true;
        check(core.axisControl->SetServoOn(axis, true, timeout_ms), "Servo on");
        servo = true;
    }

    void move(const std::wstring& mode, double origin, double velocity, double acceleration) {
        const auto profile = Profile::SetupTrapezoidal(velocity, acceleration, acceleration);
        Motion::PosCommand outbound(axis, origin + distance, profile);
        Motion::PosCommand inbound(axis, origin, profile);
        check(core.motion->StartPos(&outbound), "Start outbound");

        if (mode == L"wait") {
            check(core.motion->Wait(axis, timeout_ms), "Wait until outbound is idle");
            check(core.motion->StartPos(&inbound), "Start return");
        } else if (mode == L"trigger") {
            Motion::WaitCondition started;
            started.axisCount = 1;
            started.axis[0] = axis;
            started.waitConditionType = Motion::WaitConditionType::MotionStarted;
            check(core.motion->Wait(&started, timeout_ms), "Wait for outbound start");
            inbound.SetTrigger(Trigger(axis, TriggerType::AxisIdle, 0));
            check(core.motion->StartPos(&inbound), "Arm return");
        }
    }

    void capture(const std::wstring& mode, std::ostream& csv, double velocity, double acceleration) {
        if (mode == L"status") {
            check(core.config->GetFeedbackParam(axis, &original_feedback), "GetFeedbackParam");
            auto feedback = original_feedback;
            feedback.inPosWidth = 20;
            feedback.posSetWidth = 1;
            feedback.delayedPosSetWidth = 1;
            feedback.delayedPosSetMilliseconds = 20;
            check(core.config->SetFeedbackParam(axis, &feedback), "SetFeedbackParam");
            feedback_configured = true;
        }
        CoreMotionStatus initial;
        check(core.GetStatus(&initial), "GetStatus");
        const double origin = initial.axesStatus[axis].posCmd;
        AxisSelection axes;
        axes.axisCount = 1;
        axes.axis[0] = axis;
        MemoryLogOptions options;
        check(log.OpenMemoryLogBuffer(channel), "OpenMemoryLogBuffer");
        buffer = true;
        check(log.SetMemoryLog(channel, &axes, &options), "SetMemoryLog");
        check(log.StartMemoryLog(channel), "StartMemoryLog");
        recording = true;

        std::this_thread::sleep_for(30ms);
        move(mode, origin, velocity, acceleration);
        csv << "cycle,cycle_ms,command,feedback,velocity,op_state,detail_op_state";
        if (mode == L"status") {
            csv << ",in_pos,distribution_end,pos_set,delayed_pos_set";
        }
        csv << '\n' << std::setprecision(17);
        auto data = std::make_unique<MemoryLogData>();
        long long previous = -1;
        int count = 0;
        bool reached_peak = false;
        bool reversed = false;
        for (int poll = 0; poll < 24; ++poll) {
            // The engine samples every cycle; Windows only drains the buffer.
            std::this_thread::sleep_for(50ms);
            do {
                check(log.GetMemoryLogData(channel, data.get()), "GetMemoryLogData");
                if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                for (unsigned i = 0; i < data->count; ++i) {
                    const auto& frame = data->logData[i];
                    const auto& sample = frame.logAxisData[0];
                    if (count && frame.cycleCounter != previous + 1) {
                        throw std::runtime_error("Cycle gap in memory log");
                    }
                    previous = frame.cycleCounter;
                    reached_peak |= sample.commandPos - origin >= distance - 1;
                    reversed |= sample.commandVelocity < -0.001;
                    ++count;
                    csv << previous << ',' << initial.cycleTimeMilliseconds[0] << ','
                        << sample.commandPos - origin << ',' << sample.feedbackPos - origin << ','
                        << sample.commandVelocity << ',' << sample.opState << ',' << sample.detailOpState;
                    if (mode == L"status") {
                        csv << ',' << sample.inPosFlag << ',' << sample.commandDistributionEndFlag
                            << ',' << sample.posSetFlag << ',' << sample.delayedPosSetFlag;
                    }
                    csv << '\n';
                }
            } while (data->count == constants::maxMemLogDataSize);
        }
        check(log.StopMemoryLog(channel), "StopMemoryLog");
        recording = false;

        CoreMotionStatus final;
        check(core.GetStatus(&final), "GetStatus final");
        const auto& state = final.axesStatus[axis];
        const double target = origin + ((mode == L"position" || mode == L"status") ? distance : 0);
        if (!reached_peak || (mode != L"position" && mode != L"status" && !reversed) ||
            state.opState != OperationState::Idle || std::abs(state.posCmd - target) > 0.01) {
            throw std::runtime_error("The recorded motion did not complete as expected");
        }
        std::cout << "Captured " << count << " cycles\n";
    }
};
}

int wmain(int argc, wchar_t** argv) {
    if (argc != 4 && argc != 6) {
        std::cerr << "Usage: motion.exe <SDK directory> <position|wait|trigger|status> <new CSV> [velocity acceleration]\n";
        return 2;
    }
    try {
        const std::wstring mode = argv[2];
        if (mode != L"position" && mode != L"wait" && mode != L"trigger" && mode != L"status") {
            throw std::runtime_error("Unknown mode");
        }
        double velocity = 4000;
        double acceleration = 40000;
        if (argc == 6) {
            if (mode != L"position") throw std::runtime_error("Profile options require position mode");
            const auto positive = [](const std::wstring& input) {
                std::size_t end = 0;
                const double value = std::stod(input, &end);
                if (end != input.size() || !std::isfinite(value) || value <= 0) {
                    throw std::runtime_error("Velocity and acceleration must be positive finite numbers");
                }
                return value;
            };
            velocity = positive(argv[4]);
            acceleration = positive(argv[5]);
        }
        const std::filesystem::path output = argv[3];
        auto temporary = output;
        temporary += L".partial";
        if (std::filesystem::exists(output) || std::filesystem::exists(temporary)) {
            throw std::runtime_error("Choose a new output file");
        }
        std::ofstream csv(temporary);
        if (!csv) throw std::runtime_error("Cannot open CSV");
        {
            Session session;
            session.open(std::filesystem::absolute(argv[1]));
            session.capture(mode, csv, velocity, acceleration);
        }
        csv.close();
        if (!csv) throw std::runtime_error("Cannot write CSV");
        std::filesystem::rename(temporary, output);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
