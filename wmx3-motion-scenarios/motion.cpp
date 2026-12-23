// Eight comparisons of WMX3 motion APIs, recorded cycle by cycle in Simulation.
#define NOMINMAX
#include <windows.h>
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <ApiBufferApi.h>
#include <LogApi.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;

namespace {
constexpr unsigned channel = 0;
constexpr unsigned timeout_ms = 5000;
constexpr double velocity = 1000;
constexpr double acceleration = 10000;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void cleanup(int code, const char* operation) {
    if (code != 0) std::cerr << operation << ": WMX3 error " << code << '\n';
}

Profile trapezoid(double v = velocity, double a = acceleration) {
    return Profile::SetupTrapezoidal(v, a, a);
}

// Busy threads that compete with the calling thread for one logical processor.
// The other processors, including those running the engine, are left alone.
class OneCoreLoad {
public:
    OneCoreLoad() {
        const DWORD_PTR core = DWORD_PTR{1} << (std::min(std::thread::hardware_concurrency(), 64u) - 1);
        previous_ = SetThreadAffinityMask(GetCurrentThread(), core);
        if (previous_ == 0) throw std::runtime_error("SetThreadAffinityMask failed");
        for (int i = 0; i < 4; ++i) {
            threads_.emplace_back([this, core] {
                SetThreadAffinityMask(GetCurrentThread(), core);
                while (running_) {}
            });
        }
    }
    ~OneCoreLoad() {
        running_ = false;
        for (auto& thread : threads_) thread.join();
        SetThreadAffinityMask(GetCurrentThread(), previous_);
    }

private:
    std::atomic<bool> running_{true};
    std::vector<std::thread> threads_;
    DWORD_PTR previous_ = 0;
};

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    ApiBuffer buffer{&api};
    Log log{&api};
    bool opened = false, communicating = false, recording = false, log_open = false;
    bool servo[2] = {}, synced = false, api_buffer = false;
    bool limits_changed = false, home_changed = false, original_home = false;
    Config::LimitParam original_limits;
    double origin[2] = {};
    double cycle_ms = 0;

    std::vector<MemoryLogDatas> frames;
    std::multimap<long long, std::string> events;
    std::thread reader;
    std::atomic<bool> reading{false};
    std::exception_ptr reader_error;

    ~Session() {
        stop_reader();
        if (api_buffer) {
            cleanup(buffer.Halt(channel), "Halt API buffer");
            cleanup(buffer.FreeApiBuffer(channel), "Free API buffer");
        }
        if (synced) core.sync->ResolveSync(1);  // Already released in some scenarios.
        for (int axis : {1, 0}) {
            if (!servo[axis]) continue;
            core.motion->StopSuperimpose(axis);
            core.motion->Stop(axis);
            cleanup(core.axisControl->SetServoOn(axis, false, timeout_ms), "Servo off");
        }
        if (limits_changed) cleanup(core.config->SetLimitParam(0, &original_limits), "Restore limits");
        if (home_changed) cleanup(core.home->SetHomeDone(0, original_home), "Restore HomeDone");
        if (recording) cleanup(log.StopMemoryLog(channel), "Stop memory log");
        if (log_open) cleanup(log.CloseMemoryLogBuffer(channel), "Close memory log");
        if (communicating) cleanup(api.StopCommunication(timeout_ms), "Stop communication");
        if (opened) cleanup(api.CloseDevice(), "Close device");
    }

    CoreMotionStatus status() {
        CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s;
    }

    void open(const std::filesystem::path& sdk) {
        const auto directory = sdk.wstring() + L"\\";
        check(api.CreateDevice(directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice");
        opened = true;
        // Refuse to run on anything but the simulation platform.
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        int platforms = 0;
        for (int i = 0; i < modules.numOfModule; ++i) {
            if (modules.modules[i].type != ModuleType::Platform) continue;
            if (modules.modules[i].id != ModuleId::SimuPlatform) {
                throw std::runtime_error("Only the simulation platform is supported");
            }
            ++platforms;
        }
        if (platforms != 1) throw std::runtime_error("Expected exactly one simulation platform");
        if (status().engineState == EngineState::Communicating) {
            throw std::runtime_error("Stop existing communication before running this sample");
        }
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        communicating = true;
        for (int axis : {0, 1}) {
            check(core.axisControl->SetServoOn(axis, true, timeout_ms), "Servo on");
            servo[axis] = true;
        }
        const auto s = status();
        cycle_ms = s.cycleTimeMilliseconds[0];
        for (int axis : {0, 1}) origin[axis] = s.axesStatus[axis].posCmd;
    }

    void start_log() {
        const int selected[] = {0, 1};
        AxisSelection axes(2, selected);
        MemoryLogOptions options;
        check(log.OpenMemoryLogBuffer(channel), "OpenMemoryLogBuffer");
        log_open = true;
        check(log.SetMemoryLog(channel, &axes, &options), "SetMemoryLog");
        check(log.StartMemoryLog(channel), "StartMemoryLog");
        recording = true;
        reading = true;
        reader = std::thread([this] {
            try {
                auto data = std::make_unique<MemoryLogData>();
                bool last = false;
                while (!last) {
                    last = !reading;
                    do {
                        check(log.GetMemoryLogData(channel, data.get()), "GetMemoryLogData");
                        if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                        frames.insert(frames.end(), data->logData, data->logData + data->count);
                    } while (data->count == constants::maxMemLogDataSize);
                    std::this_thread::sleep_for(10ms);
                }
            } catch (...) {
                reader_error = std::current_exception();
            }
        });
        std::this_thread::sleep_for(30ms);
    }

    void stop_reader() {
        reading = false;
        if (reader.joinable()) reader.join();
    }

    // Call an API and note the cycles read just before and just after it.
    int call(const std::string& name, const std::function<int()>& api_call) {
        const auto before = status().cycleCounter[0];
        const int result = api_call();
        const auto after = status().cycleCounter[0];
        events.emplace(before, "before " + name);
        events.emplace(after, "after " + name + "=" + std::to_string(result));
        std::cout << name << " -> " << result << " (read " << before << ".." << after << ")\n";
        return result;
    }

    using AxisStatus = CoreMotionAxisStatus;
    void until(const std::string& what, const std::function<bool(const AxisStatus&, const AxisStatus&)>& ready) {
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (std::chrono::steady_clock::now() < deadline) {
            const auto s = status();
            if (ready(s.axesStatus[0], s.axesStatus[1])) return;
            std::this_thread::yield();
        }
        throw std::runtime_error("Timed out: " + what);
    }

    void until_position(double offset) {
        until("axis 0 position", [&](const auto& a, const auto&) { return a.posCmd - origin[0] >= offset; });
    }

    // Both command velocities must stay at zero for 40 ms.
    void settle() {
        auto still = std::chrono::steady_clock::now();
        const auto deadline = still + 10s;
        while (std::chrono::steady_clock::now() - still < 40ms) {
            const auto s = status();
            const auto now = std::chrono::steady_clock::now();
            if (std::abs(s.axesStatus[0].velocityCmd) > 1e-6 || std::abs(s.axesStatus[1].velocityCmd) > 1e-6) still = now;
            if (now > deadline) throw std::runtime_error("Axes did not come to rest");
            std::this_thread::sleep_for(1ms);
        }
    }

    int start(int axis, double offset, const Profile& profile) {
        Motion::PosCommand command(axis, origin[axis] + offset, profile);
        return core.motion->StartPos(&command);
    }

    void sync_idle() {
        check(call("SetSyncMasterSlave", [&] { return core.sync->SetSyncMasterSlave(0, 1); }), "Start sync");
        synced = true;
    }

    // 1: command a slave axis directly while it follows the master.
    void slave_command(const std::wstring& mode) {
        sync_idle();
        check(start(0, 1000, trapezoid()), "Start master");
        until_position(300);
        if (mode == L"slave-startpos") {
            call("StartPos(axis1)", [&] { return start(1, 1500, trapezoid()); });
        } else if (mode == L"slave-stop") {
            call("Stop(axis1)", [&] { return core.motion->Stop(1); });
        } else {
            auto profile = trapezoid(500, 5000);
            call("AddRelativeSyncPhase", [&] { return core.sync->AddRelativeSyncPhase(1, 100, &profile); });
        }
    }

    // 2: release the slave during motion.
    void sync_release(const std::wstring& mode) {
        sync_idle();
        check(start(0, 1000, trapezoid()), "Start master");
        if (mode == L"release-decel") {
            until("master deceleration", [&](const auto& a, const auto&) {
                return a.posCmd - origin[0] > 900 && a.velocityCmd < 600;
            });
        } else {
            until_position(500);
        }
        if (mode == L"release-jog") {
            check(call("SyncToJog", [&] { return core.sync->SyncToJog(1); }), "SyncToJog");
            until("axis 1 position", [&](const auto&, const auto& b) { return b.posCmd - origin[1] >= 650; });
            check(call("Stop(axis1)", [&] { return core.motion->Stop(1, acceleration); }), "Stop jog");
        } else {
            const int result = call("ResolveSync", [&] { return core.sync->ResolveSync(1); });
            settle();
            // A refused release leaves the pair synchronized; try again at rest.
            if (result != 0) {
                check(call("ResolveSync(at rest)", [&] { return core.sync->ResolveSync(1); }), "ResolveSync at rest");
            }
            check(call("StartPos(axis0,800)", [&] { return start(0, 800, trapezoid()); }), "Move former master");
            std::this_thread::sleep_for(50ms);
        }
    }

    // 3: start synchronization with the master at rest or moving.
    void sync_start(const std::wstring& mode) {
        if (mode == L"start-idle") sync_idle();
        check(start(0, 1000, trapezoid()), "Start master");
        if (mode == L"start-idle") return;
        until_position(300);
        if (mode == L"start-moving") {
            const int result = call("SetSyncMasterSlave", [&] { return core.sync->SetSyncMasterSlave(0, 1); });
            synced = result == 0;
        } else {
            auto profile = trapezoid();
            const int result = call("SetSyncGearRatio", [&] { return core.sync->SetSyncGearRatio(0, 1, 1.0, &profile); });
            synced = result == 0;
        }
    }

    // 4: stop the base motion or the superimposed motion.
    void superimpose(const std::wstring& mode) {
        check(start(0, 1000, trapezoid()), "Start base motion");
        until_position(100);
        Motion::PosCommand extra(0, 300, trapezoid(400, 4000));
        check(call("SuperimposeMov", [&] { return core.motion->SuperimposeMov(&extra); }), "Superimpose");
        if (mode == L"overlay-full") return;
        until_position(500);
        if (mode == L"overlay-stop-base") {
            check(call("Stop", [&] { return core.motion->Stop(0); }), "Stop");
        } else {
            check(call("StopSuperimpose", [&] { return core.motion->StopSuperimpose(0); }), "StopSuperimpose");
        }
    }

    // 5: change the lead axis after arming SameTimeCompletion on axis 1.
    void same_time(const std::wstring& mode) {
        check(start(0, 1000, trapezoid()), "Start lead axis");
        Motion::WaitCondition started;
        started.axisCount = 1;
        started.axis[0] = 0;
        started.waitConditionType = Motion::WaitConditionType::MotionStarted;
        check(core.motion->Wait(&started, timeout_ms), "Wait for lead axis start");
        Motion::PosCommand follow(1, origin[1] + 300, trapezoid());
        follow.SetTrigger(Trigger(0, TriggerType::SameTimeCompletion, 0));
        check(call("StartPos(axis1,SameTime)", [&] { return core.motion->StartPos(&follow); }), "Arm axis 1");
        if (mode == L"same-time-plain") return;
        until_position(mode == L"same-time-before" ? 300 : 800);
        Motion::PosCommand slower;
        slower.axis = 0;
        slower.profile.velocity = 500;
        check(call("OverrideVel(axis0)", [&] { return core.motion->OverrideVel(&slower); }), "OverrideVel");
    }

    // 6: raise the velocity halfway through acceleration.
    void override_acceleration(const std::wstring& mode) {
        const auto profile = mode == L"override-scurve" ? Profile::SetupSCurve(1000, 4000, 4000)
                                                        : Profile::SetupTrapezoidalMAT(1000, 4000, 4000, 100);
        check(start(0, 2000, profile), "Start");
        until("half velocity", [](const auto& a, const auto&) { return a.velocityCmd >= 500; });
        Motion::PosCommand faster;
        faster.axis = 0;
        faster.profile.velocity = 1500;
        check(call("OverrideVel", [&] { return core.motion->OverrideVel(&faster); }), "OverrideVel");
    }

    // 7: six consecutive moves, waiting in the application or in the engine.
    static constexpr int moves = 6;
    void gap_app(bool poll) {
        for (int i = 0; i < moves; ++i) {
            const double target = 100.0 * (i + 1);
            check(start(0, target, trapezoid()), "StartPos");
            if (!poll) {
                check(core.motion->Wait(0, timeout_ms), "Wait");
                continue;
            }
            const auto deadline = std::chrono::steady_clock::now() + 5s;
            for (;;) {
                const auto axis = status().axesStatus[0];
                if (axis.opState == OperationState::Idle && axis.posCmd - origin[0] >= target - 0.001) break;
                if (std::chrono::steady_clock::now() > deadline) throw std::runtime_error("Polling timed out");
                Sleep(1);
            }
        }
    }
    void prepare_api_buffer() {
        check(buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
        api_buffer = true;
        ApiBufferOptions options;
        options.stopOnError = true;
        options.stopOnLastBlock = true;
        check(buffer.SetOptions(channel, &options), "SetOptions");
        check(buffer.StartRecordBufferChannel(channel), "StartRecordBufferChannel");
        int result = 0;
        for (int i = 0; i < moves && result == 0; ++i) {
            result = start(0, 100.0 * (i + 1), trapezoid());
            if (result == 0) result = buffer.Wait(0);
        }
        check(buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
        check(result, "Record moves");
    }
    void gap_buffer() {
        check(call("ApiBuffer::Execute", [&] { return buffer.Execute(channel); }), "Execute");
        until("last target", [&](const auto& a, const auto&) {
            return a.posCmd - origin[0] >= 100.0 * moves - 0.001 && a.opState == OperationState::Idle;
        });
        ApiBufferStatus s;
        check(buffer.GetStatus(channel, &s), "API buffer status");
        if (s.errorCount != 0) throw std::runtime_error("The API buffer reported an error");
    }

    // 8: command a target beyond a software limit at +500.
    void prepare_limit(const std::wstring& mode) {
        original_home = status().axesStatus[0].homeDone;
        home_changed = true;
        check(core.home->SetHomeDone(0, mode != L"limit-not-homed"), "SetHomeDone");
        check(core.config->GetLimitParam(0, &original_limits), "GetLimitParam");
        limits_changed = true;
        auto limits = original_limits;
        limits.softLimitType = mode == L"limit-slowdec" ? Config::LimitSwitchType::SlowDec : Config::LimitSwitchType::Dec;
        limits.softLimitPositivePos = origin[0] + 500;
        limits.softLimitNegativePos = origin[0] - 5000;
        limits.lsDec = 10000;
        limits.lsSlowDec = 2500;
        check(core.config->SetLimitParam(0, &limits), "SetLimitParam");
    }
    void limit() {
        call("StartPos(1000)", [&] { return start(0, 1000, trapezoid()); });
        until("motion start", [](const auto& a, const auto&) { return a.velocityCmd > 1; });
        settle();
        const auto s = status().axesStatus[0];
        std::cout << "At rest: " << s.posCmd - origin[0] << ", soft limit " << s.positiveSoftLimit
                  << ", home done " << s.homeDone << ", op state " << s.opState << '\n';
        // Try to go further out, then back in.
        call("StartPos(1200)", [&] { return start(0, 1200, trapezoid()); });
        std::this_thread::sleep_for(100ms);
        settle();
        call("StartPos(0)", [&] { return start(0, 0, trapezoid()); });
        std::this_thread::sleep_for(100ms);
    }

    void run(const std::wstring& mode) {
        const auto is = [&](const wchar_t* prefix) { return mode.rfind(prefix, 0) == 0; };
        if (is(L"limit-")) prepare_limit(mode);
        if (is(L"gap-buffer")) prepare_api_buffer();
        start_log();
        if (is(L"slave-")) slave_command(mode);
        else if (is(L"release-")) sync_release(mode);
        else if (is(L"start-")) sync_start(mode);
        else if (is(L"overlay-")) superimpose(mode);
        else if (is(L"same-time-")) same_time(mode);
        else if (is(L"override-")) override_acceleration(mode);
        else if (is(L"gap-")) {
            std::unique_ptr<OneCoreLoad> load;
            if (mode == L"gap-app-load" || mode == L"gap-buffer-load") load = std::make_unique<OneCoreLoad>();
            if (is(L"gap-buffer")) gap_buffer();
            else gap_app(mode == L"gap-poll");
        }
        else limit();
        settle();
        const auto s = status();
        for (int axis : {0, 1}) {
            if (!s.axesStatus[axis].servoOn || s.axesStatus[axis].ampAlarm || s.axesStatus[axis].followingErrorAlarm) {
                throw std::runtime_error("Unexpected servo state after the motion");
            }
        }
        std::this_thread::sleep_for(50ms);
        stop_reader();
        if (reader_error) std::rethrow_exception(reader_error);
        check(log.StopMemoryLog(channel), "StopMemoryLog");
        recording = false;
    }

    void write(std::ostream& csv) const {
        csv << "cycle,cycle_ms";
        for (const char* axis : {"axis0", "axis1"}) {
            for (const char* field : {"command", "feedback", "velocity", "op_state", "detail_op_state"}) {
                csv << ',' << axis << '_' << field;
            }
        }
        csv << ",event\n" << std::setprecision(17);
        std::size_t written = 0;
        for (std::size_t i = 0; i < frames.size(); ++i) {
            const auto& frame = frames[i];
            if (i && frame.cycleCounter != frames[i - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in memory log");
            csv << frame.cycleCounter << ',' << cycle_ms;
            for (int axis : {0, 1}) {
                const auto& a = frame.logAxisData[axis];
                csv << ',' << a.commandPos - origin[axis] << ',' << a.feedbackPos - origin[axis] << ','
                    << a.commandVelocity << ',' << a.opState << ',' << a.detailOpState;
            }
            csv << ",\"";
            const auto range = events.equal_range(frame.cycleCounter);
            for (auto e = range.first; e != range.second; ++e, ++written) csv << (e == range.first ? "" : "; ") << e->second;
            csv << "\"\n";
        }
        if (written != events.size()) throw std::runtime_error("An API call fell outside the recorded cycles");
        std::cout << "Captured " << frames.size() << " cycles\n";
    }
};

const std::vector<std::wstring> modes = {
    L"slave-startpos", L"slave-stop", L"slave-phase",
    L"release-cruise", L"release-decel", L"release-jog",
    L"start-idle", L"start-moving", L"start-gear",
    L"overlay-full", L"overlay-stop-base", L"overlay-stop-extra",
    L"same-time-plain", L"same-time-before", L"same-time-after",
    L"override-scurve", L"override-mat",
    L"gap-app", L"gap-buffer", L"gap-app-load", L"gap-buffer-load", L"gap-poll",
    L"limit-dec", L"limit-slowdec", L"limit-not-homed",
};
}

int wmain(int argc, wchar_t** argv) {
    if (argc != 4) {
        std::cerr << "Usage: motion.exe <SDK directory> <mode> <new CSV>\nModes:";
        for (const auto& mode : modes) std::cerr << ' ' << std::filesystem::path(mode).string();
        std::cerr << '\n';
        return 2;
    }
    try {
        const std::wstring mode = argv[2];
        if (std::find(modes.begin(), modes.end(), mode) == modes.end()) throw std::runtime_error("Unknown mode");
        const std::filesystem::path output = argv[3];
        if (std::filesystem::exists(output)) throw std::runtime_error("Choose a new output file");
        Session session;
        session.open(std::filesystem::absolute(argv[1]));
        session.run(mode);
        auto temporary = output;
        temporary += L".partial";
        std::ofstream csv(temporary);
        session.write(csv);
        csv.close();
        if (!csv) throw std::runtime_error("Cannot write CSV");
        std::filesystem::rename(temporary, output);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
