#include "harness.hpp"

#include <cstdlib>
#include <fstream>
#include <iomanip>

namespace {
void cleanup(int code, const char* operation) {
    if (code != 0) std::cerr << operation << ": WMX3 error " << code << '\n';
}

// The engine no longer answers. Every further call would wait for its own timeout, so leave without cleaning up.
void exit_if_engine_lost(int code) {
    if (code != ErrorCode::APIChannelTimeOut) return;
    std::cout << std::flush;
    std::cerr << "The WMX3 engine stopped responding. Run the modes without a CSV again." << std::endl;
    std::_Exit(3);
}
}

Session::~Session() {
    reading_ = false;
    if (reader_.joinable()) reader_.join();
    if (saved_) {
        try {
            reset();
        } catch (const std::exception& e) {
            std::cerr << "Reset: " << e.what() << '\n';
        }
        cleanup(io.SetOutByte(0, original_output_), "Restore simulated outputs");
        for (int i = 0; i < axis_count; ++i) {
            cleanup(core.axisControl->SetServoOn(i, false, timeout_ms), "Servo off");
            cleanup(core.home->SetHomeDone(i, original_home_[i]), "Restore HomeDone");
        }
    }
    if (recording_) cleanup(log.StopMemoryLog(channel), "Stop memory log");
    if (log_open_) cleanup(log.CloseMemoryLogBuffer(channel), "Close memory log");
    if (communicating_) cleanup(api.StopCommunication(timeout_ms), "Stop communication");
    if (opened_) cleanup(api.CloseDevice(), "Close device");
}

void Session::open(const std::filesystem::path& sdk) {
#ifdef _WIN32
    const auto directory = sdk.wstring() + L"\\";
#else
    const auto directory = sdk.string() + "/";
#endif
    engine_directory = directory;
    check(api.CreateDevice(directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice");
    opened_ = true;
    // Refuse to run on anything but the simulation platform.
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    int platforms = 0;
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type != ModuleType::Platform) continue;
        if (modules.modules[i].id != ModuleId::SimuPlatform) throw std::runtime_error("Only the simulation platform is supported");
        ++platforms;
    }
    if (platforms != 1) throw std::runtime_error("Expected exactly one simulation platform");
    if (status().engineState == EngineState::Communicating) {
        throw std::runtime_error("Stop existing communication before running this sample");
    }
    check(api.StartCommunication(timeout_ms), "StartCommunication");
    communicating_ = true;
    const auto s = status();
    cycle_ms = s.cycleTimeMilliseconds[0];
    for (int i = 0; i < axis_count; ++i) original_home_[i] = s.axesStatus[i].homeDone;
    axis_param_ = std::make_unique<Config::AxisParam>();
    system_param_ = std::make_unique<Config::SystemParam>();
    check(core.config->GetAxisParam(axis_param_.get()), "GetAxisParam");
    check(core.config->GetParam(system_param_.get()), "GetParam");
    check(io.GetOutByte(0, &original_output_), "GetOutByte");
    saved_ = true;
}

void Session::reset() {
    // Most of these return an error when there is nothing to undo.
    if (status().emergencyStop) check(core.ReleaseEStop(), "ReleaseEStop");
    buffer.EndRecordBufferChannel();
    exit_if_engine_lost(buffer.Halt(channel));
    buffer.FreeApiBuffer(channel);
    events_api.StopPlannedVelOverride(0);
    events_api.ClearAllEvent();
    advanced.advSync->StopECAM(0);
    advanced.advSync->ClearECAMSlave(0);
    advanced.advSync->ClearECAMMaster(0);
    for (int i = 0; i < axis_count; ++i) {
        core.motion->StopSuperimpose(i);
        core.motion->Resume(i);
    }
    for (int i = 0; i < axis_count; ++i) core.motion->Stop(i);
    core.velocity->Stop(0);
    settle();
    for (int i = axis_count - 1; i >= 0; --i) core.sync->ResolveSync(i);
    std::this_thread::sleep_for(5ms);
    for (int i = 0; i < axis_count; ++i) {
        core.motion->FreePVTBuffer(i);
        core.axisControl->ClearAxisAlarm(i);
        core.axisControl->SetAxisCommandMode(i, AxisCommandMode::Position);
    }
    while (!deferred_.empty()) {
        const auto undo = std::move(deferred_.back());
        deferred_.pop_back();
        undo();
    }
    const int restored = core.config->SetAxisParam(axis_param_.get());
    exit_if_engine_lost(restored);  // Closing a cyclic buffer above can crash the engine.
    check(restored, "Restore axis parameters");
    check(core.config->SetParam(system_param_.get()), "Restore parameters");
    check(io.SetOutByte(0, 0), "Clear simulated outputs");
    for (int i = 0; i < axis_count; ++i) {
        check(core.axisControl->SetServoOn(i, true, timeout_ms), "Servo on");
        until_idle(i);
        check(start(i, 0, trapezoid(20000, 200000)), "Return to 0");
    }
    std::this_thread::sleep_for(5ms);
    settle();
    for (int i = 0; i < axis_count; ++i) {
        const auto a = axis(i);
        if (std::abs(a.posCmd) > 1e-6 || a.opState != OperationState::Idle) throw std::runtime_error("Axis is not idle at 0");
    }
}

void Session::start_log(bool log_input) {
    frames.clear();
    events.clear();
    reader_error_ = nullptr;
    const int selected[axis_count] = {0, 1, 2};
    AxisSelection axes(axis_count, selected);
    MemoryLogOptions options;
    check(log.OpenMemoryLogBuffer(channel), "OpenMemoryLogBuffer");
    log_open_ = true;
    check(log.SetMemoryLog(channel, &axes, &options), "SetMemoryLog");
    IOAddress output(0, 0, 8);  // Address, bit, size in bits.
    IOAddress input(0, 0, 8);
    check(log.SetMemoryIOLog(channel, log_input ? &input : nullptr, log_input ? 1 : 0, &output, 1), "SetMemoryIOLog");
    check(log.StartMemoryLog(channel), "StartMemoryLog");
    recording_ = true;
    reading_ = true;
    reader_ = std::thread([this] {
        try {
            auto data = std::make_unique<MemoryLogData>();
            bool last = false;
            while (!last) {
                last = !reading_;
                do {
                    check(log.GetMemoryLogData(channel, data.get()), "GetMemoryLogData");
                    if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                    frames.insert(frames.end(), data->logData, data->logData + data->count);
                } while (data->count == constants::maxMemLogDataSize);
                std::this_thread::sleep_for(10ms);
            }
        } catch (...) {
            reader_error_ = std::current_exception();
        }
    });
    std::this_thread::sleep_for(30ms);
}

void Session::stop_log() {
    reading_ = false;
    if (reader_.joinable()) reader_.join();
    if (recording_) check(log.StopMemoryLog(channel), "StopMemoryLog");
    recording_ = false;
    std::this_thread::sleep_for(20ms);
    if (log_open_) check(log.CloseMemoryLogBuffer(channel), "CloseMemoryLogBuffer");
    log_open_ = false;
    if (reader_error_) std::rethrow_exception(reader_error_);
}

void Session::record(const std::function<void(Session&)>& experiment, bool log_input) {
    reset();
    start_log(log_input);
    try {
        experiment(*this);
        settle();
        std::this_thread::sleep_for(40ms);
    } catch (...) {
        try { stop_log(); } catch (...) {}
        throw;
    }
    stop_log();
}

int Session::call(const std::string& name, const std::function<int()>& api_call) {
    const auto before = status().cycleCounter[0];
    const int result = api_call();
    const auto after = status().cycleCounter[0];
    events.emplace(before, "before " + name);
    events.emplace(after, "after " + name + "=" + std::to_string(result));
    std::cout << "  " << name << " -> " << result << '\n';
    return result;
}

void Session::note(const std::string& text) {
    events.emplace(status().cycleCounter[0], "read " + text);
    std::cout << "  " << text << '\n';
}

void Session::until(const std::string& what, const std::function<bool(const CoreMotionStatus&)>& ready) {
    const auto deadline = std::chrono::steady_clock::now() + 20s;  // Cycles can lag behind the clock on a virtual machine.
    while (std::chrono::steady_clock::now() < deadline) {
        if (ready(status())) return;
        std::this_thread::yield();
    }
    throw std::runtime_error("Timed out waiting for " + what);
}

void Session::settle() {
    auto still = std::chrono::steady_clock::now();
    const auto deadline = still + 8s;
    while (true) {
        const auto s = status();
        const auto now = std::chrono::steady_clock::now();
        for (int i = 0; i < axis_count; ++i) {
            if (std::abs(s.axesStatus[i].velocityCmd) > 1e-6) still = now;
        }
        if (now - still >= 40ms) return;  // Judged on a fresh status, even if this thread was held up.
        if (now > deadline) throw std::runtime_error("Axes did not come to rest");
        std::this_thread::sleep_for(1ms);
    }
}

void Session::write(const std::filesystem::path& output, int axes, bool log_input, bool motor) const {
    if (std::filesystem::exists(output)) throw std::runtime_error("Output exists: " + output.string());
    auto temporary = output;
    temporary += ".partial";
    std::ofstream csv(temporary);
    csv << "cycle,cycle_ms";
    for (int i = 0; i < axes; ++i) {
        for (const char* field : {"command", "feedback", "velocity", "op_state", "detail_op_state"}) csv << ",axis" << i << '_' << field;
        if (motor) csv << ",axis" << i << "_actual_velocity,axis" << i << "_torque,axis" << i << "_actual_torque";
    }
    if (log_input) csv << ",input";
    csv << ",output,event\n" << std::setprecision(12);
    std::size_t written = 0;
    for (std::size_t n = 0; n < frames.size(); ++n) {
        const auto& frame = frames[n];
        if (n && frame.cycleCounter != frames[n - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in memory log");
        csv << frame.cycleCounter << ',' << cycle_ms;
        for (int i = 0; i < axes; ++i) {
            const auto& a = frame.logAxisData[i];
            csv << ',' << a.commandPos << ',' << a.feedbackPos << ',' << a.commandVelocity << ',' << a.opState << ',' << a.detailOpState;
            if (motor) csv << ',' << a.feedbackVelocity << ',' << a.commandTrq << ',' << a.feedbackTrq;
        }
        if (log_input) csv << ',' << (static_cast<unsigned char>(frame.logIOData.input[0]) & 1);
        csv << ',' << static_cast<int>(static_cast<unsigned char>(frame.logIOData.output[0])) << ",\"";
        const auto range = events.equal_range(frame.cycleCounter);
        for (auto e = range.first; e != range.second; ++e, ++written) csv << (e == range.first ? "" : "; ") << e->second;
        csv << "\"\n";
    }
    csv.close();
    if (!csv) throw std::runtime_error("Cannot write CSV");
    if (written != events.size()) throw std::runtime_error("An event fell outside the recorded cycles");
    std::filesystem::rename(temporary, output);
}

int main(int argc, char** argv) {
    Catalog catalog;
    for (const auto add : registry()) add(catalog);
    if (argc < 4) {
        std::cerr << "Usage: motion <SDK directory> <output directory> <mode>...\nModes:";
        for (const auto& [name, _] : catalog) std::cerr << ' ' << name;
        std::cerr << '\n';
        return 2;
    }
    int failures = 0;
    try {
        for (int i = 3; i < argc; ++i) {
            if (!catalog.count(argv[i])) throw std::runtime_error(std::string("Unknown mode: ") + argv[i]);
        }
        const std::filesystem::path directory = argv[2];
        for (int i = 3; i < argc; ++i) {
            const auto& prepare = catalog.at(argv[i]).prepare;
            if (prepare) prepare(directory);
        }
        std::filesystem::create_directories(directory);
        auto session = std::make_unique<Session>();
        session->open(std::filesystem::absolute(argv[1]));
        for (int i = 3; i < argc; ++i) {
            const auto& experiment = catalog.at(argv[i]);
            std::cout << argv[i] << std::endl;
            try {
                session->record(experiment.run, experiment.log_input);
                session->write(directory / (std::string(argv[i]) + ".csv"), experiment.axes, experiment.log_input, experiment.motor);
            } catch (const std::exception& e) {
                std::cout << "  FAILED: " << e.what() << std::endl;
                ++failures;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return failures ? 1 : 0;
}
