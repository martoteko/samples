// Observations behind the recording and Simulation guides on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include <CoreMotionApi.h>
#include <IOApi.h>
#include <LogApi.h>
#include <SimuApi.h>
#include <WMX3Api.h>
#include <ApiBufferApi.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace {
constexpr unsigned timeout_ms = 5000;
constexpr int sensor_byte = 0, sensor_bit = 0;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

// A log setting is applied on the next communication cycle. Until then, calls on that channel return this code.
constexpr int still_applying = ErrorCode::PrevSettingsBeingApplied;

template <class Call>
int settled(Call call) {
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    int code;
    while ((code = call()) == still_applying && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(1ms);
    return code;
}

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    IO io{&api};
    Log log{&api};
    simuApi::Simu simu{&api};
    std::string sdk;
    fs::path out;
    bool device = false, communicating = false;

    ~Session() {
        if (communicating) {
            for (int axis : {0, 1}) {
                simu.ClearAlarm(axis);
                simu.ClearServoOnFeedback(axis);
                simu.SetHomeSwitch(axis, 0);
                simu.SetLimitSwitchPositive(axis, 0);
                std::this_thread::sleep_for(10ms);
                simu.ClearHomeSwitch(axis);
                simu.ClearLimitSwitchPositive(axis);
                core.axisControl->SetServoOn(axis, false, timeout_ms);
            }
            simu.SetInByte(sensor_byte, 0);
            std::this_thread::sleep_for(10ms);
            simu.ClearInByte(sensor_byte);
            api.StopCommunication(timeout_ms);
        }
        if (device) api.CloseDevice();
    }

    void open() {
        check(api.CreateDevice(sdk.c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice");
        device = true;
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        for (int i = 0; i < modules.numOfModule; ++i) {
            const auto& m = modules.modules[i];
            if (m.type == ModuleType::Platform && m.id != ModuleId::SimuPlatform)
                throw std::runtime_error("Only Simulation is supported");
        }
        if (status().engineState == EngineState::Communicating)
            throw std::runtime_error("Found an existing communication session");
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        communicating = true;
    }

    CoreMotionStatus status() {
        CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s;
    }
    CoreMotionAxisStatus axis(int i = 0) { return status().axesStatus[i]; }
    long long cycle() {
        EngineStatus s;
        check(api.GetEngineStatus(&s), "GetEngineStatus");
        return s.interrupts[0].cycleCounter;
    }
    void until(const std::string& what, const std::function<bool()>& ready, std::chrono::milliseconds limit = 10s) {
        const auto deadline = std::chrono::steady_clock::now() + limit;
        while (!ready()) {
            if (std::chrono::steady_clock::now() >= deadline) throw std::runtime_error("Timed out: " + what);
            std::this_thread::sleep_for(1ms);
        }
    }
    void servo(int axis) {
        check(core.axisControl->SetServoOn(axis, true, timeout_ms), "SetServoOn");
        until("servo on", [&] { return this->axis(axis).servoOn; });
    }
    int start(double target, double velocity, int axis = 0) {
        Motion::PosCommand move(axis, target, Profile::SetupTrapezoidal(velocity, velocity * 10, velocity * 10));
        return core.motion->StartPos(&move);
    }
    void wait_idle(int axis = 0) {
        until("idle", [&] { return this->axis(axis).opState == OperationState::Idle; }, 30s);
    }
};

CoreMotionLogInput axis_input(int axes = 1) {
    CoreMotionLogInput in;
    in.axisSelection.axisCount = axes;
    for (int i = 0; i < axes; ++i) in.axisSelection.axis[i] = i;
    in.axisOptions.commandPos = in.axisOptions.feedbackPos = true;
    return in;
}

IOLogInput sensor_input() {
    IOLogInput in;
    in.inputIOAddress[0] = IOAddress(sensor_byte, sensor_bit, 1);
    in.inputSize = 1;
    return in;
}

void list_files(const fs::path& directory) {
    std::vector<fs::path> files;
    for (const auto& e : fs::directory_iterator(directory))
        if (e.is_regular_file()) files.push_back(e.path());
    std::sort(files.begin(), files.end());
    for (const auto& f : files) {
        std::ifstream in(f);
        std::string line, first, last;
        size_t lines = 0;
        while (std::getline(in, line)) {
            if (lines == 1) first = line;
            if (!line.empty()) last = line;
            ++lines;
        }
        const auto id = [](const std::string& s) { return s.substr(0, s.find_first_of(" ,\t")); };
        std::cout << "  " << f.filename().string() << " bytes=" << fs::file_size(f) << " lines=" << lines
                  << " first=" << id(first) << " last=" << id(last) << '\n';
    }
}

// ---------------------------------------------------------------- data log

const char* name(DetailLogState::T s) {
    const char* names[] = {"Idle", "WaitingForTrigger", "Running", "Pause", "Stop", "WriteFail", "BufferOverflow", "Finished"};
    return names[s];
}

DetailLogStatus file_status(Session& s, unsigned channel) {
    DetailLogStatus status;
    check(s.log.GetDetailLogStatus(channel, &status), "GetDetailLogStatus");
    return status;
}

void set_file(Session& s, unsigned channel, const fs::path& directory, const std::string& file, unsigned every,
              unsigned milliseconds) {
    auto axes = axis_input();
    auto sensor = sensor_input();
    check(s.log.SetLog(channel, &axes), "SetLog(CoreMotion)");
    check(s.log.SetLog(channel, &sensor), "SetLog(IO)");
    LogChannelOptions options;
    options.samplingTimeMilliseconds = milliseconds;
    options.samplingPeriodInCycles = every;
    options.precision = 3;
    options.delimiter[0] = ',';
    options.delimiter[1] = '\0';
    options.stopLoggingOnBufferOverflow = true;
    check(s.log.SetLogOption(channel, &options), "SetLogOption");
    LogFilePathA path;
    std::snprintf(path.dirPath, sizeof path.dirPath, "%s", directory.string().c_str());
    std::snprintf(path.fileName, sizeof path.fileName, "%s", file.c_str());
    check(s.log.SetLogFilePath(channel, &path), "SetLogFilePath");
}

void data_log(Session& s) {
    const auto dir = s.out / "data-log";
    fs::create_directory(dir);
    LogChannelOptions defaults;
    check(s.log.GetLogOption(0, &defaults), "GetLogOption");
    std::cout << "defaults time=" << defaults.samplingTimeMilliseconds << " every=" << defaults.samplingPeriodInCycles
              << " precision=" << defaults.precision << " delimiter=[" << defaults.delimiter << "] stopOnOverflow="
              << defaults.stopLoggingOnBufferOverflow << " size=" << defaults.maxLogFileSize << " count="
              << defaults.maxLogFileCount << '\n';

    // The same move on two channels: every cycle, and every tenth cycle. The sensor is on for a few cycles.
    s.servo(0);
    const std::string names[] = {"every-1.csv", "every-10.csv"};
    const unsigned periods[] = {1, 10};
    const char* header[] = {"# conveyor test"};
    for (unsigned c : {0u, 1u}) set_file(s, c, dir, names[c], periods[c], 0);
    check(s.log.SetLogHeader(0, header, 1), "SetLogHeader");
    for (unsigned c : {0u, 1u}) check(s.log.StartLog(c), "StartLog");
    s.until("running", [&] { return file_status(s, 0).state == DetailLogState::Running && file_status(s, 1).state == DetailLogState::Running; });
    check(s.start(200, 500), "StartPos");
    s.until("sensor position", [&] { return s.axis().posCmd >= 80; });
    // Three attempts leave gaps longer than ten cycles between the pulses.
    for (int i = 0; i < 3; ++i) {
        check(s.simu.SetInBit(sensor_byte, sensor_bit, 1), "SetInBit(1)");
        std::this_thread::sleep_for(3ms);
        check(s.simu.SetInBit(sensor_byte, sensor_bit, 0), "SetInBit(0)");
        std::this_thread::sleep_for(23ms);
    }
    s.wait_idle();
    const auto began = std::chrono::steady_clock::now();
    for (unsigned c : {0u, 1u}) check(s.log.StopLog(c), "StopLog");
    std::string previous;
    for (;;) {
        const auto st = file_status(s, 0);
        std::ostringstream line;
        line << name(st.state) << " collected=" << st.buffer.samplesCollected << " written=" << st.samplesWritten
             << " open=" << st.buffer.opened;
        if (line.str() != previous) {
            std::cout << "after StopLog " << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count()
                      << " ms: " << line.str() << '\n';
            previous = line.str();
        }
        if (st.state == DetailLogState::Finished) break;
        if (st.state == DetailLogState::WriteFail || st.state == DetailLogState::BufferOverflow) throw std::runtime_error("data log failed");
        if (std::chrono::steady_clock::now() - began > 5s) throw std::runtime_error("data log did not finish");
        std::this_thread::sleep_for(200us);
    }
    s.until("second file", [&] { return file_status(s, 1).state == DetailLogState::Finished; });
    list_files(dir);

    std::cout << "StartLog again without SetLog: " << s.log.StartLog(0) << '\n';
    check(s.log.ResetLog(0), "ResetLog");
    std::cout << "after ResetLog: " << name(file_status(s, 0).state) << '\n';

    // A directory that does not exist
    set_file(s, 2, dir / "missing", "log.csv", 1, 100);
    std::cout << "StartLog into a missing directory: " << s.log.StartLog(2) << '\n';
    std::this_thread::sleep_for(500ms);
    std::cout << "state 500 ms later: " << name(file_status(s, 2).state) << '\n';
    if (file_status(s, 2).state == DetailLogState::Running) s.log.StopLog(2);

    // Rotation: three files of about 20 kB each
    const auto ring = dir / "rotate";
    fs::create_directory(ring);
    set_file(s, 3, ring, "ring.csv", 1, 0);
    LogChannelOptions options;
    check(s.log.GetLogOption(3, &options), "GetLogOption");
    options.maxLogFileSize = 20000;
    options.maxLogFileCount = 3;
    options.isRotateFile = true;
    check(s.log.SetLogOption(3, &options), "SetLogOption(rotate)");
    check(s.log.StartLog(3), "StartLog(rotate)");
    std::this_thread::sleep_for(2500ms);
    check(s.log.StopLog(3), "StopLog(rotate)");
    s.until("rotation", [&] { return file_status(s, 3).state == DetailLogState::Finished; });
    const auto st = file_status(s, 3);
    std::cout << "rotate collected=" << st.buffer.samplesCollected << " written=" << st.samplesWritten << " file=" << st.logFileCount << '\n';
    list_files(ring);
}

// -------------------------------------------------------------- memory log

struct Rows {
    std::vector<long long> cycle;
    std::vector<double> position;
    std::vector<int> sensor;
    bool overflow = false;
};

struct Outputs {
    std::unique_ptr<CoreMotionLogOutput> axes = std::make_unique<CoreMotionLogOutput>();
    std::unique_ptr<IOLogOutput> io = std::make_unique<IOLogOutput>();
};

MemoryLogStatus memory_status(Session& s, unsigned channel) {
    MemoryLogStatus status;
    check(settled([&] { return s.log.GetMemoryLogStatus(channel, &status); }), "GetMemoryLogStatus");
    return status;
}

// Recording stops a few cycles after the call. Reading or starting again at once can miss the last rows
// or return CurrentlyCollectingLogData, so wait before going on.
void stop_memory(Session& s, unsigned channel) {
    check(settled([&] { return s.log.StopMemoryLog(channel); }), "StopMemoryLog");
    std::this_thread::sleep_for(10ms);
}

void set_memory(Session& s, unsigned channel, unsigned expand) {
    MemoryLogOptions options;
    options.triggerEventCount = 0;
    options.bufferExpandFactor = expand;
    check(settled([&] { return s.log.SetMemoryLogOption(channel, &options); }), "SetMemoryLogOption");
    auto axes = axis_input();
    auto sensor = sensor_input();
    check(settled([&] { return s.log.SetMemoryLog(channel, &axes); }), "SetMemoryLog(CoreMotion)");
    check(settled([&] { return s.log.SetMemoryLog(channel, &sensor); }), "SetMemoryLog(IO)");
}

void open_memory(Session& s, unsigned channel, unsigned expand) {
    check(settled([&] { return s.log.OpenMemoryLogBuffer(channel); }), "OpenMemoryLogBuffer");
    set_memory(s, channel, expand);
}

// Read both modules with one call, so every row holds values of the same cycle.
Rows read_both(Session& s, unsigned channel) {
    static Outputs out;
    LogOutput* both[] = {out.axes.get(), out.io.get()};
    Rows rows;
    do {
        check(settled([&] { return s.log.GetMemoryLogData(channel, both, 2); }), "GetMemoryLogData(both)");
        rows.overflow |= out.axes->overflowFlag;
        for (unsigned i = 0; i < out.axes->count; ++i) {
            if (out.axes->cycleCounter[i] != out.io->cycleCounter[i]) throw std::runtime_error("Cycles differ between modules");
            rows.cycle.push_back(out.axes->cycleCounter[i]);
            rows.position.push_back(out.axes->axisData[i][0].commandPos);
            rows.sensor.push_back(out.io->input[i][0]);
        }
    } while (out.axes->count);
    return rows;
}

std::string span(const Rows& r) {
    if (r.cycle.empty()) return "0 rows";
    size_t missing = 0;
    for (size_t i = 1; i < r.cycle.size(); ++i) missing += r.cycle[i] - r.cycle[i - 1] - 1;
    return std::to_string(r.cycle.size()) + " rows, first=" + std::to_string(r.cycle.front()) + " last=" +
           std::to_string(r.cycle.back()) + " missing=" + std::to_string(missing) + " overflow=" + std::to_string(r.overflow);
}

void memory_log(Session& s) {
    const auto dir = s.out / "memory-log";
    fs::create_directory(dir);
    s.servo(0);
    static Outputs out;

    // One module at a time, then both at once.
    open_memory(s, 0, 1);
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(300ms);
    std::cout << "300 ms: usageRate=" << memory_status(s, 0).usageRate << " state=" << memory_status(s, 0).logState << '\n';
    check(settled([&] { return s.log.StopMemoryLog(0); }), "StopMemoryLog");
    MemoryLogStatus stopped;
    const int status_code = s.log.GetMemoryLogStatus(0, &stopped);
    char reason[256] = "";
    Log::ErrorToString(status_code, reason, sizeof reason);
    std::cout << "GetMemoryLogStatus after StopMemoryLog: " << status_code << " (" << reason << ")" << " state=" << stopped.logState << " usageRate=" << stopped.usageRate << '\n';
    std::this_thread::sleep_for(10ms);
    unsigned axis_rows = 0, io_rows = 0;
    do {
        check(settled([&] { return s.log.GetMemoryLogData(0, out.axes.get()); }), "GetMemoryLogData(CoreMotion)");
        axis_rows += out.axes->count;
    } while (out.axes->count);
    do {
        check(settled([&] { return s.log.GetMemoryLogData(0, out.io.get()); }), "GetMemoryLogData(IO)");
        io_rows += out.io->count;
    } while (out.io->count);
    std::cout << "one module at a time: CoreMotion=" << axis_rows << " IO=" << io_rows << '\n';

    // The conveyor move, read every 50 ms, with the sensor switched while it runs
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    const double from = s.axis().posCmd;
    check(s.start(from + 200, 500), "StartPos");
    Rows all;
    bool on = false;
    const auto append = [&] {
        const auto r = read_both(s, 0);
        all.cycle.insert(all.cycle.end(), r.cycle.begin(), r.cycle.end());
        all.position.insert(all.position.end(), r.position.begin(), r.position.end());
        all.sensor.insert(all.sensor.end(), r.sensor.begin(), r.sensor.end());
        all.overflow |= r.overflow;
    };
    auto next = std::chrono::steady_clock::now() + 50ms;
    s.until("move", [&] {
        const auto a = s.axis();
        if (!on && a.posCmd >= from + 100) {
            check(s.simu.SetInBit(sensor_byte, sensor_bit, 1), "SetInBit");
            on = true;
        }
        if (std::chrono::steady_clock::now() >= next) {
            append();
            next += 50ms;
        }
        return on && a.opState == OperationState::Idle;
    });
    std::this_thread::sleep_for(20ms);
    stop_memory(s, 0);
    append();
    std::cout << "both at once: " << span(all) << '\n';
    check(s.simu.SetInBit(sensor_byte, sensor_bit, 0), "SetInBit");
    std::ofstream csv(dir / "conveyor.csv");
    csv << "cycle_counter,axis0_command,sensor\n" << std::setprecision(12);
    for (size_t i = 0; i < all.cycle.size(); ++i) csv << all.cycle[i] << ',' << all.position[i] - from << ',' << (all.sensor[i] & 1) << '\n';

    // Unread data across a restart
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(150ms);
    stop_memory(s, 0);
    std::this_thread::sleep_for(100ms);
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(150ms);
    stop_memory(s, 0);
    std::cout << "restart with unread rows: " << span(read_both(s, 0)) << '\n';

    // Who may use the channel, and what reset keeps
    Log other(&s.api);
    std::cout << "read from another Log object: " << other.GetMemoryLogData(0, out.axes.get()) << '\n';
    std::cout << "open from another Log object: " << other.OpenMemoryLogBuffer(0) << '\n';
    check(settled([&] { return s.log.ResetMemoryLog(0); }), "ResetMemoryLog");
    const int after_reset = settled([&] { return s.log.GetMemoryLogData(0, out.axes.get()); });
    std::cout << "GetMemoryLogData after ResetMemoryLog: " << after_reset << '\n';
    set_memory(s, 0, 1);  // Reset clears the selection; the buffer stays open.
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(50ms);
    stop_memory(s, 0);
    std::cout << "set again after ResetMemoryLog: " << span(read_both(s, 0)) << '\n';
    check(settled([&] { return s.log.CloseMemoryLogBuffer(0); }), "CloseMemoryLogBuffer");

    // How many unread cycles each expansion factor keeps
    unsigned channel = 1;
    for (const unsigned expand : {1u, 2u, 5u}) {
        open_memory(s, channel, expand);
        check(settled([&] { return s.log.StartMemoryLog(channel); }), "StartMemoryLog");
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const double usage = memory_status(s, channel).usageRate;
        // Wait for the overflow itself: a loaded computer can run fewer cycles than the clock suggests.
        s.until("full buffer", [&] { return memory_status(s, channel).overflowFlag; }, 30s);
        std::this_thread::sleep_for(100ms);
        const auto status = memory_status(s, channel);
        stop_memory(s, channel);
        std::cout << "expand=" << expand << " usage at 300 ms=" << usage << " at the end="
                  << status.usageRate << " flag=" << status.overflowFlag << ": " << span(read_both(s, channel)) << '\n';
        check(settled([&] { return s.log.CloseMemoryLogBuffer(channel); }), "CloseMemoryLogBuffer");
        ++channel;
    }
}

// ----------------------------------------------------------------- API log

std::string decode(const ApiLogInfo& info, std::vector<unsigned char>& raw) {
    static std::vector<char> text(131072);
    text[0] = '\0';
    int code;
    switch (info.moduleId) {
        case ModuleId::WMX3Engine: code = WMX3Api::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        case ModuleId::CoreMotion: code = CoreMotion::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        case ModuleId::IO: code = IO::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        case ModuleId::Log: code = Log::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        case ModuleId::APIBuffer: code = ApiBuffer::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        case ModuleId::SimuPlatform: code = simuApi::Simu::ApiLogToString(raw.data(), raw.size(), text.data(), text.size()); break;
        default: return "(module without a decoder here)";
    }
    return code ? "ApiLogToString error " + std::to_string(code) : text.data();
}

// Stop, then wait for the writer. The state can read Stopped while the file is still empty,
// so also wait until the file has data and has kept its size for 100 ms.
void stop_api_log(Session& s, const fs::path& directory) {
    check(s.log.StopApiLog(), "StopApiLog");
    const auto began = std::chrono::steady_clock::now();
    std::string previous;
    uintmax_t size = 0;
    auto changed = began;
    s.until("API log writer", [&] {
        ApiLogStatus status;
        check(s.log.GetApiLogStatus(&status), "GetApiLogStatus");
        if (status.state == ApiLogState::Error) throw std::runtime_error("API log writer: " + std::to_string(status.errorCode));
        uintmax_t now_size = 0;
        for (const auto& e : fs::directory_iterator(directory)) now_size += fs::file_size(e);
        const auto now = std::chrono::steady_clock::now();
        if (now_size != size) changed = now;
        size = now_size;
        std::ostringstream line;
        line << "state=" << (status.state == ApiLogState::Stopped ? "Stopped" : status.state == ApiLogState::Stopping ? "Stopping" : "Running")
             << " dataSize=" << status.dataSize << " file=" << size;
        if (line.str() != previous) {
            previous = line.str();
            std::cout << "  " << std::chrono::duration<double, std::milli>(now - began).count() << " ms after StopApiLog: " << previous << '\n';
        }
        return status.state == ApiLogState::Stopped && size > 0 && now - changed > 100ms;
    });
}

void read_api_log(Session& s, const fs::path& directory, bool print) {
    std::map<int, std::vector<unsigned>> ids;
    std::vector<unsigned char> raw(262164);
    std::ofstream csv;
    if (print) {
        csv.open(directory / "records.csv");
        csv << "timestamp_100ns,device,module,mode,log_id,type,text\n";
    }
    for (const auto& entry : fs::directory_iterator(directory)) {
        if (entry.path().extension() != ".dat") continue;
        FILE* file = nullptr;
        check(s.log.OpenApiLogFile(entry.path().string().c_str(), &file), "OpenApiLogFile");
        const auto close = [&](FILE* f) { s.log.CloseApiLogFile(f); };
        const std::unique_ptr<FILE, decltype(close)> guard(file, close);
        for (bool first = true;; first = false) {
            ApiLogInfo info;
            const int code = s.log.GetApiLogData(file, raw.data(), raw.size(), &info);
            if (code == LogErrorCode::NoMoreLogData) break;
            check(code, "GetApiLogData");
            if (info.type == ApiLogType::Command) ids[info.devId].push_back(info.logId);
            if (first && print) {
                char small[16], wrong[256];
                std::cout << "wrong module: " << (info.moduleId == ModuleId::IO ? CoreMotion::ApiLogToString(raw.data(), raw.size(), wrong, sizeof wrong)
                                                                                 : IO::ApiLogToString(raw.data(), raw.size(), wrong, sizeof wrong))
                          << ", short buffer: " << CoreMotion::ApiLogToString(raw.data(), raw.size(), small, sizeof small) << '\n';
            }
            if (!print) continue;
            const auto text = decode(info, raw);
            csv << info.timestamp << ',' << info.devId << ',' << info.moduleId << ',' << info.mode << ',' << info.logId << ','
                << (info.type == ApiLogType::Command ? "command" : "response") << ",\"" << text << "\"\n";
            char when[64];
            check(Log::TimestampToString(info.timestamp, when, sizeof when), "TimestampToString");
            std::cout << when << " ticks=" << info.timestamp % 10000000 << " device=" << info.devId << " module=" << info.moduleId << " mode=" << info.mode << " id=" << info.logId
                      << (info.type == ApiLogType::Command ? " command  " : " response ") << text.substr(0, 170) << '\n';
        }
    }
    for (const auto& [device, list] : ids) {
        size_t gaps = 0;
        for (size_t i = 1; i < list.size(); ++i) gaps += (unsigned short)(list[i] - list[i - 1] - 1);
        std::cout << "device " << device << ": commands=" << list.size() << " first id=" << list.front() << " last id=" << list.back()
                  << " skipped ids=" << gaps << '\n';
    }
}

void api_log(Session& s) {
    const auto dir = s.out / "api-log";
    fs::create_directory(dir);
    WMX3Api monitor_api;
    check(monitor_api.CreateDevice(s.sdk.c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice(monitor)");
    struct Close { WMX3Api& a; ~Close() { a.CloseDevice(); } } close{monitor_api};
    check(s.api.SetDeviceName("control"), "SetDeviceName");
    check(monitor_api.SetDeviceName("monitor"), "SetDeviceName");
    CoreMotion monitor(&monitor_api);
    ApiBuffer buffer(&s.api);

    const auto session = [&](const std::string& name, ApiLogOptions& options, const std::function<void()>& calls, bool print, unsigned size = 16777216) {
        const auto folder = dir / name;
        fs::create_directory(folder);
        std::cout << "\n[" << name << "]\n";
        check(s.log.SetApiLog((folder / "apilog.dat").string().c_str(), &options, size), "SetApiLog");
        check(s.log.StartApiLog(), "StartApiLog");
        calls();
        stop_api_log(s, folder);
        for (const auto& e : fs::directory_iterator(folder)) std::cout << e.path().filename().string() << " bytes=" << fs::file_size(e) << '\n';
        read_api_log(s, folder, print);
    };

    // The control app moves an axis. The monitor app switches its servo off in the middle.
    const auto story = [&] {
        check(s.core.axisControl->SetServoOn(0, true, timeout_ms), "SetServoOn");
        s.until("servo", [&] { return s.axis().servoOn; });
        check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
        CoreMotionStatus status;
        check(monitor.GetStatus(&status), "GetStatus");
        const double from = s.axis().posCmd;
        check(s.start(from + 100, 500), "StartPos");
        s.wait_idle();
        check(monitor.axisControl->SetServoOn(0, false), "SetServoOn(monitor)");
        s.until("servo off", [&] { return !s.axis().servoOn; });
        std::cout << "second StartPos returned " << s.start(from + 200, 500) << '\n';
    };
    ApiLogOptions all;
    std::cout << "defaults sizePerFile=" << all.sizePerFile << " moduleResp=" << all.moduleResp[ModuleId::CoreMotion] << '\n';
    all.moduleResp[ModuleId::CoreMotion] = all.moduleResp[ModuleId::IO] = true;
    session("two-devices", all, story, true);

    ApiLogOptions no_io;
    no_io.moduleExcluded[ModuleId::IO] = true;
    session("without-io", no_io, story, true);

    // A buffered command: logged when recorded, not when executed
    ApiLogOptions buffered;
    session("api-buffer", buffered, [&] {
        constexpr int channel = 0;
        check(s.core.axisControl->SetServoOn(0, true, timeout_ms), "SetServoOn");
        s.until("servo", [&] { return s.axis().servoOn; });
        check(buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
        check(buffer.StartRecordBufferChannel(channel), "StartRecordBufferChannel");
        const double from = s.axis().posCmd;
        check(s.start(from + 50, 500), "StartPos(recorded)");
        check(buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
        std::this_thread::sleep_for(200ms);
        check(buffer.Execute(channel), "Execute");
        s.until("buffered move", [&] { return s.axis().posCmd >= from + 50 && s.axis().opState == OperationState::Idle; });
        check(buffer.Halt(channel), "Halt");
        check(buffer.FreeApiBuffer(channel), "FreeApiBuffer");
    }, true);

    // The first state read after StopApiLog, and the size of the file at that moment
    std::cout << "\n[stop]\n";
    for (int i = 0; i < 10; ++i) {
        const auto folder = dir / ("stop-" + std::to_string(i));
        fs::create_directory(folder);
        ApiLogOptions plain;
        check(s.log.SetApiLog((folder / "apilog.dat").string().c_str(), &plain), "SetApiLog");
        check(s.log.StartApiLog(), "StartApiLog");
        check(s.io.SetOutBit(0, 0, i & 1), "SetOutBit");
        stop_api_log(s, folder);
    }

    // Many calls with the default buffer and with a tiny one
    for (const unsigned size : {16777216u, 2048u}) {
        ApiLogOptions plain;
        session("burst-" + std::to_string(size), plain, [&] {
            for (int i = 0; i < 2000; ++i) check(s.io.SetOutBit(0, 0, i & 1), "SetOutBit");
        }, false, size);
    }
    check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
}

// --------------------------------------------------------- flight recorder

const char* const recorder_file = "wmx_flight_recorder_ipt0.txt";

// First and last cycle, row count and the skipped ranges of one flight recorder file
std::string cycles(const fs::path& file) {
    std::ifstream in(file);
    std::string line;
    std::getline(in, line);
    long long first = 0, last = 0;
    size_t rows = 0, jitter = 0;  // jitter: a cycle number repeated or a few skipped
    std::string gaps;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const long long c = std::stoll(line);
        if (rows && c != last + 1 && c - last <= 10) ++jitter;
        else if (rows && c != last + 1) gaps += " " + std::to_string(last + 1) + "-" + std::to_string(c - 1);
        if (!rows++) first = c;
        last = c;
    }
    return "rows=" + std::to_string(rows) + " first=" + std::to_string(first) + " last=" + std::to_string(last) + " gaps:" + (gaps.empty() ? " none" : gaps) + " jitter=" + std::to_string(jitter);
}

// early_reset: call ResetFlightRecorder once before anything has triggered the recorder.
void record_flight(Session& s, bool early_reset) {
    const auto dir = s.out / (early_reset ? "flight-early-reset" : "flight-recorder");
    fs::create_directory(dir);
    Config::FlightRecorderParam p;
    check(s.core.config->GetFlightRecorderParam(&p), "GetFlightRecorderParam");
    std::cout << "current enable=" << p.enableFlightRecorder << " timestamp=" << p.flightRecorderTimeStamp << " axis0="
              << p.collectAxisFlightRecorderData[0] << " axis127=" << p.collectAxisFlightRecorderData[127] << " onAlarm="
              << p.triggerFlightRecorderOnAmpAlarm << '\n';
    auto original = p;
    std::string path = dir.string();
    check(s.core.config->SetFlightRecorderPath(path.data()), "SetFlightRecorderPath");
    p.enableFlightRecorder = p.triggerFlightRecorderOnAmpAlarm = true;
    p.flightRecorderTimeStamp = false;
    for (int i = 0; i < constants::maxAxes; ++i) p.collectAxisFlightRecorderData[i] = i < 2;
    check(s.core.config->SetFlightRecorderParam(&p), "SetFlightRecorderParam");
    if (early_reset) check(s.core.ResetFlightRecorder(), "ResetFlightRecorder");

    // The file grows after the trigger. Wait until its size stops changing.
    const auto written = [&] {
        std::this_thread::sleep_for(800ms);
        for (auto size = fs::file_size(dir / recorder_file);;) {
            std::this_thread::sleep_for(300ms);
            const auto next = fs::file_size(dir / recorder_file);
            if (next == size) break;
            std::cout << "  still writing: " << size << " -> " << next << " bytes\n";
            size = next;
        }
    };
    // Count cycles instead of time: a loaded computer can run fewer cycles than the clock suggests.
    const auto run_cycles = [&](long long count) {
        const long long target = s.cycle() + count;
        s.until("cycles", [&] { return s.cycle() >= target; }, 60s);
    };
    const auto report = [&](const std::string& what, long long at) {
        written();
        std::cout << what << " at cycle " << at << ": " << cycles(dir / recorder_file) << '\n';
    };
    const auto alarm = [&](int code) {
        const long long before = s.cycle();
        check(s.simu.SetAlarm(1, code), "SetAlarm");
        s.until("alarm", [&] { return s.axis(1).ampAlarm; });
        return before;
    };
    const auto clear = [&] {
        check(s.simu.ClearAlarm(1), "ClearAlarm");
        std::this_thread::sleep_for(20ms);
        check(s.core.axisControl->ClearAmpAlarm(1), "ClearAmpAlarm");
        s.until("alarm cleared", [&] { return !s.axis(1).ampAlarm; });
    };
    const auto trigger = [&] {
        const long long now = s.cycle();
        check(s.core.TriggerFlightRecorder(), "TriggerFlightRecorder");
        return now;
    };

    // Axis 0 keeps moving; axis 1 raises the alarm after more than 5000 cycles.
    s.servo(0);
    s.servo(1);
    const double from = s.axis().posCmd;
    check(s.start(from + 3000, 100), "StartPos(0)");
    run_cycles(early_reset ? 500 : 5500);
    report("1. alarm", alarm(0x21));
    fs::copy_file(dir / recorder_file, dir / "1-alarm.txt");
    clear();
    report("2. second alarm without reset", alarm(0x22));
    clear();
    report("3. manual trigger without reset", trigger());
    if (early_reset) {
        check(s.core.config->SetFlightRecorderParam(&original), "restore");
        return;
    }
    check(s.core.ResetFlightRecorder(), "ResetFlightRecorder");
    run_cycles(300);
    report("4. trigger 300 cycles after a reset", trigger());
    check(s.core.ResetFlightRecorder(), "ResetFlightRecorder");
    run_cycles(5200);
    report("5. trigger 5200 cycles after a reset", trigger());

    // Rows after the alarm: leave the automatic trigger off and trigger from the application later.
    p.triggerFlightRecorderOnAmpAlarm = false;
    check(s.core.config->SetFlightRecorderParam(&p), "SetFlightRecorderParam");
    check(s.core.ResetFlightRecorder(), "ResetFlightRecorder");
    run_cycles(5200);
    const long long raised = alarm(0x23);
    run_cycles(1000);
    const long long later = trigger();
    std::cout << "alarm at cycle " << raised << '\n';
    report("6. manual trigger 1000 cycles after the alarm", later);
    fs::copy_file(dir / recorder_file, dir / "6-after-alarm.txt");
    clear();

    p.flightRecorderTimeStamp = true;
    p.collectAxisFlightRecorderData[1] = false;
    check(s.core.config->SetFlightRecorderParam(&p), "SetFlightRecorderParam");
    check(s.core.ResetFlightRecorder(), "ResetFlightRecorder");
    trigger();
    std::this_thread::sleep_for(1500ms);
    std::cout << "7. with a time stamp, axis 0 only\n";
    list_files(dir);
    check(s.core.config->SetFlightRecorderParam(&original), "restore");
    check(s.core.motion->Stop(0), "Stop");
    s.wait_idle();
}

void flight_recorder(Session& s) { record_flight(s, false); }
void flight_early_reset(Session& s) { record_flight(s, true); }

// -------------------------------------------------------------- Simulation

void simulation(Session& s) {
    const auto dir = s.out / "simulation";
    fs::create_directory(dir);
    constexpr unsigned channel = 0;
    check(settled([&] { return s.log.OpenMemoryLogBuffer(channel); }), "OpenMemoryLogBuffer");
    CoreMotionLogInput in;
    in.axisSelection.axisCount = 1;
    in.axisSelection.axis[0] = 0;
    auto& o = in.axisOptions;
    o.commandPos = o.feedbackPos = o.commandVelocity = o.servoOn = o.ampAlarm = o.ampAlarmCode = o.opState = o.homeSwitch = o.homeDone = true;
    MemoryLogOptions options;
    options.bufferExpandFactor = 5;
    check(settled([&] { return s.log.SetMemoryLogOption(channel, &options); }), "SetMemoryLogOption");
    check(settled([&] { return s.log.SetMemoryLog(channel, &in); }), "SetMemoryLog");
    check(settled([&] { return s.log.StartMemoryLog(channel); }), "StartMemoryLog");
    std::ofstream steps(dir / "steps.csv");
    steps << "cycle_counter,call,return_code,servo_on,amp_alarm,alarm_code,op_state,command,home_switch,home_done,positive_limit,"
             "servo_flag,alarm_flag,home_flag,limit_flag\n" << std::setprecision(12);
    std::ofstream csv(dir / "axis0.csv");
    csv << "cycle_counter,command,feedback,velocity,servo_on,amp_alarm,alarm_code,op_state,home_switch,home_done\n" << std::setprecision(12);
    const auto drain = [&] {
        static Outputs out;
        do {
            check(settled([&] { return s.log.GetMemoryLogData(channel, out.axes.get()); }), "GetMemoryLogData");
            if (out.axes->overflowFlag) throw std::runtime_error("memory log overflow");
            for (unsigned i = 0; i < out.axes->count; ++i) {
                const auto& a = out.axes->axisData[i][0];
                csv << out.axes->cycleCounter[i] << ',' << a.commandPos << ',' << a.feedbackPos << ',' << a.commandVelocity << ',' << a.servoOn << ','
                    << a.ampAlarm << ',' << a.ampAlarmCode << ',' << a.opState << ',' << a.homeSwitch << ',' << a.homeDone << '\n';
            }
        } while (out.axes->count);
    };
    auto info = std::make_unique<simuApi::SimuMasterInfo>();
    const auto step = [&](const std::string& what, int code) {
        const auto called = s.cycle();
        std::this_thread::sleep_for(60ms);
        const auto a = s.axis();
        check(s.simu.GetMasterInfo(info.get()), "GetMasterInfo");
        const auto& g = info->axisData[0].signals;
        std::cout << std::left << std::setw(34) << what << " -> " << code << " | servo=" << a.servoOn << " alarm=" << a.ampAlarm << " code=" << a.ampAlarmCode
                  << " op=" << a.opState << " pos=" << a.posCmd << " fb=" << a.actualPos << " hs=" << a.homeSwitch << " homeDone=" << a.homeDone << " +ls=" << a.positiveLS
                  << " | flags servo=" << int(g.servoOnFeedbackFlag) << '/' << int(g.servoOnFeedback) << " alarm=" << int(g.ampAlarmFlag) << '/' << int(g.ampAlarm)
                  << " hs=" << int(g.ampHsFlg) << '/' << int(g.ampHs) << " ls=" << int(g.ampLSPFlag) << '/' << int(g.ampLSP) << '\n';
        steps << called << ",\"" << what << "\"," << code << ',' << a.servoOn << ',' << a.ampAlarm << ',' << a.ampAlarmCode << ',' << int(a.opState) << ','
              << a.posCmd << ',' << a.homeSwitch << ',' << a.homeDone << ',' << a.positiveLS << ',' << int(g.servoOnFeedbackFlag) << ','
              << int(g.ampAlarmFlag) << ',' << int(g.ampHsFlg) << ',' << int(g.ampLSPFlag) << '\n';
        drain();
    };

    // Normal response: no signal is overridden
    step("SetServoOn(1)", s.core.axisControl->SetServoOn(0, true));

    // Homing on the home switch
    Config::HomeParam home;
    check(s.core.config->GetHomeParam(0, &home), "GetHomeParam");
    const auto original_home = home;
    home.homeType = Config::HomeType::HS;
    home.homeDirection = Config::HomeDirection::Positive;
    home.homingVelocitySlow = home.homingVelocityFast = 200;
    home.homingVelocitySlowAcc = home.homingVelocitySlowDec = home.homingVelocityFastAcc = home.homingVelocityFastDec = 2000;
    check(s.core.config->SetHomeParam(0, &home), "SetHomeParam");
    const double origin = s.axis().posCmd;
    step("StartHome", s.core.home->StartHome(0));
    s.until("home position", [&] { return s.axis().posCmd - origin >= 60; });
    step("Simu::SetHomeSwitch(1)", s.simu.SetHomeSwitch(0, 1));
    s.until("home done", [&] { return s.axis().homeDone && s.axis().opState == OperationState::Idle; });
    // Clear alone stops the override but leaves the last value; write 0 first to turn the switch off.
    step("Simu::ClearHomeSwitch", s.simu.ClearHomeSwitch(0));
    step("Simu::SetHomeSwitch(0)", s.simu.SetHomeSwitch(0, 0));
    step("Simu::ClearHomeSwitch", s.simu.ClearHomeSwitch(0));

    // An amplifier alarm during a move
    step("StartPos(400)", s.start(400, 500));
    s.until("alarm position", [&] { return s.axis().posCmd >= 200; });
    step("Simu::SetAlarm(0x21)", s.simu.SetAlarm(0, 0x21));
    step("StartPos(400) in alarm", s.start(400, 500));
    step("ClearAmpAlarm", s.core.axisControl->ClearAmpAlarm(0));
    step("SetServoOn(1) in alarm", s.core.axisControl->SetServoOn(0, true));
    step("Simu::ClearAlarm", s.simu.ClearAlarm(0));
    step("ClearAmpAlarm", s.core.axisControl->ClearAmpAlarm(0));
    step("SetServoOn(1)", s.core.axisControl->SetServoOn(0, true));
    step("StartPos(400)", s.start(400, 500));
    s.wait_idle();
    step("arrived", 0);

    // Set to 0 is an override too; Clear gives the signal back to the virtual axis
    step("Simu::SetServoOnFeedback(0)", s.simu.SetServoOnFeedback(0, 0));
    step("SetServoOn(1)", s.core.axisControl->SetServoOn(0, true));
    step("Simu::ClearServoOnFeedback", s.simu.ClearServoOnFeedback(0));
    step("SetServoOn(1)", s.core.axisControl->SetServoOn(0, true));

    // A limit switch
    Config::LimitParam limit;
    check(s.core.config->GetLimitParam(0, &limit), "GetLimitParam");
    const auto original_limit = limit;
    limit.lsType = Config::LimitSwitchType::Dec;
    limit.lsDec = 5000;
    check(s.core.config->SetLimitParam(0, &limit), "SetLimitParam");
    step("StartPos(800)", s.start(800, 500));
    s.until("limit position", [&] { return s.axis().posCmd >= 500; });
    step("Simu::SetLimitSwitchPositive(1)", s.simu.SetLimitSwitchPositive(0, 1));
    std::this_thread::sleep_for(150ms);
    step("StartPos(800) on the limit", s.start(800, 500));
    step("Simu::ClearLimitSwitchPositive", s.simu.ClearLimitSwitchPositive(0));
    step("Simu::SetLimitSwitchPositive(0)", s.simu.SetLimitSwitchPositive(0, 0));
    step("Simu::ClearLimitSwitchPositive", s.simu.ClearLimitSwitchPositive(0));

    // Inputs: a value that is set stays until it is cleared
    const auto input = [&](const std::string& what, int code) {
        std::this_thread::sleep_for(20ms);
        unsigned char value = 0;
        check(s.io.GetInByte(sensor_byte, &value), "GetInByte");
        check(s.simu.GetMasterInfo(info.get()), "GetMasterInfo");
        std::cout << what << " -> " << code << " | input=" << int(value) << " flag=" << int(info->ioData.inputFlag[sensor_byte]) << '\n';
    };
    input("Simu::SetInByte(0, 5)", s.simu.SetInByte(sensor_byte, 5));
    input("Simu::SetInBit(0, 0, 0)", s.simu.SetInBit(sensor_byte, 0, 0));
    input("Simu::ClearInBit(0, 2)", s.simu.ClearInBit(sensor_byte, 2));
    input("Simu::ClearInByte(0)", s.simu.ClearInByte(sensor_byte));
    input("Simu::SetInByte(0, 0)", s.simu.SetInByte(sensor_byte, 0));
    input("Simu::ClearInByte(0)", s.simu.ClearInByte(sensor_byte));

    stop_memory(s, channel);
    drain();
    check(settled([&] { return s.log.CloseMemoryLogBuffer(channel); }), "CloseMemoryLogBuffer");
    auto h = original_home;
    auto l = original_limit;
    check(s.core.config->SetHomeParam(0, &h), "restore home");
    check(s.core.config->SetLimitParam(0, &l), "restore limit");
}
}  // namespace

int main(int argc, char** argv) {
    const std::map<std::string, void (*)(Session&)> modes = {{"data-log", data_log}, {"memory-log", memory_log}, {"api-log", api_log},
                                                           {"flight-recorder", flight_recorder}, {"flight-early-reset", flight_early_reset}, {"simulation", simulation}};
    if (argc < 4) {
        std::cerr << "Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]\nModes:";
        for (const auto& m : modes) std::cerr << ' ' << m.first;
        std::cerr << '\n';
        return 2;
    }
    std::cout << std::unitbuf;  // Keep the output of a run that is interrupted.
    try {
        Session s;
        s.sdk = fs::absolute(argv[1]).string() + '/';
        s.out = fs::absolute(argv[2]);
        for (int i = 3; i < argc; ++i)
            if (!modes.count(argv[i])) throw std::runtime_error(std::string("Unknown mode: ") + argv[i]);
        if (!fs::create_directory(s.out)) throw std::runtime_error("Use a new output directory");
        s.open();
        for (int i = 3; i < argc; ++i) {
            std::cout << "\n=== " << argv[i] << " ===\n";
            modes.at(argv[i])(s);
        }
        std::cout << "\nClosing\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
