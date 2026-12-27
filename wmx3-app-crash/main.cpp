// What does an axis do when the application that started its move dies?
// The recorder process keeps the memory log. A child process starts the move and then ends in the chosen way.
// Linux only: the ways to end use POSIX signals.
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <EventApi.h>
#include <LogApi.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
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
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr unsigned timeout_ms = 5000;
constexpr double target = 2000, end_position = 500;

struct Mode {
    std::string event;   // Engine event that stops the axis: none, close or timeout.
    // kill, close, throw, freeze (every thread stops), hang (only the main thread stops),
    // resume (hang for 300 ms, then try to move again) or lose-monitor (the monitoring process is killed instead).
    std::string ending;
    unsigned watchdog;   // Milliseconds.
    std::string guard = "";  // Application code that stops the axis: catch, thread or process.
};
const std::map<std::string, Mode> modes = {
    {"no-event-kill", {"none", "kill", 1000}},
    {"close-event-close", {"close", "close", 1000}},
    {"close-event-kill", {"close", "kill", 1000}},
    {"timeout-event-kill", {"timeout", "kill", 1000}},
    {"timeout-event-kill-2000", {"timeout", "kill", 2000}},
    {"timeout-event-freeze", {"timeout", "freeze", 1000}},
    {"timeout-event-hang", {"timeout", "hang", 1000}},
    {"uncaught-throw", {"none", "throw", 1000}},
    {"catch-throw", {"none", "throw", 1000, "catch"}},
    {"thread-hang", {"none", "hang", 1000, "thread"}},
    {"process-kill", {"none", "kill", 1000, "process"}},
    {"process-hang", {"none", "hang", 1000, "process"}},
    {"process-resume", {"none", "resume", 1000, "process"}},
    {"monitor-lost", {"none", "lose-monitor", 1000, "process"}},
};

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void connect(WMX3Api& api, const std::string& sdk) {
    // CreateDevice can fail while a previous engine is still quitting.
    for (int attempt = 1;; ++attempt) {
        const int code = api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, timeout_ms);
        if (code == 0) break;
        if (attempt == 5) check(code, "CreateDevice");
        std::this_thread::sleep_for(1s);
    }
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    int platforms = 0;
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type != ModuleType::Platform) continue;
        if (modules.modules[i].id != ModuleId::SimuPlatform) throw std::runtime_error("Only the simulation platform is supported");
        ++platforms;
    }
    if (platforms != 1) throw std::runtime_error("Expected exactly one simulation platform");
}

// The article shows this function.
void stop_axis_when_app_is_lost(WMX3Api& api, EventControl& events, int axis) {
    int device = 0;
    check(api.GetDeviceID(&device), "GetDeviceID");

    EventApiEventInput lost;
    lost.inputFunction = EventApiEventInput::DeviceTimeoutEvent;
    lost.input.deviceTimeoutEvent.deviceId = device;

    CoreMotionEventOutput stop;
    stop.outputFunction = CoreMotionEventOutput::StopSingleAxis;
    stop.output.stopSingleAxis.axis = axis;

    EventOption option;
    option.enable = true;
    int id = 0;
    check(events.SetEvent(&id, &lost, &stop, &option), "SetEvent");
}

void stop_axis_when_device_closes(WMX3Api& api, EventControl& events, int axis) {
    int device = 0;
    check(api.GetDeviceID(&device), "GetDeviceID");
    EventApiEventInput closed;
    closed.inputFunction = EventApiEventInput::DeviceCloseEvent;
    closed.input.deviceCloseEvent.deviceId = device;
    CoreMotionEventOutput stop;
    stop.outputFunction = CoreMotionEventOutput::StopSingleAxis;
    stop.output.stopSingleAxis.axis = axis;
    EventOption option;
    option.enable = true;
    int id = 0;
    check(events.SetEvent(&id, &closed, &stop, &option), "SetEvent");
}

double position(CoreMotion& core, long long* cycle = nullptr) {
    CoreMotionStatus s;
    check(core.GetStatus(&s), "GetStatus");
    if (cycle) *cycle = s.cycleCounter[0];
    return s.axesStatus[0].posCmd;
}

constexpr int silence_ms = 100;  // The guards stop the axis when the main loop has been silent this long.

void stop_now(CoreMotion& core) {
    const int code = core.motion->Stop(0);
    if (code != 0) std::cerr << "Stop: WMX3 error " << code << std::endl;
}

// Guard 1: a thread of the application watches the main loop. It shares the fate of the process.
struct WatchThread {
    WMX3Api api;  // The manual asks for one connection per thread.
    CoreMotion core{&api};
    std::atomic<Clock::time_point> last{Clock::now()};
    std::atomic<bool> running{true}, tripped{false};
    std::thread thread;
    explicit WatchThread(const std::string& sdk) {
        connect(api, sdk);
        last = Clock::now();
        thread = std::thread([this] {
            while (running) {
                if (Clock::now() - last.load() > std::chrono::milliseconds(silence_ms)) {
                    tripped = true;
                    stop_now(core);
                    return;
                }
                std::this_thread::sleep_for(5ms);
            }
        });
    }
    ~WatchThread() { running = false; thread.join(); api.CloseDevice(); }
    // Called on every pass of the main loop, before any motion command.
    void beat() {
        if (tripped) throw std::runtime_error("The watch thread stopped the axis");
        last = Clock::now();
    }
};

// Guard 2: another process, with its own connection, reads a heartbeat from a pipe.
// False when nothing arrives in time, or when the pipe closed because the application ended.
bool beat_arrives(int heartbeat, int wait_ms) {
    pollfd fd{heartbeat, POLLIN, 0};
    char buffer[256];
    int changed;
    do changed = poll(&fd, 1, wait_ms);
    while (changed < 0 && errno == EINTR);
    return changed > 0 && read(heartbeat, buffer, sizeof buffer) > 0;
}

int monitor(const std::string& sdk, int heartbeat, int ready) {
    WMX3Api api;
    CoreMotion core(&api);
    connect(api, sdk);
    if (!beat_arrives(heartbeat, -1)) return 1;  // The first beat may take any time: nothing moves yet.
    if (write(ready, "r", 1) != 1) return 1;
    while (beat_arrives(heartbeat, silence_ms)) {}
    stop_now(core);
    api.CloseDevice();
    return 0;  // Ending closes the pipe, which tells an application that recovers.
}

struct Monitor {
    pid_t pid;
    int heartbeat;
    explicit Monitor(const std::string& sdk) {
        int beats[2], ready[2];
        // Close-on-exec: if another process kept the write end, the pipe would not close with the application.
        // Non-blocking: a monitor that no longer reads must not block the main loop.
        if (pipe2(beats, O_CLOEXEC | O_NONBLOCK) || pipe2(ready, O_CLOEXEC)) throw std::runtime_error("pipe");
        pid = fork();
        if (pid == 0) {
            fcntl(beats[0], F_SETFD, 0);
            fcntl(ready[1], F_SETFD, 0);
            execl("/proc/self/exe", "app_crash", sdk.c_str(), "monitor", std::to_string(beats[0]).c_str(), std::to_string(ready[1]).c_str(), nullptr);
            _exit(127);
        }
        close(beats[0]);
        close(ready[1]);
        heartbeat = beats[1];
        beat();
        char byte;
        const bool answered = read(ready[0], &byte, 1) == 1;
        close(ready[0]);
        if (!answered) throw std::runtime_error("The monitor did not start");
    }
    // Called on every pass of the main loop, before any motion command.
    void beat() {
        if (write(heartbeat, "h", 1) != 1) throw std::runtime_error("The monitor is gone");
    }
};

// Child process: start the move, then end at position 500.
int application(const std::string& sdk, const Mode& mode, int report, bool first, bool quit = false, bool spare = false) {
    // The engine rejects the event for device 0, the ID of the first connection. A spare connection can take it.
    WMX3Api spare_api;
    if (spare) connect(spare_api, sdk);
    WMX3Api api;
    CoreMotion core(&api);
    EventControl events(&api);
    connect(api, sdk);
    if (first) {
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        check(core.axisControl->SetServoOn(0, true, timeout_ms), "Servo on");
    }
    if (quit) check(api.AutoQuitWithoutActiveDev(true), "AutoQuitWithoutActiveDev");
    signal(SIGPIPE, SIG_IGN);  // Report a lost monitor as an error of write() instead of ending here.
    if (mode.watchdog) check(api.SetWatchdog(mode.watchdog), "SetWatchdog");
    if (mode.event == "timeout") stop_axis_when_app_is_lost(api, events, 0);
    if (mode.event == "close") stop_axis_when_device_closes(api, events, 0);
    fcntl(report, F_SETFD, FD_CLOEXEC);
    std::unique_ptr<Monitor> watcher;
    if (mode.guard == "process") watcher = std::make_unique<Monitor>(sdk);
    std::unique_ptr<WatchThread> watch;
    if (mode.guard == "thread") watch = std::make_unique<WatchThread>(sdk);
    Motion::PosCommand move(0, target, Profile::SetupTrapezoidal(500, 5000, 5000));
    check(core.motion->StartPos(&move), "StartPos");

    long long message[2];  // Device ID and the cycle read just before the end.
    int device = 0;
    check(api.GetDeviceID(&device), "GetDeviceID");
    message[0] = device;
    const auto beat = [&] {
        if (watch) watch->beat();
        if (watcher) watcher->beat();
    };
    const auto main_loop = [&] {
        while (position(core, &message[1]) < end_position) {
            beat();
            std::this_thread::sleep_for(1ms);
        }
        if (write(report, message, sizeof message) != sizeof message) throw std::runtime_error("The recorder ended");
        if (mode.ending == "throw") throw std::runtime_error("Something went wrong");
        if (mode.ending == "lose-monitor") {
            kill(watcher->pid, SIGKILL);
            while (true) {
                beat();
                std::this_thread::sleep_for(1ms);
            }
        }
        if (mode.ending == "resume") {
            std::this_thread::sleep_for(300ms);
            beat();
            check(core.motion->StartPos(&move), "StartPos after resuming");  // Must not be reached.
        }
        if (mode.ending == "kill") raise(SIGKILL);
        if (mode.ending == "freeze") raise(SIGSTOP);
        if (mode.ending == "hang") while (true) pause();
    };
    if (!mode.guard.empty()) {
        try {
            main_loop();
        } catch (...) {
            stop_now(core);
            core.motion->Wait(0);
            return 1;
        }
    }
    main_loop();

    check(api.CloseDevice(), "CloseDevice");
    return 0;
}

struct Child {
    pid_t pid;
    int report;
    Child(const char* sdk, const char* name, const char* role) {
        int ends[2];
        if (pipe(ends)) throw std::runtime_error("pipe");
        pid = fork();
        if (pid == 0) {
            close(ends[0]);
            // A forked copy must not share the parent's device, so start the program afresh.
            execl("/proc/self/exe", "app_crash", sdk, role, name, std::to_string(ends[1]).c_str(), nullptr);
            _exit(127);
        }
        close(ends[1]);
        report = ends[0];
    }
    void end() {
        if (pid <= 0) return;
        kill(pid, SIGKILL);
        waitpid(pid, nullptr, 0);
        pid = 0;
    }
    ~Child() { end(); close(report); }
};

void move_home(CoreMotion& core) {
    core.motion->Stop(0);
    check(core.motion->Wait(0), "Wait");
    Motion::PosCommand home(0, 0, Profile::SetupTrapezoidal(20000, 200000, 200000));
    check(core.motion->StartPos(&home), "Return to 0");
    check(core.motion->Wait(0), "Wait");
}

void record(WMX3Api& api, CoreMotion& core, EventControl& events, const std::string& sdk, const std::string& name,
            const std::filesystem::path& output) {
    if (std::filesystem::exists(output)) throw std::runtime_error("Output exists: " + output.string());
    events.ClearAllEvent();
    move_home(core);

    Log log(&api);
    const int selected[] = {0};
    AxisSelection axes(1, selected);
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
    check(log.StartMemoryLog(0), "StartMemoryLog");

    std::vector<MemoryLogDatas> frames;
    std::map<long long, unsigned> silent;  // Cycle -> milliseconds since the engine last heard from the application.
    auto data = std::make_unique<MemoryLogData>();
    auto devices = std::make_unique<DevicesInfoA>();
    Child child(sdk.c_str(), name.c_str(), "application");
    long long message[2] = {-1, -1};
    std::thread wait_for_end([&] {
        if (read(child.report, message, sizeof message) != sizeof message) message[0] = -2;
    });
    struct Joiner {  // Also when recording fails.
        Child& child;
        std::thread& thread;
        ~Joiner() { child.end(); if (thread.joinable()) thread.join(); }
    } joiner{child, wait_for_end};
    bool moved = false;
    auto still = Clock::now();
    const auto deadline = still + 12s;
    std::vector<std::pair<long long, std::vector<DeviceInfoA>>> samples;
    while (Clock::now() < deadline) {
        do {
            check(log.GetMemoryLogData(0, data.get()), "GetMemoryLogData");
            if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
            frames.insert(frames.end(), data->logData, data->logData + data->count);
        } while (data->count == constants::maxMemLogDataSize);
        long long cycle = 0;
        const double now_at = position(core, &cycle);
        check(api.GetAllDevices(devices.get()), "GetAllDevices");
        samples.push_back({cycle, {devices->devices, devices->devices + devices->count}});
        const bool moving = !frames.empty() && std::abs(frames.back().logAxisData[0].commandVelocity) > 1e-6;
        if (moving || !moved) still = Clock::now();
        moved = moved || (moving && now_at > 1);
        if (Clock::now() - still > 300ms) break;
        std::this_thread::sleep_for(5ms);
    }
    child.end();
    wait_for_end.join();
    if (message[0] < 0) throw std::runtime_error("The application failed before the end point");
    for (const auto& [cycle, list] : samples) {
        for (const auto& d : list) if (d.id == message[0]) silent[cycle] = d.watchdogCount;
    }

    CoreMotionStatus s;
    check(core.GetStatus(&s), "GetStatus");
    auto temporary = output;
    temporary += ".partial";
    std::ofstream csv(temporary);
    csv << "cycle,cycle_ms,axis0_command,axis0_feedback,axis0_velocity,axis0_op_state,silent_ms,event\n" << std::setprecision(12);
    double end_at = NAN, brake_at = NAN;
    long long brake_cycle = 0;
    for (std::size_t n = 0; n < frames.size(); ++n) {
        const auto& f = frames[n];
        const auto& a = f.logAxisData[0];
        if (n && f.cycleCounter != frames[n - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in memory log");
        const bool end = f.cycleCounter == message[1];
        if (end) end_at = a.commandPos;
        if (!std::isnan(end_at) && !brake_cycle && a.commandVelocity < 499.999) { brake_cycle = f.cycleCounter; brake_at = a.commandPos; }
        csv << f.cycleCounter << ',' << s.cycleTimeMilliseconds[0] << ',' << a.commandPos << ',' << a.feedbackPos << ','
            << a.commandVelocity << ',' << a.opState << ',';
        if (silent.count(f.cycleCounter)) csv << silent[f.cycleCounter];
        csv << ',' << (end ? modes.at(name).ending : "") << '\n';
    }
    csv.close();
    if (!csv || std::isnan(end_at) || !brake_cycle) throw std::runtime_error("Incomplete recording");
    std::filesystem::rename(temporary, output);
    std::cout << output.filename().string() << ": ended at " << end_at << ", braking from " << brake_at << " after "
              << (brake_cycle - message[1]) * s.cycleTimeMilliseconds[0] << " ms, stopped at " << frames.back().logAxisData[0].commandPos << std::endl;
}

bool engine_running() {
    for (const auto& entry : std::filesystem::directory_iterator("/proc")) {
        std::ifstream file(entry.path() / "cmdline");  // Empty once the process has ended.
        std::string name;
        if (std::getline(file, name, '\0') && std::filesystem::path(name).filename() == "wmx3_engine") return true;
    }
    return false;
}

// The application is the only connected program. Does the engine survive, and where is the axis afterwards?
void alone(const std::string& sdk, const std::string& setting) {
    if (engine_running()) throw std::runtime_error("The engine is already running");
    Child child(sdk.c_str(), setting.c_str(), "alone");
    long long message[2];
    if (read(child.report, message, sizeof message) != sizeof message) throw std::runtime_error("The application failed");
    const auto start = Clock::now();
    while (engine_running() && Clock::now() - start < 20s) std::this_thread::sleep_for(5ms);
    const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
    std::cout << "alone " << setting << ": engine " << (engine_running() ? "still running after " : "gone after ") << seconds << " s";
    if (engine_running()) {
        WMX3Api api;
        CoreMotion core(&api);
        EventControl events(&api);
        connect(api, sdk);
        AllEventID ids;
        check(events.GetAllEventID(&ids), "GetAllEventID");
        std::cout << ", axis at " << position(core) << ", events left " << ids.count;
        events.ClearAllEvent();
        core.axisControl->SetServoOn(0, false, timeout_ms);
        api.StopCommunication(timeout_ms);
        api.CloseDevice();
    }
    std::cout << std::endl;
}

int main(int argc, char** argv) {
    try {
        if (argc >= 5 && std::string(argv[2]) == "monitor") return monitor(argv[1], std::atoi(argv[3]), std::atoi(argv[4]));
        if (argc >= 5 && std::string(argv[2]) == "application" && modes.at(argv[3]).ending == "throw") {
            // Outside any handler, so that an uncaught exception really ends the process.
            struct Leave { static int run(char** v) noexcept { return application(v[1], modes.at(v[3]), std::atoi(v[4]), false); } };
            return Leave::run(argv);
        }
        if (argc >= 5 && std::string(argv[2]) == "application") return application(argv[1], modes.at(argv[3]), std::atoi(argv[4]), false);
        if (argc >= 5 && std::string(argv[2]) == "alone") {
            const std::string setting = argv[3];
            const auto has = [&](const char* word) { return setting.find(word) != std::string::npos; };
            return application(argv[1], {has("event") ? "timeout" : "none", "kill", unsigned(std::atoi(argv[3]))}, std::atoi(argv[4]), true, has("quit"), has("spare"));
        }
        if (argc == 4 && std::string(argv[2]) == "alone") return alone(argv[1], argv[3]), 0;
        if (argc < 4) {
            std::cerr << "Usage: app_crash <SDK directory> <output directory> <mode>[:run]...\n"
                         "       app_crash <SDK directory> alone <watchdog in ms, 0 to keep the default>[:event|:event-spare|:quit]\nModes:";
            for (const auto& [name, _] : modes) std::cerr << ' ' << name;
            std::cerr << '\n';
            return 2;
        }
        std::filesystem::create_directories(argv[2]);
        WMX3Api api;
        CoreMotion core(&api);
        EventControl events(&api);
        connect(api, argv[1]);
        struct Closer {
            WMX3Api& api; CoreMotion& core; EventControl& events; bool started = false;
            ~Closer() {
                if (started) {
                    events.ClearAllEvent();
                    core.motion->Stop(0);
                    core.motion->Wait(0);
                    core.axisControl->SetServoOn(0, false, timeout_ms);
                    api.StopCommunication(timeout_ms);
                }
                api.CloseDevice();
            }
        } closer{api, core, events};
        CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        if (s.engineState == EngineState::Communicating) throw std::runtime_error("Stop existing communication before running this sample");
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        closer.started = true;
        check(core.axisControl->SetServoOn(0, true, timeout_ms), "Servo on");
        for (int i = 3; i < argc; ++i) {
            const std::string text = argv[i];
            const auto colon = text.find(':');
            const auto name = text.substr(0, colon);
            if (!modes.count(name)) throw std::runtime_error("Unknown mode: " + name);
            const auto file = colon == std::string::npos ? name : name + "-" + text.substr(colon + 1);
            record(api, core, events, argv[1], name, std::filesystem::path(argv[2]) / (file + ".csv"));
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
