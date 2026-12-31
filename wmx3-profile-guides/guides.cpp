// Observations behind the jerk and Advanced-S profile guide on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include <CoreMotionApi.h>
#include <LogApi.h>
#include <WMX3Api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;

namespace {
constexpr unsigned timeout_ms = 5000;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

// A log setting is applied on the next communication cycle. Until then, calls on that channel return this code.
template <class Call>
int settled(Call call) {
    const auto deadline = Clock::now() + 1s;
    int code;
    while ((code = call()) == ErrorCode::PrevSettingsBeingApplied && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    return code;
}

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    Log log{&api};
    fs::path out;

    Session(const std::string& sdk, const fs::path& out) : out(out) {
        check(api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice");
        try {
            ModulesInfoA modules;
            check(api.GetModulesInfo(&modules), "GetModulesInfo");
            for (int i = 0; i < modules.numOfModule; ++i) {
                const auto& m = modules.modules[i];
                if (m.type == ModuleType::Platform && m.id != ModuleId::SimuPlatform) throw std::runtime_error("Only Simulation is supported");
            }
            EngineStatus status;
            check(api.GetEngineStatus(&status), "GetEngineStatus");
            if (status.state == EngineState::Communicating) throw std::runtime_error("Found an existing communication session");
            check(api.StartCommunication(timeout_ms), "StartCommunication");
            check(core.axisControl->SetServoOn(0, true, timeout_ms), "SetServoOn");
            until("servo on", [&] { return axis().servoOn; });
        } catch (...) { api.CloseDevice(); throw; }
    }
    ~Session() { api.StopCommunication(timeout_ms); api.CloseDevice(); }
    CoreMotionAxisStatus axis() {
        static CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s.axesStatus[0];
    }
    void until(const std::string& what, const std::function<bool()>& ready, std::chrono::milliseconds limit = 30s) {
        const auto deadline = Clock::now() + limit;
        while (!ready()) {
            if (Clock::now() >= deadline) throw std::runtime_error("Timed out: " + what);
            std::this_thread::sleep_for(500us);
        }
    }
    void idle() { until("idle", [&] { return axis().opState == OperationState::Idle; }); }
    void home() {
        idle();
        Motion::PosCommand c(0, 0, Profile::SetupTrapezoidal(5000, 50000, 50000));
        check(core.motion->StartPos(&c), "StartPos");
        std::this_thread::sleep_for(5ms);
        idle();
        std::this_thread::sleep_for(10ms);
    }
    std::ofstream create(const std::string& name) {
        std::ofstream file(out / name);
        if (!file) throw std::runtime_error("Cannot write " + name);
        file << std::setprecision(10);
        return file;
    }
};

struct Row { double pos, vel; };

// Command position and velocity of axis 0 on every cycle, from the cycle before the start.
std::vector<Row> record(Session& s, const std::function<int()>& start, int& code, const std::function<void()>& during = {}) {
    s.home();
    CoreMotionLogInput in;
    in.axisSelection.axisCount = 1;
    in.axisSelection.axis[0] = 0;
    in.axisOptions.commandPos = in.axisOptions.commandVelocity = true;
    check(settled([&] { return s.log.OpenMemoryLogBuffer(0); }), "OpenMemoryLogBuffer");
    MemoryLogOptions options;
    options.bufferExpandFactor = 5;
    check(settled([&] { return s.log.SetMemoryLogOption(0, &options); }), "SetMemoryLogOption");
    check(settled([&] { return s.log.SetMemoryLog(0, &in); }), "SetMemoryLog");
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(20ms);
    code = start();
    if (code == 0) { if (during) during(); s.idle(); }
    std::this_thread::sleep_for(20ms);
    check(settled([&] { return s.log.StopMemoryLog(0); }), "StopMemoryLog");
    std::this_thread::sleep_for(10ms);
    std::vector<Row> rows;
    auto data = std::make_unique<CoreMotionLogOutput>();
    LogOutput* list[] = {data.get()};
    do {
        check(settled([&] { return s.log.GetMemoryLogData(0, list, 1); }), "GetMemoryLogData");
        if (data->overflowFlag) throw std::runtime_error("The memory log overflowed");
        for (unsigned i = 0; i < data->count; ++i) rows.push_back({data->axisData[i][0].commandPos, data->axisData[i][0].commandVelocity});
    } while (data->count);
    check(settled([&] { return s.log.CloseMemoryLogBuffer(0); }), "CloseMemoryLogBuffer");
    size_t first = 0, last = rows.size();
    while (first + 1 < rows.size() && rows[first + 1].vel == 0) ++first;
    while (last > first + 1 && rows[last - 1].vel == 0) --last;
    if (last < rows.size()) ++last;
    return {rows.begin() + first, rows.begin() + last};
}

void jerk(Session& s) {
    using P = Profile;
    std::cout << "jerk\n";
    auto trace = s.create("jerk-trace.csv");
    trace << "case,ms,position,velocity,acceleration\n";
    auto table = s.create("jerk-summary.csv");
    table << "case,total_ms,speed_up_ms,peak_velocity,peak_acceleration,peak_deceleration,peak_jerk\n";
    // Acceleration and jerk are differences between cycles.
    auto run = [&](const std::string& name, const P& profile, double distance = 1000, bool save = false, const std::function<void()>& during = {}) {
        Motion::PosCommand c(0, distance, profile);
        int code;
        const auto rows = record(s, [&] { return s.core.motion->StartPos(&c); }, code, during);
        std::cout << "  " << std::left << std::setw(34) << name << " -> " << code;
        if (code == 0 && rows.size() > 3) {
            double top = 0, acc = 0, dec = 0, jerk = 0, before = 0; size_t at = 0;
            for (auto& r : rows) top = std::max(top, r.vel);
            for (size_t i = 1; i < rows.size(); ++i) {
                const double a = (rows[i].vel - rows[i - 1].vel) * 1000;
                acc = std::max(acc, a); dec = std::max(dec, -a); jerk = std::max(jerk, std::abs(a - before) * 1000); before = a;
                if (!at && rows[i].vel >= top * .9999) at = i;
                if (save && i <= 320) trace << name << ',' << i << ',' << rows[i].pos << ',' << rows[i].vel << ',' << a << '\n';
            }
            std::cout << " total " << rows.size() - 1 << ", to top " << at << ", v " << std::setprecision(8) << top << ", a " << acc << ", d " << dec << ", j " << jerk << ", end " << rows.back().pos;
            table << name << ',' << rows.size() - 1 << ',' << at << ',' << top << ',' << acc << ',' << dec << ',' << jerk << '\n';
        }
        std::cout << '\n';
        return code;
    };
    const double v = 1000, a = 10000, j = 400000;
    std::cout << " ratio and Advanced-S\n";
    for (double r : {0., .25, .5, .75, 1.}) run("JerkRatio " + std::to_string(r).substr(0, 4), P::SetupJerkRatio(v, a, a, r, r), 1000, r == 0 || r == .5 || r == 1);
    for (double r : {0., .25, .5, .75, 1.}) run("AdvancedS " + std::to_string(r).substr(0, 4), P::SetupAdvancedS(v, a, a, r, r), 1000, r == 0 || r == .5 || r == 1);
    run("SCurve", P::SetupSCurve(v, a, a));
    run("TimeAccJerkRatio 100 ms 0.5", P::SetupTimeAccJerkRatio(v, 100, 100, .5, .5));
    run("TimeAccAdvancedS 100 ms 0.5", P::SetupTimeAccAdvancedS(v, 100, 100, .5, .5));
    std::cout << " limits: acceleration 10000, jerk 400000\n";
    run("JerkLimited", P::SetupJerkLimited(v, a, a, j, j), 1000, true);
    run("JerkLimitedSCurve", P::SetupJerkLimitedSCurve(v, a, a, j, j), 1000, true);
    run("JerkLimitedAdvancedS", P::SetupJerkLimitedAdvancedS(v, a, a, j, j), 1000, true);
    run("JerkLimitedSinusoidalJerk", P::SetupJerkLimitedSinusoidalJerk(v, a, a, j, j), 1000, true);
    run("Trapezoidal", P::SetupTrapezoidal(v, a, a));
    std::cout << " lower jerk\n";
    for (double jerk : {50000., 100000., 200000., 1000000., 10000000.}) run("JerkLimited j " + std::to_string(int(jerk)), P::SetupJerkLimited(v, a, a, jerk, jerk));
    for (double jerk : {50000., 200000.}) { run("JerkLimitedSCurve j " + std::to_string(int(jerk)), P::SetupJerkLimitedSCurve(v, a, a, jerk, jerk)); run("JerkLimitedAdvancedS j " + std::to_string(int(jerk)), P::SetupJerkLimitedAdvancedS(v, a, a, jerk, jerk)); run("JerkLimitedSinusoidalJerk j " + std::to_string(int(jerk)), P::SetupJerkLimitedSinusoidalJerk(v, a, a, jerk, jerk)); }
    std::cout << " softer stop only\n";
    run("Soft stop", P::SetupJerkLimited(v, a, a, 1000000, 200000));
    run("JerkRatio 0 and 1", P::SetupJerkRatio(v, a, a, 0, 1));
    std::cout << " short moves\n";
    for (double d : {100., 20., 5.}) { run("JerkLimited d " + std::to_string(int(d)), P::SetupJerkLimited(v, a, a, j, j), d); run("JerkRatio d " + std::to_string(int(d)), P::SetupJerkRatio(v, a, a, .5, .5), d); run("AdvancedS d " + std::to_string(int(d)), P::SetupAdvancedS(v, a, a, .5, .5), d); run("Trapezoidal d " + std::to_string(int(d)), P::SetupTrapezoidal(v, a, a), d); }
    std::cout << " fixed velocity\n";
    for (double d : {1000., 1000.7, 333.3}) for (double speed : {1000., 970.}) {
        const std::string tail = " d " + std::to_string(d).substr(0, 6) + " v " + std::to_string(int(speed));
        run("JerkRatio" + tail, P::SetupJerkRatio(speed, a, a, .5, .5), d);
        run("JerkRatioFixedVelocityT" + tail, P::SetupJerkRatioFixedVelocityT(speed, a, a, .5, .5), d);
        run("JerkRatioFixedVelocityS" + tail, P::SetupJerkRatioFixedVelocityS(speed, a, a, .5, .5), d);
        run("JerkLimited" + tail, P::SetupJerkLimited(speed, a, a, j, j), d);
        run("JerkLimitedFixedVelocityT" + tail, P::SetupJerkLimitedFixedVelocityT(speed, a, a, j, j), d);
        run("JerkLimitedFixedVelocityS" + tail, P::SetupJerkLimitedFixedVelocityS(speed, a, a, j, j), d);
    }
    std::cout << " invalid values\n";
    run("ratio 1.5", P::SetupJerkRatio(v, a, a, 1.5, .5));
    run("ratio -0.5", P::SetupJerkRatio(v, a, a, -.5, .5));
    run("AdvancedS ratio 1.5", P::SetupAdvancedS(v, a, a, 1.5, .5));
    run("jerk 0", P::SetupJerkLimited(v, a, a, 0, j));
    run("jerk -1", P::SetupJerkLimited(v, a, a, -1, j));
    run("jerk 1e12", P::SetupJerkLimited(v, a, a, 1e12, j));
    run("acceleration 0", P::SetupJerkLimited(v, 0, a, j, j));
    std::cout << " stopping while speeding up, at velocity 500\n";
    auto stop = [&] { s.until("v 500", [&] { return s.axis().velocityCmd >= 500; }); check(s.core.motion->Stop(0), "Stop"); };
    run("Stop Trapezoidal", P::SetupTrapezoidal(v, a, a), 1000, true, stop);
    run("Stop JerkLimited 400000", P::SetupJerkLimited(v, a, a, j, j), 1000, true, stop);
    run("Stop JerkLimited 100000", P::SetupJerkLimited(v, a, a, 100000, 100000), 1000, true, stop);
    run("Stop JerkRatio 0.5", P::SetupJerkRatio(v, a, a, .5, .5), 1000, true, stop);
    run("Stop AdvancedS 0.5", P::SetupAdvancedS(v, a, a, .5, .5), 1000, true, stop);
    run("Stop JerkLimitedAdvancedS", P::SetupJerkLimitedAdvancedS(v, a, a, j, j), 1000, true, stop);
    std::cout << " defaults\n";
    const Profile d;
    std::cout << "  type " << d.type << ", acc " << d.acc << ", jerk " << d.jerkAcc << '/' << d.jerkDec << ", ratio " << d.jerkAccRatio << '/' << d.jerkDecRatio << '\n';
    s.home();
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 4) throw std::runtime_error("Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]");
        const fs::path out = argv[2];
        if (!fs::create_directories(out)) throw std::runtime_error("The output directory exists: " + out.string());
        std::cout << std::unitbuf;
        Session s(argv[1], out);
        for (int i = 3; i < argc; ++i) {
            const std::string mode = argv[i];
            if (mode == "jerk") jerk(s);
            else throw std::runtime_error("Unknown mode: " + mode);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
