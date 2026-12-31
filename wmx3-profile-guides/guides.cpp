// Observations behind the motion profile guides on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include "contact.hpp"

#include <AdvancedMotionApi.h>
#include <CoreMotionApi.h>
#include <LogApi.h>
#include <WMX3Api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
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
    // StartVel needs velocity mode. Position commands need position mode.
    void mode(AxisCommandMode::T mode) {
        idle();
        check(core.axisControl->SetAxisCommandMode(0, mode), "SetAxisCommandMode");
        until("command mode", [&] { return axis().axisCommandMode == mode; });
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

struct Row { double pos, vel, trq, actual_pos, actual_vel, actual_trq; int mode; };

// Command position, velocity, and torque of axis 0 on every cycle.
std::vector<Row> capture(Session& s, const std::function<int()>& start, int& code, const std::function<void()>& during = {}) {
    s.home();
    CoreMotionLogInput in;
    in.axisSelection.axisCount = 1;
    in.axisSelection.axis[0] = 0;
    in.axisOptions.commandPos = in.axisOptions.commandVelocity = in.axisOptions.commandTrq = true;
    in.axisOptions.feedbackPos = in.axisOptions.feedbackVelocity = in.axisOptions.feedbackTrq = in.axisOptions.axisCommandMode = true;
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
        for (unsigned i = 0; i < data->count; ++i) {
            const auto& a = data->axisData[i][0];
            rows.push_back({a.commandPos, a.commandVelocity, a.commandTrq, a.feedbackPos, a.feedbackVelocity, a.feedbackTrq, int(a.axisCommandMode)});
        }
    } while (data->count);
    check(settled([&] { return s.log.CloseMemoryLogBuffer(0); }), "CloseMemoryLogBuffer");
    return rows;
}

// The same, from the cycle before the axis starts to the cycle after it stops.
std::vector<Row> record(Session& s, const std::function<int()>& start, int& code, const std::function<void()>& during = {}) {
    const auto rows = capture(s, start, code, during);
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

// Two-velocity, constant deceleration, and moving average profiles.
void segments(Session& s) {
    using P = Profile;
    std::cout << "segments\n";
    auto trace = s.create("segments-trace.csv");
    trace << std::setprecision(7);
    const int all = 1 << 20;
    trace << "case,ms,position,velocity,acceleration\n";
    auto table = s.create("segments-summary.csv");
    table << "case,total_ms,peak_velocity,peak_acceleration,peak_deceleration,largest_acceleration_change,end_position\n";
    auto observe = [&](const std::string& name, const std::function<int()>& start, int save = 0, const std::function<void()>& during = {}) {
        int code;
        const auto rows = record(s, start, code, during);
        std::cout << "  " << std::left << std::setw(34) << name << " -> " << code;
        if (code == 0 && rows.size() > 3) {
            double top = 0, acc = 0, dec = 0, change = 0, before = 0;
            for (size_t i = 1; i < rows.size(); ++i) {
                const double a = (rows[i].vel - rows[i - 1].vel) * 1000;
                top = std::max(top, rows[i].vel); acc = std::max(acc, a); dec = std::max(dec, -a); change = std::max(change, std::abs(a - before)); before = a;
                if (int(i) <= save) trace << name << ',' << i << ',' << rows[i].pos << ',' << rows[i].vel << ',' << a << '\n';
            }
            std::cout << " total " << rows.size() - 1 << ", v " << std::setprecision(7) << top << ", a " << acc << ", d " << dec << ", change " << change << ", end " << rows.back().pos;
            table << name << ',' << rows.size() - 1 << ',' << top << ',' << acc << ',' << dec << ',' << change << ',' << rows.back().pos << '\n';
        }
        std::cout << '\n';
        return code;
    };
    auto move = [&](const std::string& name, const P& profile, double distance = 1000, int save = 0, const std::function<void()>& during = {}) {
        return observe(name, [&] { Motion::PosCommand c(0, distance, profile); return s.core.motion->StartPos(&c); }, save, during);
    };
    const double v = 1000, a = 10000;
    auto at = [&](double position, const std::function<int()>& call) {
        return [&s, position, call] {
            s.until("position", [&] { return s.axis().posCmd >= position; });
            const int code = call();
            if (code != 0) std::cout << " [second command " << code << ']';
        };
    };
    std::cout << " two velocities: 300, then 1000\n";
    for (double d : {1000., 300., 100., 20.}) move("TwoVelocity d " + std::to_string(int(d)), P::SetupTwoVelocityTrapezoidal(300, a, a, v), d, all);
    move("Trapezoidal 1000", P::SetupTrapezoidal(v, a, a), 1000, all);
    move("Trapezoidal 300", P::SetupTrapezoidal(300, a, a));
    move("Speed override at 100", P::SetupTrapezoidal(300, a, a), 1000, all, at(100, [&] {
        Motion::PosCommand c; c.axis = 0; c.profile.velocity = v; return s.core.motion->OverrideVel(&c); }));
    move("TwoVelocitySCurve", P::SetupTwoVelocitySCurve(300, a, a, v));
    move("TwoVelocityJerkRatio 0.5", P::SetupTwoVelocityJerkRatio(300, a, a, .5, .5, v));
    move("TwoVelocity 500 then 300", P::SetupTwoVelocityTrapezoidal(500, a, a, 300));
    move("TwoVelocity 300 then 0", P::SetupTwoVelocityTrapezoidal(300, a, a, 0));
    std::cout << " a new target at position 400 while moving at 1000\n";
    auto second = [&](const std::string& name, double target, const P& profile, int save = 0) {
        move(name, P::SetupTrapezoidal(v, a, a), 3000, save, at(400, [&, target, profile] { Motion::PosCommand c(0, target, profile); return s.core.motion->StartPos(&c); }));
    };
    for (double target : {600., 800., 1200.}) {
        second("Trapezoidal to " + std::to_string(int(target)), target, P::SetupTrapezoidal(v, a, a), all);
        second("ConstantDec to " + std::to_string(int(target)), target, P::SetupConstantDec(0, 0), all);
    }
    second("ConstantDec to 420", 420, P::SetupConstantDec(0, 0));
    second("ConstantDec to 800 end 200", 800, P::SetupConstantDec(0, 200));
    move("ConstantDec from rest 1000 to 0", P::SetupConstantDec(v, 0), 500);
    move("ConstantDec from rest 0 to 0", P::SetupConstantDec(0, 0), 500, 0, [&] {
        const auto now = s.axis();
        std::this_thread::sleep_for(300ms);
        const auto later = s.axis();
        std::cout << "  [idle " << (now.opState == OperationState::Idle) << ", position " << now.posCmd << "; after 300 ms idle " << (later.opState == OperationState::Idle) << ", position " << later.posCmd << "]\n";
        if (later.opState != OperationState::Idle) check(s.core.motion->Stop(0), "Stop");
    });
    { P p = P::SetupConstantDec(0, 0); p.velocity = 400; p.acc = p.dec = a; move("ConstantDec from rest base 400", p, 500); }
    std::cout << " profiles in jog and velocity commands\n";
    for (auto& [name, profile] : std::vector<std::pair<std::string, P>>{{"Trapezoidal", P::SetupTrapezoidal(v, a, a)}, {"TwoVelocity", P::SetupTwoVelocityTrapezoidal(300, a, a, v)}, {"ConstantDec", P::SetupConstantDec(v, 0)}}) {
        s.home();
        Motion::JogCommand jog(0, profile);
        const int jogged = s.core.motion->StartJog(&jog);
        if (jogged == 0) { std::this_thread::sleep_for(50ms); s.core.motion->Stop(0); }
        s.mode(AxisCommandMode::Velocity);
        Velocity::VelCommand velocity(0, profile);
        const int run = s.core.velocity->StartVel(&velocity);
        if (run == 0) { std::this_thread::sleep_for(50ms); s.core.velocity->Stop(0); }
        s.mode(AxisCommandMode::Position);
        std::cout << "  " << std::left << std::setw(12) << name << " StartJog " << jogged << ", StartVel " << run << '\n';
    }
    std::cout << " moving average\n";
    for (double t : {0., 20., 50., 100., 150., 200.}) move("MAT " + std::to_string(int(t)), P::SetupTrapezoidalMAT(v, a, a, t), 1000, t != 20 && t != 150 ? 320 : 0);
    move("MAT 20.4", P::SetupTrapezoidalMAT(v, a, a, 20.4));
    move("MAT 20.6", P::SetupTrapezoidalMAT(v, a, a, 20.6));
    move("MAT 100 d 20", P::SetupTrapezoidalMAT(v, a, a, 100), 20);
    move("Trapezoidal d 20", P::SetupTrapezoidal(v, a, a), 20);
    move("MAT 100 start 800", P::SetupTrapezoidalMAT(v, a, a, 100, 800));
    move("MAT -1", P::SetupTrapezoidalMAT(v, a, a, -1));
    move("MAT 120001", P::SetupTrapezoidalMAT(v, a, a, 120001));
    std::cout << " stop while speeding up, at velocity 500\n";
    auto stop = [&] { s.until("v 500", [&] { return s.axis().velocityCmd >= 500; }); check(s.core.motion->Stop(0), "Stop"); };
    move("Stop MAT 50", P::SetupTrapezoidalMAT(v, a, a, 50), 1000, 0, stop);
    move("Stop JerkLimited 200000", P::SetupJerkLimited(v, a, a, 200000, 200000), 1000, 0, stop);
    std::cout << " axis setting\n";
    Config::MotionParam original;
    check(s.core.config->GetMotionParam(0, &original), "GetMotionParam");
    std::cout << "  default enabled " << original.enableGlobalMovingAverageProfileTimeMilliseconds << ", time " << original.globalMovingAverageProfileTimeMilliseconds << '\n';
    auto setting = [&](bool enable, double time) {
        Config::MotionParam p = original;
        p.enableGlobalMovingAverageProfileTimeMilliseconds = enable;
        check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
        std::cout << "  SetMovingAverageProfileTime(" << time << ") -> " << s.core.config->SetMovingAverageProfileTime(0, time);
        double read = -1;
        const int code = s.core.config->GetMovingAverageProfileTime(0, &read);
        std::cout << ", Get -> " << code << ", " << read << ", enabled " << enable << '\n';
        std::this_thread::sleep_for(10ms);
    };
    try {
        setting(false, 200);
        move("Setting 200 off: MAT 50", P::SetupTrapezoidalMAT(v, a, a, 50));
        setting(true, 200);
        move("Setting 200 on: MAT 50", P::SetupTrapezoidalMAT(v, a, a, 50));
        move("Setting 200 on: Trapezoidal", P::SetupTrapezoidal(v, a, a));
        setting(true, 0);
        move("Setting 0 on: MAT 50", P::SetupTrapezoidalMAT(v, a, a, 50));
        setting(true, 120001);
        setting(true, -1);
        // Change the setting during a move, then start another one.
        setting(true, 0);
        move("Setting changed while moving", P::SetupTrapezoidalMAT(v, a, a, 50), 1000, 0, at(300, [&] { return s.core.config->SetMovingAverageProfileTime(0, 200); }));
        move("Next move after the change", P::SetupTrapezoidalMAT(v, a, a, 50));
    } catch (...) { s.idle(); s.core.config->SetMotionParam(0, &original); throw; }
    s.idle();
    check(s.core.config->SetMotionParam(0, &original), "SetMotionParam");
    s.home();
}

// Changing a move that is already running.
struct Change {
    Session& s;
    std::ofstream trace, table;
    const double v = 1000, a = 5000;
    Change(Session& s, const std::string& name) : s(s), trace(s.create(name + "-trace.csv")), table(s.create(name + "-summary.csv")) {
        trace << std::setprecision(7) << "case,ms,position,velocity,acceleration\n";
        table << "case,second_call_code,command_position_at_call,farthest_position,end_position,total_ms,peak_velocity,peak_acceleration,peak_deceleration\n";
    }
    Profile feed() const { return Profile::SetupTrapezoidal(v, a, a); }
    // Run start, wait for the command position, and then make the second call.
    void run(const std::string& name, const std::function<int()>& start, double position, const std::function<int()>& call, bool save = false) {
        int code, second = 0;
        double at = 0;
        const auto rows = record(s, start, code, [&] {
            s.until("position", [&] { return (at = s.axis().posCmd) >= position; });
            second = call();
        });
        double top = 0, acc = 0, dec = 0, far = 0;
        for (size_t i = 1; i < rows.size(); ++i) {
            const double x = (rows[i].vel - rows[i - 1].vel) * 1000;
            top = std::max(top, rows[i].vel); acc = std::max(acc, x); dec = std::max(dec, -x); far = std::max(far, rows[i].pos);
            if (save) trace << name << ',' << i << ',' << rows[i].pos << ',' << rows[i].vel << ',' << x << '\n';
        }
        std::cout << "  " << std::left << std::setw(32) << name << " -> " << code << '/' << second << std::setprecision(6) << " at " << at << ", far " << far << ", end " << rows.back().pos
                  << ", total " << rows.size() - 1 << ", v " << top << ", a " << acc << ", d " << dec << '\n';
        table << name << ',' << second << ',' << at << ',' << far << ',' << rows.back().pos << ',' << rows.size() - 1 << ',' << top << ',' << acc << ',' << dec << '\n';
    }
    std::function<int()> move(const Profile& p, double target = 1000) {
        return [this, p, target] { Motion::PosCommand c(0, target, p); return s.core.motion->StartPos(&c); };
    }
};

void change(Session& s) {
    std::cout << "change\n";
    Change t(s, "change");
    auto& m = *s.core.motion;
    using Call = int (Motion::*)(Motion::PosCommand*);
    auto with = [&](Call call, const std::function<void(Motion::PosCommand&)>& set) {
        return [&m, call, set] { Motion::PosCommand c; c.axis = 0; set(c); return (m.*call)(&c); };
    };
    auto target = [&](double x) { return with(static_cast<Call>(&Motion::OverridePos), [=](auto& c) { c.target = x; }); };
    auto add = [&](double x) { return with(static_cast<Call>(&Motion::OverrideMov), [=](auto& c) { c.target = x; }); };
    auto velocity = [&](double x) { return with(static_cast<Call>(&Motion::OverrideVel), [=](auto& c) { c.profile.velocity = x; }); };
    auto acc = [&](double x) { return with(static_cast<Call>(&Motion::OverrideAcc), [=](auto& c) { c.profile.acc = x; }); };
    auto dec = [&](double x) { return with(static_cast<Call>(&Motion::OverrideDec), [=](auto& c) { c.profile.dec = x; }); };
    auto jacc = [&](double x) { return with(static_cast<Call>(&Motion::OverrideJerkAcc), [=](auto& c) { c.profile.jerkAcc = x; }); };
    auto jdec = [&](double x) { return with(static_cast<Call>(&Motion::OverrideJerkDec), [=](auto& c) { c.profile.jerkDec = x; }); };
    auto profile = [&](const Profile& p) { return with(static_cast<Call>(&Motion::OverrideProfile), [=](auto& c) { c.profile = p; }); };
    const auto feed = t.move(t.feed());
    const auto name = [](const std::string& text, double x) { return text + ' ' + std::to_string(int(x)); };

    std::cout << " target, called at 500\n";
    t.run("No change", feed, 500, [] { return 0; }, true);
    for (double x : {1200., 700., 550., 400.}) t.run(name("OverridePos", x), feed, 500, target(x), true);
    t.run("OverrideMov 200", feed, 500, add(200));
    t.run("OverrideMov -200", feed, 500, add(-200));
    Config::MotionParam original;
    check(s.core.config->GetMotionParam(0, &original), "GetMotionParam");
    std::cout << "  default prohibitOvertravel " << original.prohibitOvertravel << '\n';
    for (auto type : {Config::ProhibitOvertravelType::Disabled, Config::ProhibitOvertravelType::ChangeInitialVelocity}) {
        auto p = original;
        p.prohibitOvertravel = type;
        check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
        const std::string tail = type == Config::ProhibitOvertravelType::Disabled ? " Disabled" : " ChangeInitialVelocity";
        t.run("OverridePos 550" + tail, feed, 500, target(550), true);
        t.run("OverridePos 400" + tail, feed, 500, target(400));
    }
    check(s.core.config->SetMotionParam(0, &original), "SetMotionParam");

    std::cout << " when a value is used: 30 speeding up, 500 cruising, 930 slowing down\n";
    for (double at : {30., 500., 930.}) {
        const std::string tail = at == 30 ? " speeding up" : at == 500 ? " cruising" : " slowing down";
        t.run("OverrideVel 1500" + tail, feed, at, velocity(1500), true);
        t.run("OverrideVel 500" + tail, feed, at, velocity(500), true);
        t.run("OverrideAcc 10000" + tail, feed, at, acc(10000), true);
        t.run("OverrideDec 10000" + tail, feed, at, dec(10000), true);
    }
    t.run("Acc 10000 then Vel 1500", feed, 500, [&] { const int code = acc(10000)(); return code ? code : velocity(1500)(); });
    std::cout << " jerk and profile\n";
    const auto soft = t.move(Profile::SetupJerkLimited(t.v, t.a, t.a, 50000, 50000));
    t.run("JerkLimited", soft, 500, [] { return 0; });
    t.run("OverrideJerkAcc 20000 speeding up", soft, 10, jacc(20000));
    t.run("OverrideJerkDec 20000 cruising", soft, 500, jdec(20000));
    t.run("OverrideJerkDec on Trapezoidal", feed, 500, jdec(20000));
    t.run("OverrideProfile SCurve", feed, 500, profile(Profile::SetupSCurve(1500, t.a, t.a)));
    t.run("OverrideProfile partial", feed, 500, with(static_cast<Call>(&Motion::OverrideProfile), [](auto& c) { c.profile.velocity = 1500; }));
    std::cout << " velocity command\n";
    auto start = [&] { s.mode(AxisCommandMode::Velocity); Velocity::VelCommand c(0, t.feed()); return s.core.velocity->StartVel(&c); };
    auto position = [&] { s.mode(AxisCommandMode::Position); };
    auto brake = [&](const std::function<int()>& call) { return [&s, call] { const int code = call(); std::this_thread::sleep_for(700ms); s.core.velocity->Stop(0); return code; }; };
    t.run("StartVel then OverrideVel -500", start, 500, brake([&] { Velocity::VelCommand c; c.axis = 0; c.profile.velocity = -500; return s.core.velocity->OverrideVel(&c); })); position();
    t.run("StartVel then motion OverrideVel", start, 500, brake(velocity(500))); position();
    t.run("StartVel then OverridePos", start, 500, brake(target(800))); position();
    auto jog = [&] { Motion::JogCommand c(0, t.feed()); return m.StartJog(&c); };
    t.run("StartJog then OverrideVel -500", jog, 500, [&] { const int code = velocity(-500)(); std::this_thread::sleep_for(700ms); m.Stop(0); return code; });
    t.run("StartJog then OverridePos", jog, 500, [&] { const int code = target(800)(); std::this_thread::sleep_for(700ms); m.Stop(0); return code; });
    std::cout << " while Idle:";
    s.home();
    for (auto& call : {target(100), add(100), velocity(500), acc(1000), dec(1000), jacc(1000), jdec(1000), profile(t.feed())}) std::cout << ' ' << call();
    std::cout << '\n';
    s.home();
}

void superimpose(Session& s) {
    std::cout << "superimpose\n";
    Change t(s, "superimpose");
    auto& m = *s.core.motion;
    const auto feed = t.move(t.feed());
    auto add = [&](double distance, double v = 200) { return [&, distance, v] { Motion::PosCommand c(0, distance, Profile::SetupTrapezoidal(v, 5000, 5000)); return m.SuperimposeMov(&c); }; };
    auto target = [&](double x) { return [&, x] { Motion::PosCommand c; c.axis = 0; c.target = x; return m.OverridePos(&c); }; };
    // Both states change on their own, so wait until neither motion is left.
    auto finish = [&](const std::function<int()>& call, const std::function<int()>& later = {}, int wait = 0) {
        return [&s, call, later, wait] {
            int code = call();
            if (code == 0 && later) { std::this_thread::sleep_for(std::chrono::milliseconds(wait)); code = later(); }
            s.until("base idle", [&] { return s.axis().opState == OperationState::Idle; });
            const auto now = s.axis();
            std::cout << "  [Idle at " << now.posCmd << ", execSuperimposedMotion " << now.execSuperimposedMotion << ", velocity " << now.velocityCmd << "]\n";
            s.until("superimposed", [&] { return !s.axis().execSuperimposedMotion; });
            return code;
        };
    };
    t.run("Superimpose +50", feed, 400, finish(add(50)), true);
    t.run("Superimpose -50", feed, 400, finish(add(-50)), true);
    t.run("Superimpose +50 late", feed, 850, finish(add(50)), true);
    t.run("StopSuperimpose", feed, 400, finish(add(50), [&] { return m.StopSuperimpose(0); }, 100), true);
    t.run("Superimpose then OverridePos 1200", feed, 400, finish(add(50), target(1200), 100));
    t.run("Superimpose then OverrideVel 500", feed, 400, finish(add(50), [&] { Motion::PosCommand c; c.axis = 0; c.profile.velocity = 500; return m.OverrideVel(&c); }, 100));
    t.run("Superimpose then Stop", feed, 400, finish(add(50), [&] { return m.Stop(0); }, 100));
    t.run("OverrideMov +50", feed, 400, finish([&] { Motion::PosCommand c; c.axis = 0; c.target = 50; return m.OverrideMov(&c); }), true);
    t.run("StopSuperimpose without one", feed, 400, finish([&] { return m.StopSuperimpose(0); }));
    t.run("Superimpose on StartJog", [&] { Motion::JogCommand c(0, t.feed()); return m.StartJog(&c); }, 400, [&] { const int code = add(50)(); std::this_thread::sleep_for(400ms); m.Stop(0); return code; });
    t.run("Superimpose on StartVel", [&] { s.mode(AxisCommandMode::Velocity); Velocity::VelCommand c(0, t.feed()); return s.core.velocity->StartVel(&c); }, 400, [&] { const int code = add(50)(); s.core.velocity->Stop(0); return code; });
    s.mode(AxisCommandMode::Position);
    // The new target or speed counts from where the axis is, and the part of the superimposed distance that is left is added.
    t.run("Superimpose then OverridePos after it", feed, 400, finish(add(50), target(1200), 350));
    t.run("Superimpose then OverrideMov +200", feed, 400, finish(add(50), [&] { Motion::PosCommand c; c.axis = 0; c.target = 200; return m.OverrideMov(&c); }, 100));
    std::cout << " two axes in one call\n";
    check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn");
    static CoreMotionStatus both;
    auto second = [&]() -> CoreMotionAxisStatus& { check(s.core.GetStatus(&both), "GetStatus"); return both.axesStatus[1]; };
    s.until("axis 1 on", [&] { return second().servoOn; });
    for (bool moving : {true, false}) {
        auto start = [&, moving] {
            Motion::PosCommand c[2] = {{0, 1000, t.feed()}, {1, second().posCmd + 1000, t.feed()}};
            return m.StartPos(moving ? 2 : 1, c);
        };
        const double origin = second().posCmd;
        t.run(moving ? "Two axes both moving" : "Two axes one idle", start, 400, [&, origin] {
            Motion::PosCommand c[2];
            for (int i = 0; i < 2; ++i) { c[i].axis = i; c[i].target = i ? origin + 1200 : 1200; }
            const int code = m.OverridePos(2, c);
            s.until("axis 1 idle", [&] { return second().opState == OperationState::Idle; });
            return code;
        });
        std::cout << "  axis 1 moved " << second().posCmd - origin << '\n';
    }
    { Motion::PosCommand c(1, 0, t.feed()); m.StartPos(&c); std::this_thread::sleep_for(5ms); s.until("axis 1 home", [&] { return second().opState == OperationState::Idle; }); }
    s.home();
}

// A conveyor in velocity mode: run, change the speed, reverse, and stop.
void velocity(Session& s) {
    using Command = Velocity::VelCommand;
    std::cout << "velocity\n";
    auto& v = *s.core.velocity;
    const Profile belt = Profile::SetupTrapezoidal(500, 2000, 2000), timed = Profile::SetupTimeAccTrapezoidal(500, 250, 250);
    auto trace = s.create("velocity-trace.csv"), table = s.create("velocity-summary.csv");
    trace << std::setprecision(7) << "case,ms,position,velocity\n";
    table << "case,start_code,later_code,end_position,total_ms,peak_velocity,peak_acceleration,peak_deceleration,ms_of_last_slowdown,distance_of_last_slowdown\n";
    auto pause = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    auto change = [&](double speed) { Command c; c.axis = 0; c.profile.velocity = speed; return v.OverrideVel(&c); };
    auto run = [&](const std::string& name, Command c, const std::function<int()>& during, bool save = false) {
        int code, later = 0;
        const auto rows = record(s, [&] { s.mode(AxisCommandMode::Velocity); return v.StartVel(&c); }, code, [&] { later = during(); });
        s.mode(AxisCommandMode::Position);
        double top = 0, up = 0, down = 0;
        for (size_t i = 1; i < rows.size(); ++i) {
            const double x = (std::abs(rows[i].vel) - std::abs(rows[i - 1].vel)) * 1000;
            top = std::max(top, std::abs(rows[i].vel)); up = std::max(up, x); down = std::max(down, -x);
            if (save) trace << name << ',' << i << ',' << rows[i].pos << ',' << rows[i].vel << '\n';
        }
        size_t last = rows.size() - 1;
        while (last > 0 && std::abs(rows[last - 1].vel) > std::abs(rows[last].vel)) --last;
        const double length = double(rows.size() - 1 - last), distance = rows.back().pos - rows[last].pos;
        std::cout << "  " << std::left << std::setw(34) << name << " -> " << code << '/' << later << std::setprecision(6) << " end " << rows.back().pos << ", total " << rows.size() - 1 << ", v " << top
                  << ", a " << up << ", d " << down << ", last slowdown " << length << " ms " << distance << '\n';
        table << name << ',' << code << ',' << later << ',' << rows.back().pos << ',' << rows.size() - 1 << ',' << top << ',' << up << ',' << down << ',' << length << ',' << distance << '\n';
    };
    auto stop = [&] { return v.Stop(0); };

    run("Shift", Command(0, belt), [&] {
        pause(600); int code = change(800);
        pause(600); code = code ? code : change(-300);
        pause(1000); return code ? code : stop();
    }, true);
    std::cout << " run time\n";
    run("Run time 1000", Command(0, timed).SetRunTime(1000), [] { return 0; }, true);
    run("Run time 1000 slow ramps", Command(0, Profile::SetupTimeAccTrapezoidal(500, 500, 500)).SetRunTime(1000), [] { return 0; });
    run("Run time OverrideVel 800", Command(0, timed).SetRunTime(1000), [&] { pause(750); return change(800); }, true);
    run("Run time new StartVel", Command(0, timed).SetRunTime(1000), [&] { pause(750); Command c(0, timed); const int code = v.StartVel(&c); pause(1200); stop(); return code; }, true);
    run("Run time new StartVel and time", Command(0, timed).SetRunTime(1000), [&] { pause(750); auto c = Command(0, timed).SetRunTime(1000); return v.StartVel(&c); });
    run("Run time Stop", Command(0, timed).SetRunTime(1000), [&] { pause(750); return stop(); });
    for (double time : {-1., 0.}) run("Run time " + std::to_string(int(time)), Command(0, timed).SetRunTime(time), [] { return 0; });
    for (auto& [name, profile] : std::vector<std::pair<std::string, Profile>>{{"Trapezoidal", belt}, {"SCurve", Profile::SetupSCurve(500, 2000, 2000)}, {"TimeAccSCurve", Profile::SetupTimeAccSCurve(500, 250, 250)}, {"JerkLimited", Profile::SetupJerkLimited(500, 2000, 2000, 50000, 50000)}})
        run("Run time " + name, Command(0, profile).SetRunTime(200), [] { return 0; });

    std::cout << " stops from 500\n";
    Config::MotionParam original;
    check(s.core.config->GetMotionParam(0, &original), "GetMotionParam");
    std::cout << "  default quickStopDec " << original.quickStopDec << '\n';
    auto quick = original;
    quick.quickStopDec = 10000;
    check(s.core.config->SetMotionParam(0, &quick), "SetMotionParam");
    auto brake = [&](const std::string& name, Command c, const std::function<int()>& call) { run(name, c, [&] { pause(500); return call(); }, true); };
    brake("Stop", Command(0, belt), stop);
    brake("ExecQuickStop", Command(0, belt), [&] { return v.ExecQuickStop(0); });
    brake("ExecTimedStop 100", Command(0, belt), [&] { return v.ExecTimedStop(0, 100); });
    brake("OverrideVel 0", Command(0, belt), [&] { const int code = change(0); pause(500); const auto a = s.axis(); std::cout << "  [at speed " << a.velocityCmd << " opState " << a.opState << ", Velocity is " << OperationState::Velocity << "]\n"; stop(); return code; });
    brake("Stop with dec 0", Command(0, Profile::SetupTrapezoidal(500, 0, 0)), stop);
    check(s.core.config->SetMotionParam(0, &original), "SetMotionParam");

    std::cout << " new StartVel or OverrideVel\n";
    const auto gentle = Profile::SetupTrapezoidal(800, 1000, 1000);
    run("Change by OverrideVel", Command(0, belt), [&] { pause(500); Command c(0, gentle); const int code = v.OverrideVel(&c); pause(1100); stop(); return code; });
    run("Change by StartVel", Command(0, belt), [&] { pause(500); Command c(0, gentle); const int code = v.StartVel(&c); pause(1100); stop(); return code; });

    std::cout << " maximum torque limit\n";
    auto limit = [&] { double value = -1; check(s.core.config->GetMaxTrqLimit(0, &value), "GetMaxTrqLimit"); return value; };
    const double before = limit();
    std::cout << "  at the start " << before << ", supported " << s.axis().axisSupportedFunction.maxTrqLimitSupport << '\n';
    s.mode(AxisCommandMode::Velocity);
    auto limited = [&](const std::string& name, Command c) { const int code = v.StartVel(&c); pause(100); std::cout << "  " << name << ' ' << code << ": running " << limit(); v.Stop(0); pause(5); s.idle(); std::cout << ", stopped " << limit() << '\n'; };
    limited("SetMaxTrqLimit(50)", Command(0, belt).SetMaxTrqLimit(50));
    limited("no limit in the command", Command(0, belt));
    auto cleared = Command(0, belt).SetMaxTrqLimit(30).SetRunTime(100);
    std::cout << "  has " << cleared.HasMaxTrqLimit() << cleared.HasRunTime() << ' ' << cleared.GetMaxTrqLimit() << ' ' << cleared.GetRunTime();
    cleared.ClearMaxTrqLimit(); std::cout << ", ClearMaxTrqLimit " << cleared.HasMaxTrqLimit() << cleared.HasRunTime();
    cleared.ClearRunTime(); std::cout << ", ClearRunTime " << cleared.HasMaxTrqLimit() << cleared.HasRunTime();
    cleared.SetMaxTrqLimit(30).SetRunTime(100).Clear(); std::cout << ", Clear " << cleared.HasMaxTrqLimit() << cleared.HasRunTime() << " velocity " << cleared.profile.velocity << '\n';
    limited("cleared command", cleared);
    { Command c(0, belt); v.StartVel(&c); pause(100); Command o(0, belt); o.SetMaxTrqLimit(20).SetRunTime(100); const int code = v.OverrideVel(&o); pause(400); std::cout << "  OverrideVel with a limit and run time " << code << ": " << limit() << ", opState " << s.axis().opState << '\n'; v.Stop(0); pause(5); s.idle(); }
    for (double value : {0., -1., 1000., 1001., 5000.}) limited("SetMaxTrqLimit(" + std::to_string(int(value)) + ")", Command(0, belt).SetMaxTrqLimit(value));
    s.mode(AxisCommandMode::Position);
    std::cout << "  back in position mode " << limit() << '\n';
    check(s.core.config->SetMaxTrqLimit(0, before), "SetMaxTrqLimit");
    pause(20);
    std::cout << "  restored " << limit() << '\n';

    std::cout << " states and modes\n";
    Command belt0(0, belt), belt1(1, belt);
    auto velocityMode = [&](int axis) { return s.core.axisControl->SetAxisCommandMode(axis, AxisCommandMode::Velocity); };
    std::cout << "  StartVel in position mode " << v.StartVel(&belt0) << '\n';
    s.home();
    for (int i = 0; i < 3; ++i) {
        const int set = velocityMode(0), start = v.StartVel(&belt0);
        std::cout << "  mode " << set << " then StartVel at once " << start;
        pause(300);
        std::cout << ", mode while moving " << s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Position) << '\n';
        v.Stop(0); pause(5); s.idle();
        const auto a = s.axis();
        s.mode(AxisCommandMode::Position); pause(50);
        const auto b = s.axis();
        std::cout << "  position before and after leaving velocity mode " << a.posCmd << ' ' << a.actualPos << " / " << b.posCmd << ' ' << b.actualPos << '\n';
    }
    s.mode(AxisCommandMode::Velocity);
    std::cout << "  while Idle: Stop " << v.Stop(0) << ", ExecQuickStop " << v.ExecQuickStop(0) << ", ExecTimedStop " << v.ExecTimedStop(0, 100) << ", OverrideVel " << change(100) << '\n';
    for (double time : {0., -1.}) std::cout << "  ExecTimedStop(" << time << ") " << v.ExecTimedStop(0, time) << '\n';

    std::cout << " two axes\n";
    check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn");
    static CoreMotionStatus status;
    auto both = [&] { check(s.core.GetStatus(&status), "GetStatus"); return status.axesStatus; };
    s.until("axis 1 on", [&] { return both()[1].servoOn; });
    auto show = [&](const std::string& what, int code) { pause(40); auto* a = both(); std::cout << "  " << what << ' ' << code << ": velocity " << a[0].velocityCmd << ' ' << a[1].velocityCmd << '\n'; };
    auto idle = [&] { s.until("both idle", [&] { auto* a = both(); return a[0].opState == OperationState::Idle && a[1].opState == OperationState::Idle; }); };
    Command pair[] = {belt0, belt1};
    int code = v.StartVel(2, pair);
    pause(300); show("StartVel(2), axis 1 in position mode", code);
    AxisSelection axes; axes.axisCount = 2; axes.axis[0] = 0; axes.axis[1] = 1;
    check(v.StartVel(&belt0), "StartVel"); pause(300);
    code = v.Stop(&axes); pause(300); show("Stop(AxisSelection), axis 1 in position mode", code);
    idle(); check(velocityMode(1), "SetAxisCommandMode"); pause(50);
    auto start = [&] { idle(); check(v.StartVel(2, pair), "StartVel(2)"); pause(400); };
    start();
    Command speeds[2]; for (int i = 0; i < 2; ++i) { speeds[i].axis = i; speeds[i].profile.velocity = i ? -200 : 200; }
    code = v.OverrideVel(2, speeds); pause(500); show("OverrideVel(2)", code);
    code = v.ExecTimedStop(&axes, 100); show("ExecTimedStop(AxisSelection, 100)", code); start();
    Velocity::TimeCommand times[] = {{0, 100}, {1, 400}};
    code = v.ExecTimedStop(2, times); show("ExecTimedStop(2, {100, 400}) 40 ms later", code); pause(100); show("  and later", 0); start();
    code = v.ExecQuickStop(&axes); show("ExecQuickStop(AxisSelection)", code);
    idle(); check(s.core.axisControl->SetAxisCommandMode(1, AxisCommandMode::Position), "SetAxisCommandMode"); pause(20);
    { Motion::PosCommand c(1, 0, belt); s.core.motion->StartPos(&c); pause(5); idle(); }
    s.mode(AxisCommandMode::Position);
    s.home();
}

// Torque commands, their ramps, and the limits of the axis. Simulated axes have no load, so only the commands are recorded.
void torque(Session& s) {
    using Command = Torque::TrqCommand;
    std::cout << "torque\n";
    auto& t = *s.core.torque;
    auto& config = *s.core.config;
    auto trace = s.create("torque-trace.csv"), table = s.create("torque-summary.csv");
    trace << "case,ms,torque\n";
    table << "case,start_code,later_code,torque_changes_as_ms_value\n";
    auto pause = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    auto run = [&](const std::string& name, Command c, const std::function<int()>& during, bool save = false) {
        int code, later = 0;
        auto rows = capture(s, [&] { s.mode(AxisCommandMode::Torque); return t.StartTrq(&c); }, code, [&] { later = during(); t.StopTrq(0); });
        s.mode(AxisCommandMode::Position);
        size_t first = 0;
        while (first + 1 < rows.size() && rows[first + 1].trq == 0) ++first;
        rows.erase(rows.begin(), rows.begin() + first);
        std::string corners;
        for (size_t i = 0; i < rows.size(); ++i) {
            if (save) trace << name << ',' << i << ',' << rows[i].trq << '\n';
            // Report where the slope changes.
            if (i > 0 && i + 1 < rows.size() && std::abs(rows[i + 1].trq - 2 * rows[i].trq + rows[i - 1].trq) > 0.02) {
                std::ostringstream text; text << i << ':' << rows[i].trq << ' '; corners += text.str();
            }
        }
        std::cout << "  " << std::left << std::setw(26) << name << " -> " << code << '/' << later << "  " << corners << '\n';
        table << name << ',' << code << ',' << later << ',' << corners << '\n';
    };
    auto next = [&](Command c) { return t.StartTrq(&c); };
    auto change = [&](const std::string& name, Command c) { run(name, Command(0, 10), [&] { pause(200); const int code = next(c); pause(1000); return code; }, true); };
    std::cout << " from 10 % to another torque\n";
    change("No ramp", Command(0, 30));
    change("Ramp rate 50", Command(0, 30).SetRampRate(50));
    change("Ramp time 0.4", Command(0, 30).SetRampTime(0.4));
    change("No ramp to 50", Command(0, 50));
    change("Ramp rate 50 to 50", Command(0, 50).SetRampRate(50));
    change("Ramp time 0.4 to 50", Command(0, 50).SetRampTime(0.4));
    change("Ramp rate 50 to -10", Command(0, -10).SetRampRate(50));
    run("Ramp then no ramp", Command(0, 30).SetRampRate(50), [&] { pause(300); const int code = next(Command(0, 20)); pause(200); return code; });
    run("New ramp on the way", Command(0, 30).SetRampRate(50), [&] { pause(300); const int code = next(Command(0, 0).SetRampTime(0.2)); pause(300); return code; });
    run("StopTrq", Command(0, 30), [&] { pause(300); return 0; }, true);
    run("Ramp to 0 then StopTrq", Command(0, 30), [&] { pause(300); const int code = next(Command(0, 0).SetRampRate(50)); pause(700); return code; }, true);
    run("12.34 %", Command(0, 12.34), [&] { pause(50); return 0; });
    for (double x : {300., 301., 400., 1000., 5000., -400.}) run("Torque " + std::to_string(int(x)), Command(0, x), [&] { pause(50); return 0; });
    for (double x : {0., -1.}) { run("Rate " + std::to_string(int(x)), Command(0, 30).SetRampRate(x), [&] { pause(100); return 0; }); run("Time " + std::to_string(int(x)), Command(0, 30).SetRampTime(x), [&] { pause(100); return 0; }); }

    std::cout << " limits\n";
    auto number = [&](int (Config::*get)(int, double*)) { double x = -1; check((config.*get)(0, &x), "get"); return x; };
    double numerator, denominator, rate, threshold; bool enabled;
    auto show = [&](const std::string& what) {
        pause(20);
        check(config.GetMaxMotorSpeedUnit(0, &numerator, &denominator), "GetMaxMotorSpeedUnit");
        check(config.GetMaxTrqLimitRampRate(0, &rate, &threshold), "GetMaxTrqLimitRampRate");
        check(config.GetMaxTrqLimitRampEnable(0, &enabled), "GetMaxTrqLimitRampEnable");
        std::cout << "  " << what << ": max " << number(&Config::GetMaxTrqLimit) << ", positive " << number(&Config::GetPositiveTrqLimit) << ", negative " << number(&Config::GetNegativeTrqLimit)
                  << ", speed " << number(&Config::GetMaxMotorSpeed) << " x " << numerator << '/' << denominator << ", ramp " << enabled << ' ' << rate << ' ' << threshold << '\n';
    };
    const auto a = s.axis().axisSupportedFunction;
    std::cout << "  supported: torque command " << a.trqCommandSupport << ", feedback " << a.trqFeedbackSupport << ", max " << a.maxTrqLimitSupport << ", positive " << a.positiveTrqLimitSupport << ", negative " << a.negativeTrqLimitSupport << ", speed " << a.maxMotorSpeedSupport << '\n';
    show("at the start");
    std::cout << "  codes " << config.SetPositiveTrqLimit(0, 100) << ' ' << config.SetNegativeTrqLimit(0, 30) << ' ' << config.SetMaxMotorSpeed(0, 1500) << ' ' << config.SetMaxMotorSpeedUnit(0, 131072, 60) << ' ' << config.SetMaxTrqLimitRampEnable(0, true) << ' ' << config.SetMaxTrqLimitRampRate(0, 100, 5) << '\n';
    show("after setting");
    std::cout << "  SetMaxTrqLimitRampRate(200) " << config.SetMaxTrqLimitRampRate(0, 200) << '\n';
    show("without a threshold");
    std::cout << "  out of range: " << config.SetPositiveTrqLimit(0, -1) << ' ' << config.SetNegativeTrqLimit(0, -30) << ' ' << config.SetMaxMotorSpeed(0, -1) << ' ' << config.SetMaxMotorSpeedUnit(0, 1, 0) << ' ' << config.SetMaxMotorSpeed(0, 2e9) << ' ' << config.SetMaxTrqLimitRampRate(0, -1) << '\n';
    show("still");
    check(config.SetMaxTrqLimit(0, 20), "SetMaxTrqLimit"); check(config.SetPositiveTrqLimit(0, 20), "SetPositiveTrqLimit"); pause(20);
    run("Torque 50 with limit 20", Command(0, 50), [&] { pause(50); std::cout << "  [torqueCmd " << s.axis().torqueCmd << ", actualTorque " << s.axis().actualTorque << ", actualVelocity " << s.axis().actualVelocity << "]\n"; return 0; });
    check(config.SetMaxMotorSpeedUnit(0, 1, 1), "SetMaxMotorSpeedUnit"); check(config.SetMaxMotorSpeed(0, 3000), "SetMaxMotorSpeed");
    s.mode(AxisCommandMode::Torque);
    std::cout << "  mode Torque without a command: opState " << s.axis().opState << ", torqueCmd " << s.axis().torqueCmd << '\n';
    auto fast = Command(0, 10).SetMaxMotorSpeed(500);
    check(t.StartTrq(&fast), "StartTrq"); show("StartTrq with SetMaxMotorSpeed(500)");
    std::cout << "  opState " << s.axis().opState << ", Trq is " << OperationState::Trq << '\n';
    t.StopTrq(0); pause(5); s.idle(); show("after StopTrq");
    Command plain(0, 10); t.StartTrq(&plain); show("next StartTrq without it"); t.StopTrq(0); pause(5); s.idle();
    fast.SetRampTime(0.5); std::cout << "  command: " << fast.HasMaxMotorSpeed() << fast.HasRamp() << ' ' << fast.GetMaxMotorSpeed() << ' ' << fast.GetRamp().value << " type " << fast.GetRamp().type;
    fast.SetRamp(Ramp::FromRate(50)); std::cout << ", FromRate " << fast.GetRamp().value << " type " << fast.GetRamp().type;
    fast.SetRamp(Ramp::FromTime(2)); std::cout << ", FromTime " << fast.GetRamp().value << " type " << fast.GetRamp().type;
    fast.ClearRamp(); std::cout << ", ClearRamp " << fast.HasMaxMotorSpeed() << fast.HasRamp();
    fast.ClearMaxMotorSpeed(); std::cout << ", ClearMaxMotorSpeed " << fast.HasMaxMotorSpeed() << fast.HasRamp();
    fast.SetRampTime(1).SetMaxMotorSpeed(5).Clear(); std::cout << ", Clear " << fast.HasMaxMotorSpeed() << fast.HasRamp() << " torque " << fast.torque << '\n';
    std::cout << "  while Idle StopTrq " << t.StopTrq(0) << '\n';
    std::cout << "  simulated speed at 50 %, then with a maximum motor speed of 10:";
    for (double cap : {3000., 10.}) { auto c = Command(0, 50).SetMaxMotorSpeed(cap); t.StartTrq(&c); for (int i = 0; i < 4; ++i) { pause(200); std::cout << ' ' << s.axis().actualVelocity; } t.StopTrq(0); pause(100); std::cout << " after StopTrq " << s.axis().actualVelocity << ';'; s.idle(); }
    std::cout << '\n';
    s.mode(AxisCommandMode::Position);
    std::cout << "  StartTrq in position mode " << t.StartTrq(&plain) << ", StopTrq " << t.StopTrq(0) << '\n';
    for (int code : {config.SetMaxTrqLimit(0, 300), config.SetPositiveTrqLimit(0, 300), config.SetNegativeTrqLimit(0, 300), config.SetMaxMotorSpeed(0, 3000), config.SetMaxTrqLimitRampEnable(0, false), config.SetMaxTrqLimitRampRate(0, 300)}) check(code, "restore");
    show("restored");

    std::cout << " two axes\n";
    check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn");
    static CoreMotionStatus status;
    auto both = [&] { check(s.core.GetStatus(&status), "GetStatus"); return status.axesStatus; };
    s.until("axis 1 on", [&] { return both()[1].servoOn; });
    auto report = [&](const std::string& what, int code) { pause(30); auto* x = both(); std::cout << "  " << what << ' ' << code << ": torque " << x[0].torqueCmd << ' ' << x[1].torqueCmd << ", opState " << x[0].opState << ' ' << x[1].opState << '\n'; };
    AxisSelection axes; axes.axisCount = 2; axes.axis[0] = 0; axes.axis[1] = 1;
    s.mode(AxisCommandMode::Torque);
    Command pair[] = {{0, 10}, {1, -10}}, reversed[] = {{1, -10}, {0, 10}};
    report("StartTrq(2), axis 1 in position mode", t.StartTrq(2, pair)); t.StopTrq(0); pause(5); s.idle();
    report("the other order", t.StartTrq(2, reversed));
    check(t.StartTrq(&plain), "StartTrq"); report("StartTrq(1)", 0);
    report("StopTrq(AxisSelection), axis 1 in position mode", t.StopTrq(&axes)); t.StopTrq(0); pause(5); s.idle();
    check(s.core.axisControl->SetAxisCommandMode(1, AxisCommandMode::Torque), "SetAxisCommandMode"); pause(50);
    report("StartTrq(2)", t.StartTrq(2, pair)); report("StopTrq(AxisSelection)", t.StopTrq(&axes)); pause(20);
    check(s.core.axisControl->SetAxisCommandMode(1, AxisCommandMode::Position), "SetAxisCommandMode");
    s.mode(AxisCommandMode::Position);
}

const char* mode_name(int mode) {
    return mode == AxisCommandMode::Position ? "Position" : mode == AxisCommandMode::Velocity ? "Velocity" : mode == AxisCommandMode::Torque ? "Torque" : "?";
}
void pause(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// Every function that starts a command of another control mode: what it needs, and the mode and state after it.
void switching(Session& s) {
    std::cout << "switch\n";
    auto& core = s.core;
    auto table = s.create("switch-summary.csv");
    table << "case,code,mode_before,mode_after,state_after,velocity_before,velocity_after\n";
    const auto profile = Profile::SetupTrapezoidal(500, 5000, 5000);
    const Trigger met(1, TriggerType::AxisIdle, 0);  // Axis 1 is idle, so this has already happened.
    ClosedLoop::ClosedLoopOptions options;           // The feedback is axis 1 at position 0, so the output stays at the setpoint.
    options.SetPIDGain(1, 0, 0).SetLimitOutput(2000).SetFeedbackAxisData(1, Config::AxisDataType::Position).SetFeedbackMinimum(-10000).SetFeedbackMaximum(10000).SetRampRate(500);

    // Stops whatever runs and returns to position mode.
    auto stop = [&] {
        core.closedLoop->StopClosedLoop(0);
        if (core.motion->Stop(0) != 0 && core.velocity->Stop(0) != 0) core.torque->StopTrq(0);
        pause(5);
        s.mode(AxisCommandMode::Position);
        core.config->SetGearRatio(0, 1, 1);
    };
    auto pos = [&] { Motion::PosCommand c(0, 2000, profile); check(core.motion->StartPos(&c), "StartPos"); pause(300); };
    auto vel = [&] { s.mode(AxisCommandMode::Velocity); Velocity::VelCommand c(0, profile); check(core.velocity->StartVel(&c), "StartVel"); pause(300); };
    auto trq = [&] { s.mode(AxisCommandMode::Torque); Torque::TrqCommand c(0, 10); check(core.torque->StartTrq(&c), "StartTrq"); pause(300); };
    auto loop = [&](AxisCommandMode::T mode, double setpoint) {
        return [&, mode, setpoint] { s.mode(mode); ClosedLoop::ClosedLoopCommand c(0, setpoint); c.SetOptions(options); check(core.closedLoop->StartClosedLoop(&c), "StartClosedLoop"); pause(500); };
    };
    auto idle_in = [&](AxisCommandMode::T mode) { return [&, mode] { s.mode(mode); }; };

    auto to_pos = [&](auto function, double target) { return [&, function, target](const Trigger* t) { Motion::PosCommand c(0, target, profile); if (t) c.SetTrigger(*t); return ((*core.motion).*function)(&c, nullptr); }; };
    auto to_vel = [&](auto function) { return [&, function](const Trigger* t) { Velocity::VelCommand c(0, Profile::SetupTrapezoidal(200, 5000, 5000)); if (t) c.SetTrigger(*t); return ((*core.velocity).*function)(&c, nullptr); }; };
    auto to_trq = [&](auto function) { return [&, function](const Trigger* t) { Torque::TrqCommand c(0, 20); if (t) c.SetTrigger(*t); return ((*core.torque).*function)(&c, nullptr); }; };
    auto to_loop = [&](auto function) { return [&, function](const Trigger* t) { ClosedLoop::ClosedLoopCommand c(0, 20); c.SetOptions(options); if (t) c.SetTrigger(*t); return ((*core.closedLoop).*function)(&c, nullptr); }; };
    using P = int (Motion::*)(Motion::PosCommand*, TriggerEvents*);
    using V = int (Velocity::*)(Velocity::VelCommand*, TriggerEvents*);
    using T = int (Torque::*)(Torque::TrqCommand*, TriggerEvents*);
    using C = int (ClosedLoop::*)(ClosedLoop::ClosedLoopCommand*, TriggerEvents*);

    auto test = [&](const std::string& name, const std::function<void()>& prepare, const std::function<int(const Trigger*)>& call, const Trigger* trigger) {
        s.home();
        prepare();
        const auto a = s.axis();
        const int code = call(trigger);
        pause(100);
        const auto b = s.axis();
        std::ostringstream text;
        text << name << (trigger ? "" : " without a trigger") << ',' << code << ',' << mode_name(a.axisCommandMode) << ',' << mode_name(b.axisCommandMode) << ',' << int(b.opState) << ',' << a.velocityCmd << ',' << b.velocityCmd;
        std::cout << "  " << text.str() << '\n';
        table << text.str() << '\n';
        stop();
    };
    for (const Trigger* t : {&met, static_cast<const Trigger*>(nullptr)}) {
        test("StartPosToVel", pos, to_vel(V(&Velocity::StartPosToVel)), t);
        test("StartPosToTrq", pos, to_trq(T(&Torque::StartPosToTrq)), t);
        test("StartVelToPos", vel, to_pos(P(&Motion::StartVelToPos), 1000), t);
        test("StartVelToMov", vel, to_pos(P(&Motion::StartVelToMov), 300), t);
        test("StartVelToTrq", vel, to_trq(T(&Torque::StartVelToTrq)), t);
        test("StartTrqToPos", trq, to_pos(P(&Motion::StartTrqToPos), 1000), t);
        test("StartTrqToMov", trq, to_pos(P(&Motion::StartTrqToMov), 300), t);
        test("StartTrqToVel", trq, to_vel(V(&Velocity::StartTrqToVel)), t);
        test("StartVelToClosedLoop", vel, to_loop(C(&ClosedLoop::StartVelToClosedLoop)), t);
        test("StartTrqToClosedLoop", trq, to_loop(C(&ClosedLoop::StartTrqToClosedLoop)), t);
        test("StartClosedLoopToPos", loop(AxisCommandMode::Position, 100), to_pos(P(&Motion::StartClosedLoopToPos), 300), t);
        test("StartClosedLoopToMov", loop(AxisCommandMode::Position, 100), to_pos(P(&Motion::StartClosedLoopToMov), 300), t);
        test("StartClosedLoopToVel", loop(AxisCommandMode::Velocity, 100), to_vel(V(&Velocity::StartClosedLoopToVel)), t);
        test("StartClosedLoopToTrq", loop(AxisCommandMode::Torque, 10), to_trq(T(&Torque::StartClosedLoopToTrq)), t);
    }
    std::cout << " from another state\n";
    test("StartPosToTrq from Idle", idle_in(AxisCommandMode::Position), to_trq(T(&Torque::StartPosToTrq)), &met);
    test("StartVelToPos from Idle", idle_in(AxisCommandMode::Velocity), to_pos(P(&Motion::StartVelToPos), 100), &met);
    test("StartTrqToPos from Idle", idle_in(AxisCommandMode::Torque), to_pos(P(&Motion::StartTrqToPos), 100), &met);
    test("StartPosToTrq in velocity mode", vel, to_trq(T(&Torque::StartPosToTrq)), &met);
    test("StartVelToTrq in position mode", pos, to_trq(T(&Torque::StartVelToTrq)), &met);
    test("StartTrqToPos in velocity mode", vel, to_pos(P(&Motion::StartTrqToPos), 1000), &met);
    test("StartVelToClosedLoop in position mode", pos, to_loop(C(&ClosedLoop::StartVelToClosedLoop)), &met);
    test("StartClosedLoop while moving", pos, to_loop(C(&ClosedLoop::StartClosedLoop)), nullptr);
    test("StartClosedLoopToPos in velocity mode", loop(AxisCommandMode::Velocity, 100), to_pos(P(&Motion::StartClosedLoopToPos), 300), nullptr);
    test("StartClosedLoopToTrq in position mode", loop(AxisCommandMode::Position, 100), to_trq(T(&Torque::StartClosedLoopToTrq)), nullptr);
    test("StartTrq in position mode", pos, to_trq(T(&Torque::StartTrq)), nullptr);
    test("SetAxisCommandMode while moving", pos, [&](const Trigger*) { return core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Torque); }, nullptr);

    std::cout << " waiting for the trigger\n";
    const Trigger far(0, TriggerType::CompletedDistance, 1500);
    test("StartPosToTrq waiting, then Stop", pos, [&](const Trigger* t) { const int code = to_trq(T(&Torque::StartPosToTrq))(t); pause(20); std::cout << "  waiting: mode " << mode_name(s.axis().axisCommandMode) << ", state " << int(s.axis().opState) << ", velocity " << s.axis().velocityCmd << ", Stop " << core.motion->Stop(0) << '\n'; pause(200); return code; }, &far);
    test("StartClosedLoopToTrq with an unmet trigger", loop(AxisCommandMode::Torque, 10), [&](const Trigger* t) { const int code = to_trq(T(&Torque::StartClosedLoopToTrq))(t); pause(20); std::cout << "  torque " << s.axis().torqueCmd << '\n'; return code; }, &far);
    const Trigger same(0, TriggerType::SameTimeCompletion, 0);
    test("StartPosToTrq with SameTimeCompletion", pos, to_trq(T(&Torque::StartPosToTrq)), &same);

    std::cout << " command velocity on each cycle around the change to a closed loop with the setpoint 20\n";
    for (double offset : {0., 500.}) {
        int code;
        const auto rows = capture(s, [&] { return 0; }, code, [&] {
            vel();
            auto o = options;
            o.SetControlOutputOffset(offset);
            ClosedLoop::ClosedLoopCommand c(0, 20);
            c.SetOptions(o).SetTrigger(met);
            check(core.closedLoop->StartVelToClosedLoop(&c), "StartVelToClosedLoop");
            pause(100);
            core.closedLoop->StopClosedLoop(0);
        });
        size_t i = 1;
        while (i + 1 < rows.size() && !(rows[i].vel == 500 && rows[i + 1].vel != 500)) ++i;
        std::cout << "  output offset " << offset << ':';
        for (size_t n = i; n < std::min(rows.size(), i + 6); ++n) std::cout << ' ' << rows[n].vel;
        std::cout << '\n';
        s.mode(AxisCommandMode::Position);
    }
    options.SetControlOutputOffset(0);
    s.mode(AxisCommandMode::Velocity);
    ClosedLoop::ClosedLoopCommand reset(0, 0);
    reset.SetOptions(options);
    check(core.closedLoop->StartClosedLoop(&reset), "StartClosedLoop");
    pause(20);
    stop();
}

// Approach, press, and retract with the workpiece of contact.hpp.
void press(Session& s) {
    std::cout << "press\n";
    auto& core = s.core;
    check(core.config->SetGearRatio(0, Contact::pulses, 1), "SetGearRatio");
    pause(30);
    Contact contact(s.api, core);
    pause(50);
    if (std::abs(s.axis().actualPos) > 1000) throw std::runtime_error("Axis 0 did not start near 0");
    contact.surface = 50 + s.axis().actualPos;  // A test press shows whether the platform is connected to the model.
    auto trace = s.create("press-trace.csv"), table = s.create("press-summary.csv");
    trace << "case,ms,mode,command_pos,actual_pos,actual_velocity,actual_torque\n";
    table << "case,ms_total,touch_velocity,hold_torque,peak_torque,hold_position,switches_as_ms_mode_position_velocity\n";
    const auto fast = Profile::SetupTrapezoidal(500, 5000, 5000);
    const Trigger now(1, TriggerType::AxisIdle, 0);
    TriggerEvents touch;
    touch.numEvents = 1;
    touch.event[0].inputFunction = TriggerEventInputFunction::GreaterTrq;
    touch.event[0].input.greaterTrq.axis = 0;
    touch.event[0].input.greaterTrq.invert = touch.event[0].input.greaterTrq.enableUnsigned = false;
    touch.event[0].input.greaterTrq.trq = 5;
    touch.event[0].outputFunction = TriggerEventOutputFunction::TriggerMotion;
    std::vector<int> codes;
    auto call = [&](int code) { codes.push_back(code); };
    auto report = [&](const std::string& name, double surface, const std::function<void()>& run) {
        for (int attempt = 0; ; ++attempt) {
            contact.surface = 1e9;
            codes.clear();
            int code;
            s.home();
            contact.surface = surface;
            contact.gap();
            auto rows = capture(s, [&] { return 0; }, code, run);
            const auto gap = contact.gap();
            contact.surface = 1e9;
            s.mode(AxisCommandMode::Position);
            if (gap > 2 && attempt < 5) { std::cout << "  repeating " << name << ": the model fell " << gap - 1 << " cycles behind\n"; continue; }
            size_t first = 0;
            while (first + 1 < rows.size() && std::abs(rows[first + 1].actual_vel) < 0.01) ++first;
            rows.erase(rows.begin(), rows.begin() + first);
            double peak = 0, hold = 0, place = 0, touch_velocity = 0;
            std::ostringstream switches;
            for (size_t i = 0; i < rows.size(); ++i) {
                const auto& r = rows[i];
                trace << name << ',' << i << ',' << mode_name(r.mode) << ',' << r.pos << ',' << r.actual_pos << ',' << r.actual_vel << ',' << r.actual_trq << '\n';
                if (i && r.actual_pos > surface && touch_velocity == 0) touch_velocity = rows[i - 1].actual_vel;
                if (r.actual_pos > surface - 0.01) { peak = std::max(peak, r.actual_trq); if (std::abs(r.actual_vel) < 0.5 && std::abs(rows[i ? i - 1 : 0].actual_vel) < 0.5) hold = r.actual_trq, place = r.actual_pos; }
                if (i && r.mode != rows[i - 1].mode) switches << i << ':' << mode_name(r.mode) << '@' << r.actual_pos << '/' << r.actual_vel << " cmd " << rows[i - 1].pos << "->" << r.pos << ' ';
            }
            std::cout << "  " << name << ": gap " << gap << ", " << rows.size() << " ms, touched at " << touch_velocity << " mm/s, hold " << hold << " % at " << place << ", peak " << peak << ", " << switches.str() << " codes";
            for (int c : codes) std::cout << ' ' << c;
            std::cout << '\n';
            table << name << ',' << rows.size() << ',' << touch_velocity << ',' << hold << ',' << peak << ',' << place << ',' << switches.str() << '\n';
            return;
        }
    };
    auto sequence = [&](bool stay) {
        return [&, stay] {
            Motion::PosCommand approach(0, 90, fast);
            call(core.motion->StartPos(&approach));
            Velocity::VelCommand search(0, Profile::SetupTrapezoidal(20, 5000, 5000));
            search.SetTrigger(Trigger(0, TriggerType::RemainingDistance, 25));
            call(core.velocity->StartPosToVel(&search));
            s.until("search speed", [&] { const auto a = s.axis(); return a.axisCommandMode == AxisCommandMode::Velocity && std::abs(a.actualVelocity - 20) < 1 && std::abs(a.actualTorque) < 2; });
            Torque::TrqCommand push(0, 20);
            call(core.torque->StartVelToTrq(&push, &touch));
            s.until("contact", [&] { return s.axis().axisCommandMode == AxisCommandMode::Torque; });
            pause(stay ? 400 : 100);
            Motion::PosCommand back(0, 0, fast);
            back.SetTrigger(now);
            call(core.motion->StartTrqToPos(&back));
            s.until("retract", [&] { return s.axis().axisCommandMode == AxisCommandMode::Position; });
        };
    };
    auto by_position = [&] {
        Motion::PosCommand c(0, 100.5, fast);
        call(core.motion->StartPos(&c)); pause(5); s.idle(); pause(400);
        Motion::PosCommand back(0, 0, fast);
        call(core.motion->StartPos(&back)); pause(5);
    };
    report("Switching", 100, sequence(true));
    for (double height : {99.7, 100.3}) { std::ostringstream n; n << "Switching at " << height; report(n.str(), height, sequence(true)); }
    for (double height : {99.7, 100.0, 100.3}) { std::ostringstream n; n << "Position at " << height; report(n.str(), height, by_position); }
    report("Trigger set before speeding up", 100, [&] {
        s.mode(AxisCommandMode::Velocity);
        Velocity::VelCommand search(0, Profile::SetupTrapezoidal(20, 2000, 2000));
        call(core.velocity->StartVel(&search));
        Torque::TrqCommand push(0, 20);
        call(core.torque->StartVelToTrq(&push, &touch));
        pause(250);
        Velocity::VelCommand stop(0, Profile::SetupTrapezoidal(0, 5000, 5000));
        stop.SetTrigger(now);
        if (s.axis().axisCommandMode == AxisCommandMode::Torque) { call(core.velocity->StartTrqToVel(&stop)); pause(300); }
        core.velocity->Stop(0);
    });
}


#include "predict.hpp"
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
            else if (mode == "segments") segments(s);
            else if (mode == "change") change(s);
            else if (mode == "superimpose") superimpose(s);
            else if (mode == "velocity") velocity(s);
            else if (mode == "torque") torque(s);
            else if (mode == "switch") switching(s);
            else if (mode == "press") press(s);
            else if (mode == "predict") predict(s);
            else throw std::runtime_error("Unknown mode: " + mode);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
