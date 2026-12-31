// Observations behind the planned velocity override, API buffer, buffer flow, dynamic target, and linear and coordinated positioning guides on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include <AdvancedMotionApi.h>
#include <ApiBufferApi.h>
#include <CoreMotionApi.h>
#include <EventApi.h>
#include <IOApi.h>
#include <LogApi.h>
#include <SimuApi.h>
#include <UserMemoryApi.h>
#include <WMX3Api.h>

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
using Comparison = EventControl::ComparisonType;
using Source = EventControl::ComparatorSourceType;
using Speed = EventControl::PlannedVelocityData;
using Condition = ApiBufferConditionType;
using Gate = ApiBufferConditionNodeType;

namespace {
constexpr unsigned timeout_ms = 5000;
constexpr int axes = 4;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void show(const std::string& what, int code) { std::cout << "  " << what << " -> " << code << '\n'; }

// A log setting is applied on the next communication cycle. Until then, calls on that channel return this code.
template <class Call>
int settled(Call call) {
    const auto deadline = Clock::now() + 1s;
    int code;
    while ((code = call()) == ErrorCode::PrevSettingsBeingApplied && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    return code;
}

// One connection to the engine.
struct Device {
    WMX3Api api;
    CoreMotion core{&api};
    IO io{&api};
    EventControl event{&api};
    ApiBuffer buffer{&api};
    UserMemory memory{&api};
    explicit Device(const std::string& sdk) { check(api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice"); }
    ~Device() { api.CloseDevice(); }
};

struct Session : Device {
    Log log{&api};
    simuApi::Simu simu{&api};
    std::string sdk;
    fs::path out;

    Session(const std::string& sdk, const fs::path& out) : Device(sdk), sdk(sdk), out(out) {
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        for (int i = 0; i < modules.numOfModule; ++i) {
            const auto& m = modules.modules[i];
            if (m.type == ModuleType::Platform && m.id != ModuleId::SimuPlatform) throw std::runtime_error("Only Simulation is supported");
        }
        EngineStatus status;
        check(api.GetEngineStatus(&status), "GetEngineStatus");
        if (status.state == EngineState::Communicating) throw std::runtime_error("Found an existing communication session");
        start();
    }
    ~Session() {
        for (int i = 0; i < 4; ++i) { buffer.Halt(i); buffer.FreeApiBuffer(i); event.StopPlannedVelOverride(i); }
        api.StopCommunication(timeout_ms);
    }
    void start() {
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        for (int i = 0; i < axes; ++i) check(core.axisControl->SetServoOn(i, true, timeout_ms), "SetServoOn");
        until("servo on", [&] { for (int i = 0; i < axes; ++i) if (!axis(i).servoOn) return false; return true; });
    }
    CoreMotionAxisStatus axis(int i) {
        static CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s.axesStatus[i];
    }
    void until(const std::string& what, const std::function<bool()>& ready, std::chrono::milliseconds limit = 10s) {
        const auto deadline = Clock::now() + limit;
        while (!ready()) {
            if (Clock::now() >= deadline) throw std::runtime_error("Timed out: " + what);
            std::this_thread::sleep_for(500us);
        }
    }
    Motion::PosCommand to(int axis, double target, double velocity = 1000) {
        return Motion::PosCommand(axis, target, Profile::SetupTrapezoidal(velocity, velocity * 10, velocity * 10));
    }
    void move(int axis, double target, double velocity = 1000) {
        auto c = to(axis, target, velocity);
        check(core.motion->StartPos(&c), "StartPos");
    }
    void idle(int i) { until("idle", [&] { return axis(i).opState == OperationState::Idle; }, 30s); }
    void home() {
        for (int i = 0; i < axes; ++i) { idle(i); move(i, 0, 5000); }
        for (int i = 0; i < axes; ++i) idle(i);
        std::this_thread::sleep_for(20ms);
    }
    void input(int bit, bool on) { check(simu.SetInBit(0, bit, on), "SetInBit"); }
    bool out_bit(int bit) {
        unsigned char value = 0;
        check(io.GetOutBit(0, bit, &value), "GetOutBit");
        return value;
    }
    std::ofstream create(const std::string& name) {
        std::ofstream file(out / name);
        if (!file) throw std::runtime_error("Cannot write " + name);
        return file;
    }
};

// Records four axes, input byte 0, and output byte 0 on every cycle.
struct Recorder {
    Session& s;
    struct Row { long long cycle; double pos[axes], feedback[axes], vel[axes]; int op[axes], detail[axes]; int in, out; };
    std::vector<Row> rows;
    std::unique_ptr<CoreMotionLogOutput> motion = std::make_unique<CoreMotionLogOutput>();
    std::unique_ptr<IOLogOutput> io = std::make_unique<IOLogOutput>();

    explicit Recorder(Session& s) : s(s) {
        CoreMotionLogInput in;
        in.axisSelection.axisCount = axes;
        for (int i = 0; i < axes; ++i) in.axisSelection.axis[i] = i;
        in.axisOptions.commandPos = in.axisOptions.feedbackPos = in.axisOptions.commandVelocity = in.axisOptions.opState = in.axisOptions.detailOpState = true;
        IOLogInput bits;
        bits.inputIOAddress[0] = bits.outputIOAddress[0] = IOAddress(0, 0, 8);
        bits.inputSize = bits.outputSize = 1;
        MemoryLogOptions options;
        options.bufferExpandFactor = 5;
        check(settled([&] { return s.log.OpenMemoryLogBuffer(0); }), "OpenMemoryLogBuffer");
        check(settled([&] { return s.log.SetMemoryLogOption(0, &options); }), "SetMemoryLogOption");
        check(settled([&] { return s.log.SetMemoryLog(0, &in); }), "SetMemoryLog");
        check(settled([&] { return s.log.SetMemoryLog(0, &bits); }), "SetMemoryLog(IO)");
        check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
        std::this_thread::sleep_for(30ms);
    }
    void read() {
        LogOutput* both[] = {motion.get(), io.get()};
        do {
            check(settled([&] { return s.log.GetMemoryLogData(0, both, 2); }), "GetMemoryLogData");
            if (motion->overflowFlag) throw std::runtime_error("The memory log overflowed");
            for (unsigned i = 0; i < motion->count; ++i) {
                Row r{motion->cycleCounter[i], {}, {}, {}, {}, {}, static_cast<unsigned char>(io->input[i][0]), static_cast<unsigned char>(io->output[i][0])};
                for (int a = 0; a < axes; ++a) {
                    const auto& d = motion->axisData[i][a];
                    r.pos[a] = d.commandPos; r.feedback[a] = d.feedbackPos; r.vel[a] = d.commandVelocity; r.op[a] = d.opState; r.detail[a] = d.detailOpState;
                }
                rows.push_back(r);
            }
        } while (motion->count);
    }
    std::vector<Row>& finish() {
        std::this_thread::sleep_for(20ms);
        check(settled([&] { return s.log.StopMemoryLog(0); }), "StopMemoryLog");
        std::this_thread::sleep_for(20ms);
        read();
        check(settled([&] { return s.log.CloseMemoryLogBuffer(0); }), "CloseMemoryLogBuffer");
        return rows;
    }
};
using Rows = std::vector<Recorder::Row>;

// The first row, from a given row, that satisfies a condition. -1 when there is none.
int first(const Rows& rows, const std::function<bool(const Recorder::Row&)>& test, int from = 0) {
    for (int i = from; i < int(rows.size()); ++i) if (test(rows[i])) return i;
    return -1;
}

void pause(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// ---------------------------------------------------------------- planned

void planned(Session& s) {
    std::cout << "planned\n";
    auto& e = s.event;
    EventControl::ComparatorSource command(Source::PosCommand, 0);
    auto stop = [&](int ch) { check(settled([&] { return e.StopPlannedVelOverride(ch); }), "StopPlannedVelOverride"); pause(10); };
    auto plan = [&](int ch, Comparison::T type, std::vector<Speed> points, int axis = 0) {
        check(settled([&] { return e.SetPlannedVelOverrideConfig(ch, type, &command, axis); }), "SetPlannedVelOverrideConfig");
        check(settled([&] { return e.SetPlannedVelOverrideMultipleData(ch, int(points.size()), points.data()); }), "SetPlannedVelOverrideMultipleData");
        check(settled([&] { return e.StartPlannedVelOverride(ch); }), "StartPlannedVelOverride");
        pause(10);
    };
    auto status = [&](const char* when, int ch = 0) {
        EventControl::PlannedVelocityStatus st;
        check(e.GetPlannedVelOverrideStatus(ch, &st), "GetPlannedVelOverrideStatus");
        std::cout << "    " << when << ": enabled " << st.enabled << " active " << st.active << " index " << st.activeDataIndex << " velocity " << st.activeVelocityCommand << " axis " << st.axis << '\n';
    };
    // Speed at a few positions on one leg of a move.
    auto speeds = [](const Rows& rows, int axis, std::vector<double> at, int sign) {
        std::string text;
        for (double p : at) {
            const int i = first(rows, [&](const auto& r) { return r.vel[axis] * sign > 0 && (sign > 0 ? r.pos[axis] >= p : r.pos[axis] <= p); });
            text += " " + std::to_string(int(p)) + ":" + (i < 0 ? "-" : std::to_string(int(std::lround(rows[i].vel[axis]))));
        }
        return text;
    };

    // Slow down for the section from 300 to 700, out and back.
    auto trace = s.create("planned-trace.csv");
    trace << "type,leg,ms,position,velocity\n";
    auto save = [&](const std::string& name, const Rows& rows) {
        const int go = first(rows, [](const auto& r) { return r.vel[0] > 0; });
        const int back = first(rows, [](const auto& r) { return r.vel[0] < 0; });
        for (int i = go; i < int(rows.size()); ++i) {
            if (back >= 0 && i < back && rows[i].vel[0] == 0 && (i - go) % 5) continue;
            if ((i - go) % 4 == 0 || rows[i].vel[0] == 0) trace << name << ',' << (back < 0 || i < back ? "out" : "back") << ',' << i - go << ',' << rows[i].pos[0] << ',' << rows[i].vel[0] << '\n';
        }
    };
    struct Case { const char* name; Comparison::T type; };
    const std::vector<Speed> section{{300, 400}, {700, 1000}};
    for (const auto& c : {Case{"Equal", Comparison::Equal}, Case{"PositiveDirection", Comparison::PositiveDirection}, Case{"NegativeDirection", Comparison::NegativeDirection},
                          Case{"MoreThan", Comparison::MoreThan}, Case{"LessThan", Comparison::LessThan}}) {
        s.home();
        plan(0, c.type, section);
        Recorder recorder(s);
        s.move(0, 1000); s.idle(0); s.move(0, 0); s.idle(0);
        const auto& rows = recorder.finish();
        std::cout << "  " << c.name << " out" << speeds(rows, 0, {200, 299, 301, 305, 345, 500, 690, 750, 800}, 1) << " | back" << speeds(rows, 0, {800, 690, 600, 500, 301, 250, 200}, -1) << '\n';
        save(c.name, rows);
        stop(0);
    }
    {   // One channel for each direction.
        s.home();
        plan(0, Comparison::PositiveDirection, section);
        plan(1, Comparison::NegativeDirection, {{300, 1000}, {700, 400}});
        Recorder recorder(s);
        s.move(0, 1000); s.idle(0); s.move(0, 0); s.idle(0);
        const auto& rows = recorder.finish();
        std::cout << "  two channels out" << speeds(rows, 0, {200, 345, 500, 690, 750}, 1) << " | back" << speeds(rows, 0, {800, 655, 500, 301, 250}, -1) << '\n';
        save("TwoChannels", rows);
        stop(0); stop(1);
    }
    {   // Where the speed actually reaches 400: with the point at 300 and with the point moved ahead by the slowing distance.
        for (double at : {300., 258.}) {
            s.home();
            plan(0, Comparison::PositiveDirection, {{at, 400}, {700, 1000}});
            Recorder recorder(s);
            s.move(0, 1000); s.idle(0);
            const auto& rows = recorder.finish();
            const int begin = first(rows, [&](const auto& r) { return r.pos[0] > 100 && r.vel[0] < 999; });
            const int slow = first(rows, [&](const auto& r) { return r.pos[0] > 100 && r.vel[0] <= 400.01; });
            std::cout << "  point " << at << ": last full speed at " << rows[begin - 1].pos[0] << ", reaches 400 at " << rows[slow].pos[0] << " after " << slow - begin << " ms\n";
            stop(0);
        }
    }
    {   // Status, stopping while slowed, and the next move.
        s.home();
        plan(0, Comparison::PositiveDirection, section);
        status("started");
        Recorder recorder(s);
        s.move(0, 1000);
        s.until("500", [&] { return s.axis(0).posCmd > 500; });
        status("at 500");
        show("  change data while started", e.SetPlannedVelOverrideSingleData(0, Speed(600, 800)));
        show("  change config while started", e.SetPlannedVelOverrideConfig(0, Comparison::Equal, &command, 0));
        show("  stop at 500", e.StopPlannedVelOverride(0));
        pause(10); status("stopped");
        s.idle(0);
        const auto& rows = recorder.finish();
        std::cout << "  stopped at 500:" << speeds(rows, 0, {500, 600, 750, 900}, 1) << '\n';
        Recorder next(s);
        s.move(0, 2000); s.idle(0);
        std::cout << "  the next move:" << speeds(next.finish(), 0, {1200, 1500}, 1) << '\n';
    }
    {   // Values that are read back.
        s.home();
        plan(0, Comparison::PositiveDirection, {{700, 1000}, {300, 400}});
        int count = -1, axis = -1; Speed read[constants::maxPveloData]; Comparison::T type; EventControl::ComparatorSource source;
        check(e.GetPlannedVelOverrideDataCount(0, &count), "count"); std::cout << "  count " << count;
        check(e.GetPlannedVelOverrideData(0, &count, read, constants::maxPveloData), "data");
        check(e.GetPlannedVelOverrideConfig(0, &type, &source, &axis), "config");
        std::cout << " data " << read[0].pos << ':' << read[0].velocity << ' ' << read[1].pos << ':' << read[1].velocity << " type " << type << " source " << source.sourceType << '/' << source.axis << " axis " << axis << '\n';
        Recorder recorder(s);
        s.move(0, 1000); s.until("500", [&] { return s.axis(0).posCmd > 500; }); status("descending points at 500"); s.idle(0);
        std::cout << "  descending points:" << speeds(recorder.finish(), 0, {200, 500, 800}, 1) << '\n';
        stop(0);
        Speed single(500, 600);
        show("single", settled([&] { return e.SetPlannedVelOverrideSingleData(0, single); })); pause(5);
        e.GetPlannedVelOverrideDataCount(0, &count); std::cout << "  count after single " << count << '\n';
        std::vector<Speed> many(21); for (int i = 0; i < 21; ++i) many[i] = Speed(i * 10, 500);
        show("20 points", settled([&] { return e.SetPlannedVelOverrideMultipleData(0, 20, many.data()); })); pause(5);
        show("21 points", settled([&] { return e.SetPlannedVelOverrideMultipleData(0, 21, many.data()); }));
        show("channel 64", e.StartPlannedVelOverride(64));
    }
    std::cout << "  other motions and speeds\n";
    auto one = [&](const char* name, std::vector<Speed> points, const std::function<void()>& go, int axis, std::vector<double> at) {
        s.home();
        plan(0, Comparison::PositiveDirection, points);
        Recorder recorder(s);
        go();
        pause(1500);
        status(name);
        for (int i = 0; i < 2; ++i) s.core.motion->Stop(i), s.core.velocity->Stop(i);
        for (int i = 0; i < 2; ++i) s.idle(i);
        const auto& rows = recorder.finish();
        std::cout << "    " << name << speeds(rows, axis, at, 1) << ", final position " << rows.back().pos[axis] << '\n';
        stop(0);
    };
    const std::vector<double> look{200, 345, 500, 690, 750};
    one("jog", section, [&] { Motion::JogCommand c(0, Profile::SetupTrapezoidal(1000, 10000, 10000)); check(s.core.motion->StartJog(&c), "StartJog"); }, 0, look);
    one("linear interpolation", section, [&] {
        Motion::LinearIntplCommand c; c.axisCount = 2; c.axis[0] = 0; c.axis[1] = 1; c.target[0] = 1000; c.target[1] = 1000; c.profile = Profile::SetupTrapezoidal(1000, 10000, 10000);
        check(s.core.motion->StartLinearIntplPos(&c), "StartLinearIntplPos"); }, 0, look);
    one("velocity 0", {{300, 0}}, [&] { s.move(0, 1000); }, 0, {200, 301, 345, 500});
    one("velocity -400", {{300, -400}}, [&] { s.move(0, 1000); }, 0, {200, 301, 345, 500});
    one("start between the points", section, [&] {
        stop(0); s.move(0, 400); s.idle(0); check(settled([&] { return e.StartPlannedVelOverride(0); }), "start"); pause(10); s.move(0, 1000); }, 0, {500, 600, 690, 750});
    {   // A speed of 0.
        s.home(); plan(0, Comparison::PositiveDirection, {{300, 0}}); Recorder recorder(s); s.move(0, 1000);
        s.until("300", [&] { return s.axis(0).posCmd >= 299; }); pause(300); std::cout << "    after a speed of 0: opState " << s.axis(0).opState << " position " << s.axis(0).posCmd << '\n';
        s.move(0, 1000); s.idle(0); const auto& rows = recorder.finish(); const int i = first(rows, [](const auto& r) { return r.pos[0] >= 297; });
        std::cout << "    speeds near 300:"; for (int k = i; k < i + 8; ++k) std::cout << ' ' << rows[k].pos[0] << ':' << rows[k].vel[0]; std::cout << ", then the next move ends at " << rows.back().pos[0] << '\n'; stop(0);
    }
    // Stop inside the section and start again, or start inside it.
    for (const auto& [name, type] : {std::pair{"PositiveDirection", Comparison::PositiveDirection}, {"MoreThan", Comparison::MoreThan}}) {
        s.home(); plan(0, type, section); Recorder recorder(s); s.move(0, 1000); s.until("500", [&] { return s.axis(0).posCmd > 500; }); status("inside the section"); check(s.core.motion->Stop(0), "Stop"); s.idle(0); const double at = s.axis(0).posCmd; s.move(0, 1000); s.idle(0);
        std::cout << "    " << name << ", stopped at " << at << " and started again:" << speeds(recorder.finish(), 0, {at + 60, 690, 760}, 1) << '\n'; stop(0);
    }
    // Change the speed by hand inside the section, with and without the plan.
    for (const bool planned : {true, false}) for (const bool position : {true, false}) {
        s.home(); if (planned) plan(0, Comparison::PositiveDirection, section); Recorder recorder(s); s.move(0, 1000, planned ? 1000 : 400); s.until("500", [&] { return s.axis(0).posCmd > 500; });
        auto c = s.to(0, 1000, 200); const int code = position ? s.core.motion->OverridePos(&c) : s.core.motion->OverrideVel(&c);
        s.idle(0); std::cout << "    " << (planned ? "plan" : "no plan") << ", " << (position ? "OverridePos" : "OverrideVel") << " to 200 -> " << code << ':' << speeds(recorder.finish(), 0, {490, 560, 600, 690, 800}, 1) << '\n'; if (planned) stop(0);
    }
    {   // The compared axis and the slowed axis can differ.
        s.home();
        plan(0, Comparison::PositiveDirection, section, 1);
        Recorder recorder(s);
        s.move(0, 1000); s.move(1, 1000);
        s.idle(0); s.idle(1);
        const auto& rows = recorder.finish();
        std::cout << "    compare axis 0, slow axis 1: axis 0" << speeds(rows, 0, look, 1) << " axis 1" << speeds(rows, 1, look, 1) << '\n';
        stop(0);
    }
    std::cout << "  never set\n";
    show("StartPlannedVelOverride(9)", e.StartPlannedVelOverride(9)); pause(10); status("channel 9", 9); show("Stop", e.StopPlannedVelOverride(9));
    std::cout << "  lifetime\n";
    {
        s.home();
        {
            Device other(s.sdk);
            check(settled([&] { return other.event.SetPlannedVelOverrideConfig(0, Comparison::PositiveDirection, &command, 0); }), "config");
            Speed points[]{{300, 400}, {700, 1000}};
            check(settled([&] { return other.event.SetPlannedVelOverrideMultipleData(0, 2, points); }), "data");
            check(settled([&] { return other.event.StartPlannedVelOverride(0); }), "start");
        }
        pause(20);
        { Recorder recorder(s); s.move(0, 1000); s.idle(0); std::cout << "    after CloseDevice" << speeds(recorder.finish(), 0, {500, 750}, 1) << '\n'; }
        s.home();
        check(s.api.StopCommunication(timeout_ms), "StopCommunication"); s.start(); pause(20);
        status("after restarting communication"); s.home();
        { Recorder recorder(s); s.move(0, 1000); s.idle(0); std::cout << "    after a restart" << speeds(recorder.finish(), 0, {500, 750}, 1) << '\n'; }
        stop(0);
    }
}

// ---------------------------------------------------------------- buffer

const char* name(ApiBufferState::T state) {
    switch (state) { case ApiBufferState::Idle: return "Idle"; case ApiBufferState::Active: return "Active"; case ApiBufferState::Stop: return "Stop"; default: return "Delay"; }
}
ApiBufferStatus state(Session& s, int ch = 0) {
    ApiBufferStatus st;
    check(s.buffer.GetStatus(ch, &st), "ApiBuffer::GetStatus");
    return st;
}
void print(Session& s, const std::string& when, int ch = 0) {
    pause(5);
    const auto st = state(s, ch);
    std::cout << "    " << when << ": " << name(st.state) << ", block " << st.blockCount << " remaining " << st.remainingBlockCount << " executed " << st.execBlockCount
              << " cumulative " << st.cumulativeBlockCount << ", free " << st.freeSize << '/' << st.bufferSize << ", errors " << st.errorCount << ", rewind " << st.canRewind << '\n';
    for (int i = 0; i < std::min<long long>(st.errorCount, 3); ++i) std::cout << "      error " << st.errorLog[i].errorCode << " at block " << st.errorLog[i].execBlockNumber << '\n';
    if (st.watchError) std::cout << "      watch error " << st.watchErrorCode << " axis " << st.watchErrorAxis << '\n';
}
// The status follows a call by a cycle or two, so it is read a little later.
void done(Session& s, int ch = 0) { pause(5); s.until("buffer done", [&] { const auto st = state(s, ch); return st.remainingBlockCount == 0 || st.state == ApiBufferState::Stop; }); }
void fresh(Session& s, int ch = 0, bool stop_last = false, bool stop_error = false, bool rewind = false, unsigned size = 1024 * 1024) {
    s.buffer.Halt(ch); pause(5); s.buffer.FreeApiBuffer(ch); pause(5);
    check(s.buffer.CreateApiBuffer(ch, size), "CreateApiBuffer"); pause(5);
    ApiBufferOptions o; o.stopOnLastBlock = stop_last; o.stopOnError = stop_error; o.autoRewind = rewind;
    check(s.buffer.SetOptions(ch, &o), "SetOptions");
}
void record(Session& s, const std::function<void()>& calls, int ch = 0) {
    check(s.buffer.StartRecordBufferChannel(ch), "StartRecordBufferChannel");
    try { calls(); } catch (...) { s.buffer.EndRecordBufferChannel(); throw; }
    check(s.buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
    pause(5);
}
// Stationary cycles between consecutive moves of the listed axes.
std::vector<int> gaps(const Rows& rows, int used = axes) {
    std::vector<int> result; int still = 0; bool started = false;
    for (const auto& r : rows) {
        bool moving = false; for (int a = 0; a < used; ++a) moving = moving || r.vel[a] != 0;
        if (moving) { if (started && still) result.push_back(still); started = true; still = 0; } else if (started) ++still;
    }
    return result;
}
std::string list(const std::vector<int>& v) { std::string t; for (int x : v) t += " " + std::to_string(x); return t; }

void buffer(Session& s) {
    std::cout << "buffer\n";
    auto& b = s.buffer;
    auto step = [&](int axis, double target) { auto c = s.to(axis, target); check(s.core.motion->StartPos(&c), "StartPos"); };
    auto summary = s.create("buffer-gaps.csv"); summary << "method,round,gap_cycles\n";
    auto trace = s.create("buffer-trace.csv"); trace << "method,ms,velocity0,velocity1\n";
    // Six moves, one after another, from the application, from an application that spends 30 ms on other work each time, and from the buffer.
    for (int round = 0; round < 5; ++round) for (const std::string method : {"direct", "busy", "buffer"}) {
        const bool direct = method != "buffer";
        s.home();
        fresh(s);
        auto sequence = [&] {
            for (int i = 0; i < 3; ++i) for (int a = 0; a < 2; ++a) { step(a, (i + 1) % 2 * 100); check(direct ? s.core.motion->Wait(a) : b.Wait(a), "Wait"); if (method == "busy") pause(30); }
        };
        if (!direct) record(s, sequence);
        Recorder recorder(s);
        if (direct) sequence(); else { check(b.Execute(0u), "Execute"); done(s); s.idle(0); s.idle(1); pause(50); }  // the last Wait counts as executed while it waits
        const auto& rows = recorder.finish();
        const auto g = gaps(rows);
        std::cout << "  " << method << " gaps:" << list(g) << '\n';
        for (int x : g) summary << method << ',' << round + 1 << ',' << x << '\n';
        if (!round) { const int go = first(rows, [](const auto& r) { return r.vel[0] || r.vel[1]; }); for (int i = go; i < int(rows.size()) && i < go + 1400; ++i) trace << method << ',' << i - go << ',' << rows[i].vel[0] << ',' << rows[i].vel[1] << '\n'; }
    }
    {   // The status right after a call.
        s.home(); fresh(s); check(b.StartRecordBufferChannel(0), "record"); step(0, 100); check(b.Wait(0), "Wait"); check(b.EndRecordBufferChannel(), "end");
        const auto now = state(s); pause(5); const auto later = state(s); std::cout << "  remaining right after recording " << now.remainingBlockCount << ", 5 ms later " << later.remainingBlockCount << '\n'; check(b.Execute(0u), "Execute"); done(s); s.idle(0);
    }

    std::cout << "  states and blocks\n";
    s.home(); b.Halt(0u); pause(5); b.FreeApiBuffer(0);
    print(s, "not created");
    show("Execute before Create", b.Execute(0u)); show("Record before Create", b.StartRecordBufferChannel(0)); b.EndRecordBufferChannel();
    show("Create", b.CreateApiBuffer(0)); print(s, "created");
    show("Create again", b.CreateApiBuffer(0));
    show("Wait outside recording", b.Wait(0)); show("Sleep outside recording", b.Sleep(10)); show("EndRecord outside recording", b.EndRecordBufferChannel());
    check(b.StartRecordBufferChannel(0), "record");
    int ch = -1; bool on = false; check(b.GetRecordingBufferChannel(&ch, &on), "GetRecordingBufferChannel"); std::cout << "    recording channel " << ch << ' ' << on << '\n';
    step(0, 200); print(s, "StartPos recorded"); check(b.Wait(0), "Wait"); print(s, "Wait recorded"); step(0, 0); check(b.Wait(0), "Wait");
    CoreMotionStatus unread; unread.engineState = EngineState::Unknown; show("GetStatus while recording", s.core.GetStatus(&unread)); std::cout << "    engineState read " << unread.engineState << '\n'; print(s, "GetStatus recorded");
    show("Execute the channel being recorded", b.Execute(0u)); show("Record twice", b.StartRecordBufferChannel(1));
    check(b.EndRecordBufferChannel(), "end"); std::cout << "    position before Execute " << s.axis(0).posCmd << '\n';
    check(b.Execute(0u), "Execute"); pause(50); print(s, "during the first Wait"); done(s); s.idle(0); print(s, "all executed");
    { Recorder recorder(s); record(s, [&] { step(1, 50); }); pause(100); const auto& rows = recorder.finish(); std::cout << "    added while Active: moved to " << rows.back().pos[1] << '\n'; }
    print(s, "after the addition");
    show("Rewind to 0 while Active", b.Rewind(0u)); pause(100); print(s, "100 ms after Rewind"); done(s); s.idle(0); pause(50);
    { Recorder recorder(s); show("Rewind to block 2", b.Rewind(0u, 2)); done(s); pause(50); const auto& rows = recorder.finish(); double low = 1e9, high = -1e9; for (auto& r : rows) low = std::min(low, r.pos[0]), high = std::max(high, r.pos[0]); std::cout << "    axis 0 stayed within " << low << ".." << high << '\n'; }
    show("Rewind to block 99", b.Rewind(0u, 99));
    show("Halt", b.Halt(0u)); pause(5); print(s, "halted"); show("Rewind while Stop", b.Rewind(0u)); pause(50); print(s, "rewound while Stop"); std::cout << "    position " << s.axis(0).posCmd << '\n';
    show("Clear", b.Clear(0u)); print(s, "cleared");
    record(s, [&] { step(0, 200); }); pause(100); std::cout << "    recorded while Stop: position " << s.axis(0).posCmd << '\n'; b.Clear(0u);

    std::cout << "  stopOnLastBlock\n";
    fresh(s, 0, true); record(s, [&] { step(0, 100); check(b.Wait(0), "Wait"); }); check(b.Execute(0u), "Execute"); done(s); s.idle(0); pause(10); print(s, "finished");

    std::cout << "  no Wait\n";
    {   // Two moves of one axis, then moves of three axes, without Wait.
        s.home(); fresh(s); record(s, [&] { step(0, 500); step(0, 200); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); done(s); pause(20); s.idle(0); const auto& rows = recorder.finish();
        double high = 0; for (auto& r : rows) high = std::max(high, r.pos[0]); std::cout << "    one axis, 500 then 200: highest " << high << ", end " << rows.back().pos[0] << '\n'; print(s, "after");
        s.home(); fresh(s); record(s, [&] { for (int a = 0; a < 4; ++a) step(a, 200); });
        Recorder three(s); check(b.Execute(0u), "Execute"); done(s); pause(300); const auto& r3 = three.finish(); std::cout << "    first moving cycle of axes 0-3:";
        const int zero = first(r3, [](const auto& r) { return r.vel[0] != 0; }); for (int a = 0; a < 4; ++a) std::cout << ' ' << first(r3, [&](const auto& r) { return r.vel[a] != 0; }) - zero; std::cout << '\n';
        s.home(); fresh(s); record(s, [&] { Motion::PosCommand all[4]; for (int a = 0; a < 4; ++a) all[a] = s.to(a, 200); check(s.core.motion->StartPos(4, all), "StartPos(4)"); });
        Recorder four(s); check(b.Execute(0u), "Execute"); done(s); pause(300); const auto& r4 = four.finish(); std::cout << "    StartPos with four commands:";
        const int z4 = first(r4, [](const auto& r) { return r.vel[0] != 0; }); for (int a = 0; a < 4; ++a) std::cout << ' ' << first(r4, [&](const auto& r) { return r.vel[a] != 0; }) - z4; std::cout << '\n';
    }
    std::cout << "  Sleep and other waits\n";
    for (int ms : {1, 10, 100, 1000}) {
        s.home(); fresh(s); record(s, [&] { check(s.io.SetOutBit(0, 0, 1), "SetOutBit"); check(b.Sleep(ms), "Sleep"); check(s.io.SetOutBit(0, 0, 0), "SetOutBit"); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); done(s); pause(10); const auto& rows = recorder.finish(); int on_cycles = 0; for (auto& r : rows) on_cycles += r.out & 1; std::cout << "    Sleep(" << ms << "): output on for " << on_cycles << " cycles\n";
    }
    {
        s.home(); fresh(s); record(s, [&] { step(0, 1000); ApiBufferCondition c; c.bufferConditionType = Condition::RemainingDistance; c.arg.remainingDistance.axis = 0; c.arg.remainingDistance.distance = 200; check(b.Wait(&c), "Wait"); step(1, 100); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); done(s); s.idle(0); s.idle(1); const auto& rows = recorder.finish(); std::cout << "    axis 1 starts when axis 0 is at " << rows[first(rows, [](const auto& r) { return r.vel[1] != 0; })].pos[0] << '\n';
        s.home(); fresh(s); record(s, [&] { step(0, 200); step(1, 500); AxisSelection both; both.axisCount = 2; both.axis[0] = 0; both.axis[1] = 1; check(b.Wait(&both), "Wait"); step(2, 100); });
        Recorder pair(s); check(b.Execute(0u), "Execute"); done(s); s.idle(2); const auto& p = pair.finish(); const int go = first(p, [](const auto& r) { return r.vel[2] != 0; }); std::cout << "    after both axes: axis 0 at " << p[go].pos[0] << " axis 1 at " << p[go].pos[1] << '\n';
    }
    std::cout << "  Halt\n";
    {
        s.home(); fresh(s); record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); step(1, 100); check(b.Wait(1), "Wait"); });
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; }); show("Halt while axis 0 moves", b.Halt(0u)); pause(5); print(s, "halted"); s.idle(0); pause(50);
        std::cout << "    axis 0 reached " << s.axis(0).posCmd << ", axis 1 " << s.axis(1).posCmd << '\n'; check(b.Execute(0u), "Execute"); done(s); s.idle(1); std::cout << "    after Execute, axis 1 " << s.axis(1).posCmd << '\n'; print(s, "resumed");
        s.home(); fresh(s); record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); step(1, 100); });
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; }); show("Clear while axis 0 moves", b.Clear(0u)); pause(5); print(s, "cleared"); s.idle(0); pause(50); std::cout << "    axis 0 reached " << s.axis(0).posCmd << ", axis 1 " << s.axis(1).posCmd << '\n';
        s.home(); fresh(s); record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); step(1, 100); });
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; }); show("Free while axis 0 moves", b.FreeApiBuffer(0)); pause(5); print(s, "freed"); s.idle(0); pause(50); std::cout << "    axis 0 reached " << s.axis(0).posCmd << ", axis 1 " << s.axis(1).posCmd << '\n';
        // The application stops the axis while the buffer waits for it.
        s.home(); fresh(s); record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); step(1, 100); });
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; }); check(s.core.motion->Stop(0), "Stop"); s.idle(0); pause(150); std::cout << "    Stop(0) only: axis 0 " << s.axis(0).posCmd << ", axis 1 " << s.axis(1).posCmd << '\n';
        s.home(); fresh(s); record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); step(1, 100); });
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; }); check(b.Halt(0u), "Halt"); check(s.core.motion->Stop(0), "Stop"); s.idle(0); pause(150); std::cout << "    Halt then Stop(0): axis 0 " << s.axis(0).posCmd << ", axis 1 " << s.axis(1).posCmd << '\n';
    }
    std::cout << "  autoRewind\n";
    {
        s.home(); fresh(s, 0, false, false, true); record(s, [&] { step(0, 100); check(b.Wait(0), "Wait"); step(0, 0); check(b.Wait(0), "Wait"); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); pause(1200); check(b.Halt(0u), "Halt"); s.idle(0); const auto& rows = recorder.finish(); std::cout << "    gaps:" << list(gaps(rows)) << '\n'; print(s, "halted");
    }
    std::cout << "  two channels\n";
    {
        s.home(); fresh(s, 0); fresh(s, 1);
        for (int c = 0; c < 2; ++c) record(s, [&] { step(c, 200); check(b.Wait(c), "Wait"); step(c, 0); }, c);
        ApiBufferChannelSelection both; both.channelCount = 2; both.channel[0] = 0; both.channel[1] = 1;
        Recorder recorder(s); check(b.Execute(&both), "Execute"); done(s, 0); done(s, 1); s.idle(0); s.idle(1); const auto& rows = recorder.finish();
        std::cout << "    start difference " << first(rows, [](const auto& r) { return r.vel[1] != 0; }) - first(rows, [](const auto& r) { return r.vel[0] != 0; }) << '\n';
        show("Halt both", b.Halt(&both)); show("Rewind both", b.Rewind(&both)); show("Clear both", b.Clear(&both));
        s.home(); fresh(s, 0); fresh(s, 1); record(s, [&] { step(1, 100); }, 1); record(s, [&] { step(0, 100); check(b.Wait(0), "Wait"); show("Execute(1) recorded in 0", b.Execute(1)); }, 0);
        check(b.Execute(0u), "Execute"); pause(400); std::cout << "    channel 0 started channel 1: axis 1 " << s.axis(1).posCmd << '\n';
        b.FreeApiBuffer(1);
    }
    std::cout << "  errors\n";
    for (bool stop : {false, true}) {
        s.home(); fresh(s, 0, false, stop); record(s, [&] { step(0, 100); check(b.Wait(0), "Wait"); auto bad = s.to(0, 200); bad.profile.velocity = -1; show("StartPos with speed -1, recorded", s.core.motion->StartPos(&bad)); check(b.Wait(0), "Wait"); step(1, 100); });
        check(b.Execute(0u), "Execute"); pause(400); print(s, stop ? "stopOnError" : "default"); std::cout << "    axis 1 " << s.axis(1).posCmd << '\n'; if (stop) { check(b.Execute(0u), "Execute"); pause(200); std::cout << "    Execute again: axis 1 " << s.axis(1).posCmd << '\n'; }
    }
    std::cout << "  memory\n";
    {
        b.Halt(0u); pause(5); b.FreeApiBuffer(0); pause(5); for (unsigned size = 1024; size <= 1u << 20; size *= 2) { const int code = b.CreateApiBuffer(0, size); std::cout << "    size " << size << " -> " << code << '\n'; if (!code) break; } pause(5); int n = 0, code = 0; pause(5); const int free = state(s).freeSize; check(b.StartRecordBufferChannel(0), "record"); auto c = s.to(0, 1); while (!(code = s.core.motion->StartPos(&c)) && n < 5000) { if (!n) pause(5), std::cout << "    one StartPos uses " << free - state(s).freeSize << " bytes\n"; ++n; } b.EndRecordBufferChannel(); std::cout << "    that size holds " << n << " StartPos, then " << code << '\n';
        fresh(s); const int before = state(s).freeSize; Config::SystemParam p; check(s.core.config->GetParam(&p), "GetParam"); record(s, [&] { show("SetParam recorded", s.core.config->SetParam(&p)); }); { const int f = state(s).freeSize; record(s, [&] { check(b.Wait(0), "Wait"); }); std::cout << "    Wait uses " << f - state(s).freeSize << " bytes\n"; } std::cout << "    SetParam uses " << before - state(s).freeSize << " bytes\n";
        show("CreateApiBuffer channel 255", b.CreateApiBuffer(255, 4096)); show("CreateApiBuffer 3 MB", (b.Halt(1u), pause(5), b.FreeApiBuffer(1), pause(5), b.CreateApiBuffer(1, 3, SizeUnit::Megabyte))); pause(5); std::cout << "    size " << state(s, 1).bufferSize << '\n'; b.FreeApiBuffer(1);
    }
    std::cout << "  lifetime\n";
    {
        s.home(); fresh(s);
        { Device other(s.sdk); check(other.buffer.StartRecordBufferChannel(0), "record"); auto c = s.to(0, 300); check(other.core.motion->StartPos(&c), "StartPos"); check(other.buffer.Wait(0), "Wait"); c = s.to(1, 100); check(other.core.motion->StartPos(&c), "StartPos");
          s.move(2, 50); s.idle(2); std::cout << "    another device moved axis 2 while recording: " << s.axis(2).posCmd << '\n';
          check(other.buffer.EndRecordBufferChannel(), "end"); check(other.buffer.Execute(0u), "Execute"); pause(20); }
        pause(700); std::cout << "    after CloseDevice: axis 1 " << s.axis(1).posCmd << '\n'; print(s, "after CloseDevice");
        s.home(); fresh(s); record(s, [&] { step(0, 100); }); check(s.api.StopCommunication(timeout_ms), "Stop"); s.start(); pause(20); print(s, "after restarting communication"); s.home(); check(b.Execute(0u), "Execute"); pause(300); std::cout << "    Execute after a restart: axis 0 " << s.axis(0).posCmd << '\n'; print(s, "executed");
    }
    b.Halt(0u); b.FreeApiBuffer(0);
}

// ---------------------------------------------------------------- flow

ApiBufferCondition bit(int n, bool invert = false) { ApiBufferCondition c; c.bufferConditionType = Condition::IOInput; c.arg.ioInput.byteAddress = 0; c.arg.ioInput.bitAddress = n; c.arg.ioInput.invert = invert; return c; }

void flow(Session& s) {
    std::cout << "flow\n";
    auto& b = s.buffer;
    auto step = [&](int axis, double target) { auto c = s.to(axis, target); check(s.core.motion->StartPos(&c), "StartPos"); };
    auto inputs = [&](int value) { check(s.simu.SetInByte(0, value), "SetInByte"); pause(10); };
    // Input 0.0: good. Input 0.1: rework. Move the part to 500, 250, or -200.
    auto summary = s.create("flow-branches.csv"); summary << "good,rework,target,moves\n";
    ApiBufferCondition good = bit(0), rework = bit(1);
    for (int v = 0; v < 4; ++v) {
        s.home(); fresh(s); inputs(0);
        record(s, [&] { check(b.FlowIf(&good), "FlowIf"); step(0, 500); check(b.FlowElseIf(&rework), "FlowElseIf"); step(0, 250); check(b.FlowElse(), "FlowElse"); step(0, -200); check(b.FlowEndIf(), "FlowEndIf"); });
        inputs(v); if (!v) print(s, "recorded");
        check(b.Execute(0u), "Execute"); done(s); pause(20); s.idle(0); std::cout << "  good " << (v & 1) << " rework " << (v >> 1) << ": " << s.axis(0).posCmd << '\n'; if (!v) print(s, "executed");
        summary << (v & 1) << ',' << (v >> 1) << ',' << s.axis(0).posCmd << ",1\n";
    }
    std::cout << "  waiting for the result\n";
    // The camera answers after a delay. The first form decides at once, the second waits for an answer or for 500 ms.
    auto times = s.create("flow-wait.csv"); times << "form,answer,answer_ms,decided_ms,target\n";
    for (const bool wait : {false, true}) for (int answer : {1, 2, 0}) {
        if (!wait && answer != 1) continue;
        s.home(); fresh(s); inputs(0); check(s.io.SetOutBit(0, 0, 0), "SetOutBit"); check(s.event.ClearAllEvent(), "ClearAllEvent");
        IOEventInput late; late.inputFunction = IOEventInput::DelayIOBit; late.input.delayIOBit.byteAddress = 0; late.input.delayIOBit.bitAddress = 0; late.input.delayIOBit.invert = false; late.input.delayIOBit.ioSourceType = IOSourceType::Output; late.input.delayIOBit.delayTime = 500;
        EventApiEventOutput none; none.outputFunction = EventApiEventOutput::None; EventOption enabled; enabled.enable = true; int id = -1; check(s.event.SetEvent(&id, &late, &none, &enabled), "SetEvent");
        ApiBufferMultiCondition ok, retry, any; ok.AddLeafNode(&good); retry.AddLeafNode(&rework); const int root = any.AddGateNode(Gate::Or); ApiBufferCondition timeout; timeout.bufferConditionType = Condition::Event; timeout.arg.event.eventID = id; any.AddLeafNode(&good, root); any.AddLeafNode(&rework, root); any.AddLeafNode(&timeout, root);
        std::cout << "    tree " << any.CheckValidity() << '\n';
        record(s, [&] { check(s.io.SetOutBit(0, 0, 1), "SetOutBit"); check(b.FlowIf(&ok, wait ? &any : nullptr), "FlowIf"); step(0, 500); check(b.FlowElseIf(&retry), "FlowElseIf"); step(0, 250); check(b.FlowElse(), "FlowElse"); check(s.io.SetOutBit(0, 1, 1), "SetOutBit"); check(b.FlowEndIf(), "FlowEndIf"); check(b.Sleep(5), "Sleep"); check(s.io.SetOutBit(0, 0, 0), "SetOutBit"); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); pause(200); if (wait) print(s, "200 ms later"); if (answer) check(s.simu.SetInByte(0, answer), "SetInByte"); pause(700); done(s); s.idle(0); const auto& rows = recorder.finish();
        const int ask = first(rows, [](const auto& r) { return r.out & 1; }), replied = first(rows, [](const auto& r) { return r.in & 3; }), decided = first(rows, [](const auto& r) { return r.vel[0] != 0 || (r.out & 2); });
        std::cout << "    " << (wait ? "wait" : "no wait") << " answer " << answer << ": answered " << (replied < 0 ? -1 : replied - ask) << " ms, decided " << decided - ask << " ms, position " << s.axis(0).posCmd << ", alarm " << s.out_bit(1) << '\n';
        times << (wait ? "wait" : "now") << ',' << answer << ',' << (replied < 0 ? -1 : replied - ask) << ',' << decided - ask << ',' << s.axis(0).posCmd << '\n';
        check(s.io.SetOutBit(0, 1, 0), "SetOutBit"); s.event.ClearAllEvent();
    }
    std::cout << "  gates\n";
    auto gates = s.create("flow-gates.csv"); gates << "gate,a,b,c,result\n";
    struct Case { const char* name; Gate::T type; int inputs; };
    for (const auto& c : {Case{"And", Gate::And, 3}, Case{"Or", Gate::Or, 3}, Case{"Xor", Gate::Xor, 2}, Case{"Not", Gate::Not, 1}}) {
        std::cout << "    " << c.name << ':';
        for (int v = 0; v < 1 << c.inputs; ++v) {
            fresh(s); inputs(v); check(s.io.SetOutBit(0, 2, 0), "SetOutBit"); ApiBufferMultiCondition tree; const int root = tree.AddGateNode(c.type); for (int i = 0; i < c.inputs; ++i) { auto leaf = bit(i); tree.AddLeafNode(&leaf, root); } check(tree.CheckValidity(), "CheckValidity");
            record(s, [&] { check(b.FlowIf(&tree), "FlowIf"); check(s.io.SetOutBit(0, 2, 1), "SetOutBit"); check(b.FlowEndIf(), "FlowEndIf"); }); check(b.Execute(0u), "Execute"); done(s); pause(10);
            std::cout << ' ' << v << "->" << s.out_bit(2); gates << c.name << ',' << (v & 1) << ',' << (v >> 1 & 1) << ',' << (v >> 2) << ',' << s.out_bit(2) << '\n';
        }
        std::cout << '\n';
    }
    std::cout << "  invalid trees\n";
    {
        auto leaf = bit(0); ApiBufferMultiCondition t; show("  empty", t.CheckValidity());
        t.AddLeafNode(&leaf); show("  one leaf", t.CheckValidity()); t.AddLeafNode(&leaf); show("  two roots", t.CheckValidity());
        t.Clear(); const int gate = t.AddGateNode(Gate::And); show("  gate without a child", t.CheckValidity());
        fresh(s); record(s, [&] { show("  FlowIf with that tree", b.FlowIf(&t)); b.FlowEndIf(); }); print(s, "recorded");
        t.Clear(); int n = t.AddGateNode(Gate::Not); t.AddLeafNode(&leaf, n); t.AddLeafNode(&leaf, n); show("  Not with two", t.CheckValidity());
        t.Clear(); n = t.AddGateNode(Gate::Xor); for (int i = 0; i < 3; ++i) t.AddLeafNode(&leaf, n); show("  Xor with three", t.CheckValidity());
        t.Clear(); n = t.AddGateNode(Gate::Or); std::cout << "    children:"; for (int i = 0; i < 4; ++i) std::cout << ' ' << t.AddLeafNode(&leaf, n); std::cout << '\n';
        t.Clear(); std::cout << "    nodes:"; for (int i = 0; i < 11; ++i) std::cout << ' ' << t.AddLeafNode(&leaf); std::cout << '\n';
        t.Clear(); const int l0 = t.AddLeafNode(&leaf), l1 = t.AddLeafNode(&leaf); n = t.AddGateNode(Gate::And); std::cout << "    connect " << t.ConnectParentChild(n, l0) << t.ConnectParentChild(n, l1) << " again " << t.ConnectParentChild(n, l1) << " leaf parent " << t.ConnectParentChild(l0, l1); show("  joined", t.CheckValidity()); (void)gate;
    }
    std::cout << "  unmatched\n";
    {
        s.home(); inputs(0); fresh(s); record(s, [&] { show("  FlowIf", b.FlowIf(&good)); step(0, 100); step(1, 100); }); check(b.Execute(0u), "Execute"); pause(250); print(s, "no FlowEndIf"); std::cout << "    axis 0 " << s.axis(0).posCmd << " axis 1 " << s.axis(1).posCmd << '\n';
        s.home(); fresh(s); record(s, [&] { show("  FlowElse alone", b.FlowElse()); step(0, 100); }); check(b.Execute(0u), "Execute"); pause(250); print(s, "FlowElse alone"); std::cout << "    axis 0 " << s.axis(0).posCmd << '\n';
        show("FlowIf outside recording", b.FlowIf(&good));
    }
    check(s.io.SetOutByte(0, 0), "SetOutByte"); inputs(0); b.Halt(0u); pause(5); b.FreeApiBuffer(0);
}

// ---------------------------------------------------------------- watch

void watch(Session& s) {
    std::cout << "watch\n";
    auto& b = s.buffer;
    auto step = [&](int axis, double target) { auto c = s.to(axis, target); check(s.core.motion->StartPos(&c), "StartPos"); };
    // Axis 0 carries, axis 1 is watched. Channel 1 holds what to do on a fault.
    auto log = s.create("flow-watch.csv"); log << "watch,ms,position0,velocity0,output,alarm\n";
    enum Fault { servo_off, amp_alarm, limit };
    for (const auto& [label, enable, routine, fault] : {std::tuple{"none", false, false, amp_alarm}, {"watch", true, false, amp_alarm}, {"routine", true, true, amp_alarm}, {"servo", true, true, servo_off}, {"limit", true, true, limit}}) {
        s.home(); fresh(s, 0); fresh(s, 1); check(s.io.SetOutByte(0, 0), "SetOutByte");
        record(s, [&] { check(s.core.motion->Stop(0), "Stop"); check(s.io.SetOutBit(0, 1, 1), "SetOutBit"); }, 1);
        record(s, [&] { for (int i = 0; i < 3; ++i) { step(0, 300 * (i + 1)); check(b.Wait(0), "Wait"); } check(s.io.SetOutBit(0, 0, 1), "SetOutBit"); }, 0);
        ApiBufferWatch w; w.enableWatch = enable; w.watchAxes.axisCount = 1; w.watchAxes.axis[0] = 1; w.enableWatchTriggerRoutine = routine; w.watchTriggerRoutineChannel = 1; check(b.SetWatch(0, &w), "SetWatch");
        Recorder recorder(s); check(b.Execute(0u), "Execute"); s.until("400", [&] { return s.axis(0).posCmd > 400; }); const long long before = s.api.IsDeviceValid() ? recorder.rows.size() : 0; (void)before;
        CoreMotionStatus now; check(s.core.GetStatus(&now), "GetStatus"); const double at = now.axesStatus[0].posCmd;
        if (fault == amp_alarm) check(s.simu.SetAlarm(1, 1234), "SetAlarm"); else if (fault == servo_off) check(s.core.axisControl->SetServoOn(1, 0), "SetServoOn"); else check(s.simu.SetLimitSwitchPositive(1, 1), "SetLimitSwitchPositive");
        pause(800); print(s, label); if (routine) print(s, std::string(label) + " channel 1", 1); const auto& rows = recorder.finish();
        std::cout << "    " << label << ": fault with axis 0 at " << at << ", end " << rows.back().pos[0] << ", output " << int(rows.back().out) << ", axis 1 alarm " << s.axis(1).ampAlarm << " servo " << s.axis(1).servoOn << '\n';
        const int go = first(rows, [](const auto& r) { return r.vel[0] != 0; }); for (int i = go; i < int(rows.size()); i += 5) log << label << ',' << i - go << ',' << rows[i].pos[0] << ',' << rows[i].vel[0] << ',' << (rows[i].out & 1) << ',' << (rows[i].out >> 1 & 1) << '\n';
        if (enable) show("Execute with the fault present", b.Execute(0u));
        pause(100); if (enable) print(s, "then");
        // Recover, then continue with what is left.
        if (fault == amp_alarm) { check(s.simu.ClearAlarm(1), "ClearAlarm"); pause(20); s.core.axisControl->ClearAmpAlarm(1); } if (fault == limit) check(s.simu.SetLimitSwitchPositive(1, 0), "SetLimitSwitchPositive");
        pause(50); s.core.axisControl->ClearAxisAlarm(1); check(s.core.axisControl->SetServoOn(1, 1, timeout_ms), "SetServoOn"); s.until("servo", [&] { return s.axis(1).servoOn; }); pause(50);
        if (enable) { show("Execute after recovery", b.Execute(0u)); pause(1200); print(s, "after recovery"); std::cout << "    axis 0 " << s.axis(0).posCmd << ", output " << s.out_bit(0) << '\n'; }
        w = ApiBufferWatch(); check(b.SetWatch(0, &w), "SetWatch");
    }
    // A second fault after recovery, with and without calling SetWatch again.
    for (const std::string again : {"nothing", "SetWatch", "recorded again"}) {
        std::cout << "  before the second Execute: " << again << '\n';
        s.home(); fresh(s, 0);
        ApiBufferWatch w; w.enableWatch = true; w.watchAxes.axisCount = 1; w.watchAxes.axis[0] = 1; check(b.SetWatch(0, &w), "SetWatch"); print(s, "SetWatch");
        auto servo = [&](bool on) { check(s.core.axisControl->SetServoOn(1, on, timeout_ms), "SetServoOn"); pause(50); };
        auto moves = [&](double from) { record(s, [&] { for (int i = 1; i <= 6; ++i) { step(0, from + 100 * i); check(b.Wait(0), "Wait"); } }); };
        moves(0); check(b.Execute(0u), "Execute"); pause(50); print(s, "running"); servo(false); pause(150); print(s, "first fault"); servo(true); s.idle(0);
        if (again == "SetWatch") { check(b.SetWatch(0, &w), "SetWatch"); print(s, "SetWatch again"); }
        if (again == "recorded again") { check(b.Clear(0u), "Clear"); pause(5); moves(s.axis(0).posCmd); print(s, "cleared and recorded"); }
        check(b.Execute(0u), "Execute"); pause(50); print(s, "running again"); servo(false); pause(150); print(s, "second fault"); servo(true); pause(900); print(s, "900 ms later");
    }
    {
        std::cout << "  the servo was off before Execute\n"; s.home(); fresh(s, 0); ApiBufferWatch w; w.enableWatch = true; w.watchAxes.axisCount = 1; w.watchAxes.axis[0] = 1;
        check(s.core.axisControl->SetServoOn(1, false, timeout_ms), "SetServoOn"); pause(50); check(b.SetWatch(0, &w), "SetWatch"); record(s, [&] { step(0, 100); check(b.Wait(0), "Wait"); step(0, 200); }); check(b.Execute(0u), "Execute"); pause(500); print(s, "servo was off"); std::cout << "    axis 0 " << s.axis(0).posCmd << '\n'; check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn"); pause(50);
    }
    {   // Read back, and a routine channel that is the same channel.
        fresh(s, 0); ApiBufferWatch w; w.enableWatch = w.enableWatchTriggerRoutine = true; w.watchAxes.axisCount = 2; w.watchAxes.axis[0] = 0; w.watchAxes.axis[1] = 1; w.watchTriggerRoutineChannel = 0; show("routine on the same channel", b.SetWatch(0, &w)); w.watchTriggerRoutineChannel = 1; show("routine on channel 1", b.SetWatch(0, &w)); ApiBufferWatch r; pause(5); check(b.GetWatch(0, &r), "GetWatch"); std::cout << "    watching " << r.watchAxes.axisCount << " axes, routine " << r.watchTriggerRoutineChannel << '\n';
        b.FreeApiBuffer(0); pause(5); check(b.CreateApiBuffer(0), "Create"); pause(5); check(b.GetWatch(0, &r), "GetWatch"); std::cout << "    after Free and Create: watch " << r.enableWatch << '\n';
    }
    for (int i = 0; i < 2; ++i) { b.Halt(i); pause(5); b.FreeApiBuffer(i); } check(s.io.SetOutByte(0, 0), "SetOutByte");
}

// ---------------------------------------------------------------- dynamic

void dynamic(Session& s) {
    std::cout << "dynamic\n";
    auto& b = s.buffer; auto& m = *s.core.motion;
    auto step = [&](int axis, double target) { auto c = s.to(axis, target); check(m.StartPos(&c), "StartPos"); };
    auto dyn = [&](int ch, int axis, double target) { Motion::DynamicPosCommand c; c.channel = ch; c.posCommand = s.to(axis, target); return c; };
    auto get = [&](int ch) { double v = -1; check(m.GetDynamicPos(ch, &v), "GetDynamicPos"); return v; };
    auto trace = s.create("dynamic-update.csv"); trace << "update,read_before,read_after,end\n";
    std::cout << "    unused channel reads " << get(200) << '\n';
    // Axis 0 carries for 600 ms, then axis 1 moves to the target of channel 0.
    for (const std::string when : {"none", "before", "recorded", "carrying", "twice", "moving"}) {
        s.home(); fresh(s);
        if (when == "before") check(m.SetDynamicPos(0, 800), "SetDynamicPos");
        record(s, [&] { step(0, 500); check(b.Wait(0), "Wait"); auto c = dyn(0, 1, 500); check(m.StartDynamicPos(&c), "StartDynamicPos"); });
        const double read = get(0); if (when == "recorded") check(m.SetDynamicPos(0, 800), "SetDynamicPos");
        check(b.Execute(0u), "Execute"); s.until("200", [&] { return s.axis(0).posCmd > 200; });
        if (when == "carrying" || when == "twice") check(m.SetDynamicPos(0, 800), "SetDynamicPos");
        if (when == "twice") check(m.SetDynamicPos(0, 300), "SetDynamicPos");
        if (when == "moving") { s.until("moving", [&] { return s.axis(1).posCmd > 100; }); show("SetDynamicPos while moving", m.SetDynamicPos(0, 800)); }
        done(s); pause(20); s.idle(1); const double after = get(0); std::cout << "  " << when << ": read " << read << ", then " << after << ", end " << s.axis(1).posCmd << '\n'; trace << when << ',' << read << ',' << after << ',' << s.axis(1).posCmd << '\n';
    }
    {   // Executed, but its trigger is still waiting.
        s.home(); fresh(s); record(s, [&] { step(0, 1000); auto c = dyn(0, 1, 500); c.posCommand.SetTrigger(Trigger(0, TriggerType::RemainingDistance, 200)); check(m.StartDynamicPos(&c), "StartDynamicPos"); });
        check(b.Execute(0u), "Execute"); s.until("300", [&] { return s.axis(0).posCmd > 300; }); show("SetDynamicPos while the trigger waits", m.SetDynamicPos(0, 800)); s.idle(0); pause(20); s.idle(1); std::cout << "    end " << s.axis(1).posCmd << '\n';
    }
    {   // Two recorded moves that share a channel, and two that do not.
        for (const bool update : {true, false}) for (const bool share : {true, false}) {
            s.home(); fresh(s); record(s, [&] { step(0, 300); check(b.Wait(0), "Wait"); auto c = dyn(0, 1, 100); check(m.StartDynamicPos(&c), "first"); check(b.Wait(1), "Wait"); auto d = dyn(share ? 0 : 1, 2, 200); check(m.StartDynamicPos(&d), "second"); });
            std::cout << "    " << (update ? "updated, " : "not updated, ") << (share ? "shared" : "separate") << " channel reads " << get(0); check(b.Execute(0u), "Execute"); s.until("100", [&] { return s.axis(0).posCmd > 100; }); if (update) check(m.SetDynamicPos(0, 700), "SetDynamicPos"); done(s); pause(20); s.idle(1); s.idle(2); std::cout << ", ends " << s.axis(1).posCmd << ' ' << s.axis(2).posCmd << '\n';
        }
    }
    {   // Relative.
        s.home(); step(1, 50); s.idle(1); fresh(s); record(s, [&] { step(0, 300); check(b.Wait(0), "Wait"); auto c = dyn(0, 1, 100); check(m.StartDynamicMov(&c), "StartDynamicMov"); }); check(b.Execute(0u), "Execute"); pause(50); check(m.SetDynamicPos(0, 200), "SetDynamicPos"); done(s); pause(20); s.idle(1); std::cout << "    StartDynamicMov from 50 by 200: " << s.axis(1).posCmd << '\n';
        s.home(); auto c = dyn(0, 1, 120); check(m.StartDynamicPos(&c), "StartDynamicPos"); s.idle(1); std::cout << "    called directly: " << s.axis(1).posCmd << ", channel " << get(0) << '\n';
        Motion::DynamicPosCommand two[2] = {dyn(0, 0, 10), dyn(1, 1, 20)}; s.home(); fresh(s); record(s, [&] { check(b.Sleep(200), "Sleep"); check(m.StartDynamicPos(2, two), "StartDynamicPos(2)"); }); check(b.Execute(0u), "Execute"); int chs[2] = {0, 1}; double t[2] = {110, 220}, r[2]{}; check(m.SetDynamicPos(2, chs, t), "SetDynamicPos(2)"); check(m.GetDynamicPos(2, chs, r), "GetDynamicPos(2)"); done(s); pause(20); s.idle(0); s.idle(1); std::cout << "    two commands at once: read " << r[0] << ' ' << r[1] << ", ends " << s.axis(0).posCmd << ' ' << s.axis(1).posCmd << '\n';
    }
    std::cout << "  linear interpolation\n";
    auto xy = s.create("dynamic-linear.csv"); xy << "update,x,y\n";
    auto line = [&](int c0, int c1, double x, double y) { Motion::DynamicLinearIntplCommand c; c.channel[0] = c0; c.channel[1] = c1; c.linearIntplCommand.axisCount = 2; c.linearIntplCommand.axis[0] = 0; c.linearIntplCommand.axis[1] = 1; c.linearIntplCommand.target[0] = x; c.linearIntplCommand.target[1] = y; c.linearIntplCommand.profile = Profile::SetupTrapezoidal(1000, 10000, 10000); return c; };
    for (const std::string which : {"none", "x", "both"}) {
        s.home(); fresh(s); record(s, [&] { step(2, 200); check(b.Wait(2), "Wait"); auto c = line(0, 1, 300, 300); check(m.StartDynamicLinearIntplPos(&c), "StartDynamicLinearIntplPos"); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); pause(50); int chs[2] = {0, 1}; double t[2] = {500, 200}; if (which == "x") check(m.SetDynamicPos(0, 500), "SetDynamicPos"); if (which == "both") check(m.SetDynamicPos(2, chs, t), "SetDynamicPos(2)");
        done(s); pause(20); s.idle(0); s.idle(1); const auto& rows = recorder.finish(); double off = 0; const auto end = rows.back(); for (size_t i = 0; i < rows.size(); ++i) { off = std::max(off, std::abs(rows[i].pos[0] * end.pos[1] - rows[i].pos[1] * end.pos[0]) / std::hypot(end.pos[0], end.pos[1])); if (rows[i].vel[0] && i % 10 == 0) xy << which << ',' << rows[i].pos[0] << ',' << rows[i].pos[1] << '\n'; } xy << which << ',' << end.pos[0] << ',' << end.pos[1] << '\n';
        std::cout << "    " << which << ": end " << end.pos[0] << ' ' << end.pos[1] << ", distance from the straight line " << off << '\n';
    }
    { s.home(); auto same = line(0, 0, 10, 10); show("same channel twice", m.StartDynamicLinearIntplPos(&same)); show("SetDynamicPos(256)", m.SetDynamicPos(256, 1)); show("SetDynamicPos(-1)", m.SetDynamicPos(-1, 1)); auto bad = dyn(256, 1, 10); show("StartDynamicPos on channel 256", m.StartDynamicPos(&bad));
      auto c = line(0, 1, 100, 50); check(m.StartDynamicLinearIntplMov(&c), "StartDynamicLinearIntplMov"); s.idle(0); s.idle(1); c = line(0, 1, 100, 50); check(m.StartDynamicLinearIntplMov(&c), "StartDynamicLinearIntplMov"); s.idle(0); s.idle(1); std::cout << "    StartDynamicLinearIntplMov twice: " << s.axis(0).posCmd << ' ' << s.axis(1).posCmd << '\n'; }

    std::cout << "  repeating with a handshake\n";
    // Memory bit 0.0: the target is ready. Output 0.0: ready for the next target.
    auto cycle = s.create("dynamic-cycle.csv"); cycle << "ms,position1,request\n";
    for (const bool handshake : {true, false}) {
        s.home(); check(s.memory.SetMBit(0, 0, 0), "SetMBit"); check(s.io.SetOutBit(0, 0, 0), "SetOutBit"); fresh(s, 0, false, false, true);
        ApiBufferCondition ready; ready.bufferConditionType = Condition::UserMemory; ready.arg.userMemory.byteAddress = 0; ready.arg.userMemory.bitAddress = 0; ready.arg.userMemory.invert = false;
        record(s, [&] { check(s.io.SetOutBit(0, 0, 1), "request"); if (handshake) check(b.Wait(&ready), "Wait"); else check(b.Sleep(100), "Sleep"); check(s.io.SetOutBit(0, 0, 0), "request"); auto c = dyn(0, 1, 100); check(m.StartDynamicPos(&c), "StartDynamicPos"); check(b.Wait(1), "Wait"); check(s.memory.SetMBit(0, 0, 0), "SetMBit"); });
        Recorder recorder(s); check(b.Execute(0u), "Execute"); std::vector<double> ends; const double wanted[3] = {400, 150, 300};
        for (int i = 0; i < 3; ++i) { s.until("request", [&] { return s.out_bit(0); }); if (handshake) pause(i == 1 ? 250 : 80); if (handshake || i == 0) { check(m.SetDynamicPos(0, wanted[i]), "SetDynamicPos"); check(s.memory.SetMBit(0, 0, 1), "SetMBit"); } s.until("moving", [&] { return !s.out_bit(0); }); pause(5); if (handshake || i == 0) s.idle(1); pause(handshake ? 0 : 60); ends.push_back(s.axis(1).posCmd); }
        check(b.Halt(0u), "Halt"); s.idle(1); const auto& rows = recorder.finish(); std::cout << "    " << (handshake ? "handshake" : "set only once") << ':'; for (double e : ends) std::cout << ' ' << e; std::cout << ", channel " << get(0) << '\n';
        if (handshake) { const int go = first(rows, [](const auto& r) { return r.out & 1; }); for (int i = go; i < int(rows.size()); i += 4) cycle << i - go << ',' << rows[i].pos[1] << ',' << (rows[i].out & 1) << '\n'; }
    }
    {   // Rewind keeps the changed target or returns to the recorded one.
        s.home(); fresh(s); record(s, [&] { check(b.Sleep(100), "Sleep"); auto c = dyn(0, 1, 100); check(m.StartDynamicPos(&c), "StartDynamicPos"); check(b.Wait(1), "Wait"); });
        check(b.Execute(0u), "Execute"); check(m.SetDynamicPos(0, 400), "SetDynamicPos"); done(s); s.idle(1); std::cout << "    first run " << s.axis(1).posCmd << ", channel " << get(0); check(b.Rewind(0u), "Rewind"); done(s); pause(10); s.idle(1); std::cout << ", after Rewind " << s.axis(1).posCmd << ", channel " << get(0) << '\n';
        // Recorded SetDynamicPos.
        s.home(); fresh(s); record(s, [&] { check(m.SetDynamicPos(3, 250), "SetDynamicPos"); auto c = dyn(3, 1, 100); check(m.StartDynamicPos(&c), "StartDynamicPos"); }); std::cout << "    recorded SetDynamicPos: channel reads " << get(3); check(b.Execute(0u), "Execute"); done(s); pause(20); s.idle(1); std::cout << ", end " << s.axis(1).posCmd << '\n';
    }
    b.Halt(0u); b.FreeApiBuffer(0);
}
// ---------------------------------------------------------------- linear

void linear(Session& s) {
    std::cout << "linear\n";
    AdvancedMotion advanced(&s.api);
    auto& adv = *advanced.advMotion;
    auto& motion = *s.core.motion;
    const auto profile = Profile::SetupTrapezoidal(1000, 10000, 10000);
    auto line = [&](std::vector<double> target) {
        Motion::LinearIntplCommand c;
        c.axisCount = unsigned(target.size());
        for (int i = 0; i < int(target.size()); ++i) { c.axis[i] = i; c.target[i] = target[i]; }
        c.profile = profile;
        return c;
    };
    auto pair = [&](double x, double y, double smooth = 0) {
        AdvMotion::CoordinatedPosCommand c;
        c.posCommand.axis = 0; c.posCommand.target = x; c.posCommand.profile = profile;
        c.axis2 = 1; c.axis2Target = y; c.axis2SmoothRatio = smooth;
        return c;
    };
    auto ratio = [&](std::vector<double> targets, double acc, double jerk) {
        AdvMotion::CoordinatedJerkRatioPosCommand c;
        c.posCommand.axis = 0; c.posCommand.target = 400; c.posCommand.profile = profile;
        c.followerAxisCount = int(targets.size());
        for (int i = 0; i < int(targets.size()); ++i) { c.followerAxis[i] = i + 1; c.followerAxisTarget[i] = targets[i]; c.followerAxisAcc[i] = acc; c.followerAxisJerkAccRatio[i] = jerk; }
        return c;
    };
    // Runs one command from the origin and reports when each axis moved, and its peak speed and acceleration.
    auto run = [&](const std::string& name, const std::function<int()>& start, std::ofstream* file = nullptr, const std::function<void()>& during = {}) {
        s.home();
        Recorder r(s);
        const int code = start();
        if (code == 0) { if (during) during(); for (int i = 0; i < axes; ++i) s.idle(i); }
        auto& rows = r.finish();
        std::cout << "  " << name << " -> " << code;
        const int begin = first(rows, [&](auto& x) { return x.vel[0] || x.vel[1] || x.vel[2] || x.vel[3]; });
        if (begin > 0) {
            double off = 0, along = 0;
            for (int i = begin; i < int(rows.size()); ++i) {
                off = std::max(off, std::abs(300 * rows[i].pos[0] - 400 * rows[i].pos[1]) / 500);
                along = std::max(along, std::hypot(rows[i].vel[0], rows[i].vel[1]));
            }
            std::cout << ", xy speed " << along << ", off line " << off;
            int last = begin;
            for (int a = 0; a < axes; ++a) {
                double speed = 0, acc = 0; int from = -1, to = -1;
                for (int i = begin; i < int(rows.size()); ++i) {
                    speed = std::max(speed, std::abs(rows[i].vel[a])); acc = std::max(acc, std::abs(rows[i].vel[a] - rows[i - 1].vel[a]) * 1000);
                    if (rows[i].pos[a] != rows[i - 1].pos[a]) { if (from < 0) from = i - begin; to = i - begin; }
                }
                if (from < 0) continue;
                last = std::max(last, begin + to);
                std::cout << " | axis " << a << ": " << from << ".." << to << " ms, speed " << speed << ", acc " << acc << ", end " << rows.back().pos[a];
            }
            if (file) for (int i = begin - 1; i <= last + 1 && i < int(rows.size()); ++i) if ((i - begin + 1) % 5 == 0 || i > last - 1)
                *file << name << ',' << i - begin + 1 << ',' << rows[i].pos[0] << ',' << rows[i].pos[1] << ',' << rows[i].vel[0] << ',' << rows[i].vel[1] << '\n';
        }
        std::cout << '\n';
        return code;
    };
    const std::string header = "case,ms,x,y,x_speed,y_speed\n";

    std::cout << " methods\n";
    auto methods = s.create("line-methods.csv"); methods << header;
    run("StartPos", [&] { Motion::PosCommand c[] = {s.to(0, 400), s.to(1, 300)}; return motion.StartPos(2, c); }, &methods);
    run("StartCoordinatedPos", [&] { auto c = pair(400, 300); return adv.StartCoordinatedPos(&c); }, &methods);
    run("StartLinearIntplPos", [&] { auto c = line({400, 300}); return motion.StartLinearIntplPos(&c); }, &methods);
    run("StartLinearIntplMov", [&] { auto c = line({400, 300}); return motion.StartLinearIntplMov(&c); });

    std::cout << " limits\n";
    auto limits = s.create("line-limits.csv"); limits << header;
    for (double limit : {0., 600., 450., 300.}) run("y limit " + std::to_string(int(limit)), [&] { auto c = line({400, 300}); c.maxVelocity[1] = limit; return motion.StartLinearIntplPos(&c); }, &limits);
    run("x limit 400, y limit 450", [&] { auto c = line({400, 300}); c.maxVelocity[0] = 400; c.maxVelocity[1] = 450; return motion.StartLinearIntplPos(&c); });
    run("y acc and dec limit 3000", [&] { auto c = line({400, 300}); c.maxAcc[1] = c.maxDec[1] = 3000; return motion.StartLinearIntplPos(&c); });
    run("no path speed, y limit 300", [&] { auto c = line({400, 300}); c.profile.velocity = 0; c.maxVelocity[1] = 300; return motion.StartLinearIntplPos(&c); });
    run("no speed at all", [&] { auto c = line({400, 300}); c.profile.velocity = 0; return motion.StartLinearIntplPos(&c); });
    run("limit on an axis that stays", [&] { auto c = line({400, 0}); c.maxVelocity[1] = 10; return motion.StartLinearIntplPos(&c); });
    run("negative limit", [&] { auto c = line({400, 300}); c.maxVelocity[1] = -300; return motion.StartLinearIntplPos(&c); });
    run("three axes 300, 0, 400", [&] { auto c = line({300, 0, 400}); return motion.StartLinearIntplPos(&c); });
    run("three axes 400, 300, 1200", [&] { auto c = line({400, 300, 1200}); return motion.StartLinearIntplPos(&c); });

    std::cout << " calculation mode is taken from axis[0]\n";
    auto mode = [&](int axis, Config::LinearIntplProfileCalcMode::T value) {
        Config::MotionParam p;
        check(s.core.config->GetMotionParam(axis, &p), "GetMotionParam"); p.linearIntplProfileCalcMode = value; check(s.core.config->SetMotionParam(axis, &p), "SetMotionParam");
    };
    using Mode = Config::LinearIntplProfileCalcMode;
    auto both = [&] { auto c = line({400, 300}); for (int i = 0; i < 2; ++i) { c.maxVelocity[i] = i ? 300 : 1000; c.maxAcc[i] = c.maxDec[i] = 10000; } return motion.StartLinearIntplPos(&c); };
    run("AxisLimit", both);
    mode(1, Mode::MatchFarthestAxis); run("farthest on axis 1 only", both); mode(1, Mode::AxisLimit);
    mode(0, Mode::MatchFarthestAxis); run("farthest on axis 0", both); run("farthest, no axis values", [&] { auto c = line({400, 300}); return motion.StartLinearIntplPos(&c); });
    mode(0, Mode::MatchSlowestAxis); run("slowest on axis 0", both); mode(0, Mode::AxisLimit);

    std::cout << " follower shapes\n";
    auto shapes = s.create("line-shapes.csv"); shapes << header;
    for (double smooth : {0., .5, 1.}) run("smooth " + std::to_string(smooth).substr(0, 3), [&] { auto c = pair(400, 300, smooth); return adv.StartCoordinatedPos(&c); }, &shapes);
    for (double acc : {1000., 8000., 20000.}) run("acc " + std::to_string(int(acc)), [&] { auto c = ratio({300}, acc, 0); return adv.StartCoordinatedPos(&c); }, &shapes);
    for (double jerk : {.5, 1.}) run("acc 8000 jerk " + std::to_string(jerk).substr(0, 3), [&] { auto c = ratio({300}, 8000, jerk); return adv.StartCoordinatedPos(&c); }, &shapes);
    run("three followers", [&] { auto c = ratio({300, 100, -50}, 8000, 0); return adv.StartCoordinatedPos(&c); });
    run("two pairs", [&] { AdvMotion::CoordinatedPosCommand c[] = {pair(400, 300), pair(200, 50)}; c[1].posCommand.axis = 2; c[1].axis2 = 3; return adv.StartCoordinatedPos(2, c); });
    run("short leader, long follower", [&] { auto c = pair(10, 300); return adv.StartCoordinatedPos(&c); });
    run("leader stays", [&] { auto c = pair(0, 300); return adv.StartCoordinatedPos(&c); });
    run("follower stays", [&] { auto c = pair(400, 0); return adv.StartCoordinatedPos(&c); });
    run("smooth 1.5", [&] { auto c = pair(400, 300, 1.5); return adv.StartCoordinatedPos(&c); });
    run("smooth -0.5", [&] { auto c = pair(400, 300, -.5); return adv.StartCoordinatedPos(&c); });
    run("jerk 1.5", [&] { auto c = ratio({300}, 8000, 1.5); return adv.StartCoordinatedPos(&c); });
    run("follower acc 0", [&] { auto c = ratio({300}, 0, 0); return adv.StartCoordinatedPos(&c); });
    run("no followers", [&] { auto c = ratio({}, 8000, 0); return adv.StartCoordinatedPos(&c); });

    std::cout << " rejected commands\n";
    run("linear, 0 axes", [&] { auto c = line({}); return motion.StartLinearIntplPos(&c); });
    run("linear, 1 axis", [&] { auto c = line({400}); return motion.StartLinearIntplPos(&c); });
    run("linear, same axis twice", [&] { auto c = line({400, 300}); c.axis[1] = 0; return motion.StartLinearIntplPos(&c); });
    run("linear, no distance", [&] { auto c = line({0, 0}); return motion.StartLinearIntplPos(&c); });
    run("coordinated, same axis twice", [&] { auto c = pair(400, 300); c.axis2 = 0; return adv.StartCoordinatedPos(&c); });
    for (int moving : {0, 1}) {
        s.home(); s.move(moving, 1000); pause(200);
        auto l = line({400, 300}); auto c = pair(400, 300);
        show("axis " + std::to_string(moving) + " moving: linear", motion.StartLinearIntplPos(&l));
        show("axis " + std::to_string(moving) + " moving: coordinated", adv.StartCoordinatedPos(&c));
    }
    s.home(); check(s.core.axisControl->SetServoOn(1, false, timeout_ms), "SetServoOn"); pause(50);
    { auto l = line({400, 300}); auto c = pair(400, 300); show("axis 1 servo off: linear", motion.StartLinearIntplPos(&l)); show("axis 1 servo off: coordinated", adv.StartCoordinatedPos(&c)); }
    check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn"); s.until("servo on", [&] { return s.axis(1).servoOn; });

    std::cout << " while moving\n";
    auto states = [&](const std::string& when) { const auto x = s.axis(0), y = s.axis(1); std::cout << "    " << when << ": states " << x.opState << '/' << y.opState << " detail " << x.detailOpState << '/' << y.detailOpState << " at " << x.posCmd << ", " << y.posCmd << '\n'; };
    auto stops = s.create("line-stops.csv"); stops << header;
    using Action = std::function<int()>;
    std::vector<std::pair<std::string, Action>> actions = {
        {"Stop(0)", [&] { return motion.Stop(0); }}, {"Stop(1)", [&] { return motion.Stop(1); }},
        {"OverridePos(0: 600)", [&] { auto c = s.to(0, 600); return motion.OverridePos(&c); }}, {"OverridePos(1: 500)", [&] { auto c = s.to(1, 500); return motion.OverridePos(&c); }},
        {"OverrideVel(0: 300)", [&] { auto c = s.to(0, 400, 300); return motion.OverrideVel(&c); }},
        {"SetServoOn(0: off)", [&] { return s.core.axisControl->SetServoOn(0, false); }}, {"SetServoOn(1: off)", [&] { return s.core.axisControl->SetServoOn(1, false); }}};
    for (bool coordinated : {true, false}) for (auto& [name, action] : actions) {
        run((coordinated ? "coordinated " : "linear ") + name, [&] { auto c = pair(400, 300); auto l = line({400, 300}); return coordinated ? adv.StartCoordinatedPos(&c) : motion.StartLinearIntplPos(&l); }, &stops,
            [&, &action = action] { s.until("x 150", [&] { return s.axis(0).posCmd >= 150; }); states("before"); show("  action", action()); pause(5); states("after"); });
        for (int i = 0; i < 2; ++i) if (!s.axis(i).servoOn) check(s.core.axisControl->SetServoOn(i, true, timeout_ms), "SetServoOn");
        s.until("servo on", [&] { return s.axis(0).servoOn && s.axis(1).servoOn; });
    }
    for (bool coordinated : {true, false}) for (int paused : {0, 1}) {
        run((coordinated ? "coordinated Pause " : "linear Pause ") + std::to_string(paused), [&] { auto c = pair(400, 300); auto l = line({400, 300}); return coordinated ? adv.StartCoordinatedPos(&c) : motion.StartLinearIntplPos(&l); }, nullptr,
            [&] { s.until("x 150", [&] { return s.axis(0).posCmd >= 150; }); show("  Pause", motion.Pause(paused)); pause(200); states("paused"); show("  Resume", motion.Resume(paused)); if (s.axis(0).opState == OperationState::Stop || s.axis(1).opState == OperationState::Stop) states("still stopped"); });
    }

    std::cout << " Clear and triggers\n";
    auto c = line({400, 300}); c.maxVelocity[1] = 300; c.SetTrigger(Trigger(2, TriggerType::RemainingTime, 0)); c.Clear();
    std::cout << "  after Clear: trigger " << c.HasTrigger() << ", axes " << c.axisCount << ", y target " << c.target[1] << ", y limit " << c.maxVelocity[1] << '\n';
    run("linear after axis 2", [&] {
        s.move(2, 300);
        auto l = line({400, 300}); l.SetTrigger(Trigger(2, TriggerType::CompletedTime, 100));
        return motion.StartLinearIntplPos(&l); });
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
            if (mode == "planned") planned(s);
            else if (mode == "buffer") buffer(s);
            else if (mode == "flow") flow(s);
            else if (mode == "watch") watch(s);
            else if (mode == "dynamic") dynamic(s);
            else if (mode == "linear") linear(s);
            else throw std::runtime_error("Unknown mode: " + mode);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
