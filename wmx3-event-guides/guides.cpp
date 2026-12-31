// Observations behind the trigger, event, touch probe, and position synchronized output guides on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include <AdvancedMotionApi.h>
#include <CoreMotionApi.h>
#include <EventApi.h>
#include <IOApi.h>
#include <LogApi.h>
#include <SimuApi.h>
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
        event.ClearAllEvent();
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

// ---------------------------------------------------------------- trigger

template <class Command>
bool trigger_methods_work() {
    Command c;
    const bool empty = !c.HasTrigger();
    c.SetTrigger(Trigger(3, TriggerType::RemainingTime, 120));
    const Trigger t = c.GetTrigger();
    const bool set = c.HasTrigger() && t.triggerAxis == 3 && t.triggerType == TriggerType::RemainingTime && t.triggerValue == 120;
    c.ClearTrigger();
    return empty && set && !c.HasTrigger();
}

void trigger(Session& s) {
    std::cout << "trigger\n";
    const std::vector<std::pair<const char*, bool>> commands = {
#define COMMAND(name) {#name, trigger_methods_work<name>()}
        COMMAND(Motion::PosCommand), COMMAND(Motion::JogCommand), COMMAND(Motion::PosToJogCommand), COMMAND(Motion::LinearIntplCommand),
        COMMAND(Motion::CenterAndEndCircularIntplCommand), COMMAND(Motion::CenterAndLengthCircularIntplCommand), COMMAND(Motion::LengthAndEndCircularIntplCommand),
        COMMAND(Motion::RadiusAndEndCircularIntplCommand), COMMAND(Motion::ThroughAndEndCircularIntplCommand), COMMAND(Motion::ThroughAndEnd3DCircularIntplCommand),
        COMMAND(Motion::HelicalIntplCommand), COMMAND(Motion::PTCommand), COMMAND(Motion::VTCommand), COMMAND(Motion::ATCommand), COMMAND(Motion::PVTCommand),
        COMMAND(Motion::PVTIntplCommand), COMMAND(Velocity::VelCommand), COMMAND(Torque::TrqCommand), COMMAND(ClosedLoop::ClosedLoopCommand),
        COMMAND(AdvMotion::PathIntplCommand), COMMAND(AdvMotion::PathIntpl3DCommand), COMMAND(AdvMotion::PathIntplWithRotationStartOptions),
        COMMAND(AdvMotion::PointTimeSplineCommand), COMMAND(AdvMotion::TotalTimeSplineCommand), COMMAND(AdvMotion::ProfileSplineCommand),
        COMMAND(AdvMotion::VelAccLimitedSplineCommand)};
#undef COMMAND
    for (const auto& [name, ok] : commands) if (!ok) std::cout << "  " << name << ": unexpected\n";
    std::cout << "  trigger methods checked on " << commands.size() << " classes\n";

    // Axis 0 moves 0 -> 1000. Axis 1 moves 0 -> 200 on each kind of condition.
    struct Case { const char* name; TriggerType::T type; double value; };
    const Case cases[] = {{"RemainingTime", TriggerType::RemainingTime, 200}, {"RemainingDistance", TriggerType::RemainingDistance, 200},
        {"CompletedTime", TriggerType::CompletedTime, 200}, {"CompletedDistance", TriggerType::CompletedDistance, 200},
        {"SameTimeCompletion", TriggerType::SameTimeCompletion, 0}, {"StaggeredTimeCompletion", TriggerType::StaggeredTimeCompletion, 100},
        {"StaggeredTimeCompletion", TriggerType::StaggeredTimeCompletion, -100}, {"StaggeredDistanceCompletion", TriggerType::StaggeredDistanceCompletion, 50},
        {"DistanceToTarget", TriggerType::DistanceToTarget, 200}, {"AxisIdle", TriggerType::AxisIdle, 0}};
    auto summary = s.create("trigger-types.csv");
    summary << "type,value,start_ms,lead_position,lead_end_ms,end_ms\n";
    auto trace = s.create("trigger-trace.csv");
    trace << "type,value,ms,position0,velocity0,position1,velocity1\n";
    for (const auto& c : cases) {
        s.home();
        Recorder recorder(s);
        s.move(0, 1000);
        auto next = s.to(1, 200);
        next.SetTrigger(Trigger(0, c.type, c.value));
        check(s.core.motion->StartPos(&next), "StartPos with a trigger");
        s.idle(0);
        s.idle(1);
        const auto& rows = recorder.finish();
        const int begin = first(rows, [](auto& r) { return r.pos[0] > 0; }) - 1;
        const int fire = first(rows, [](auto& r) { return r.pos[1] > 0; }) - 1;
        const int lead_end = first(rows, [](auto& r) { return r.pos[0] >= 1000; });
        const int end = first(rows, [](auto& r) { return r.pos[1] >= 200; });
        auto ms = [&](int i) { return rows[i].cycle - rows[begin].cycle; };
        summary << c.name << ',' << c.value << ',' << ms(fire) << ',' << rows[fire].pos[0] << ',' << ms(lead_end) << ',' << ms(end) << '\n';
        std::cout << "  " << c.name << ' ' << c.value << ": starts at " << ms(fire) << " ms (lead " << rows[fire].pos[0] << "), lead ends " << ms(lead_end) << ", ends " << ms(end) << '\n';
        for (int i = begin; i < int(rows.size()) && ms(i) <= 1450; i += 5)
            trace << c.name << ',' << c.value << ',' << ms(i) << ',' << rows[i].pos[0] << ',' << rows[i].vel[0] << ',' << rows[i].pos[1] << ',' << rows[i].vel[1] << '\n';
    }

    // On an arc, the distance along the path and the straight distance to the target differ.
    auto arc_file = s.create("trigger-arc.csv");
    arc_file << "type,value,x,y,along_path,straight\n";
    for (auto [name, type] : {std::pair{"RemainingDistance", TriggerType::RemainingDistance}, {"DistanceToTarget", TriggerType::DistanceToTarget}}) {
        s.home();
        Recorder recorder(s);
        Motion::CenterAndEndCircularIntplCommand arc;
        arc.axis[0] = 2; arc.axis[1] = 3;
        arc.centerPos[0] = 200; arc.centerPos[1] = 0;
        arc.endPos[0] = 400; arc.endPos[1] = 0;
        arc.clockwise = true;
        arc.profile = Profile::SetupTrapezoidal(500, 5000, 5000);
        check(s.core.motion->StartCircularIntplPos(&arc), "StartCircularIntplPos");
        auto next = s.to(1, 100);
        next.SetTrigger(Trigger(2, type, 200));
        check(s.core.motion->StartPos(&next), "StartPos");
        s.idle(2);
        s.idle(1);
        const auto& rows = recorder.finish();
        const auto& r = rows[first(rows, [](auto& r) { return r.pos[1] > 0; }) - 1];
        const double angle = std::atan2(std::abs(r.pos[3]), r.pos[2] - 200);
        arc_file << name << ",200," << r.pos[2] << ',' << r.pos[3] << ',' << angle * 200 << ',' << std::hypot(400 - r.pos[2], r.pos[3]) << '\n';
        std::cout << "  arc " << name << ": fires at (" << r.pos[2] << ", " << r.pos[3] << "), along " << angle * 200 << ", straight " << std::hypot(400 - r.pos[2], r.pos[3]) << '\n';
    }

    // What happens to a waiting axis.
    std::cout << "  waiting axis\n";
    auto wait_for = [&](const std::string& what, const std::function<void(Motion::PosCommand&)>& act) {
        s.home();
        Recorder recorder(s);
        s.move(0, 1000);
        auto next = s.to(1, 200);
        next.SetTrigger(Trigger(0, TriggerType::RemainingDistance, 200));
        check(s.core.motion->StartPos(&next), "StartPos");
        s.until("position 300", [&] { return s.axis(0).posCmd > 300; });
        const auto waiting = s.axis(1);
        act(next);
        std::this_thread::sleep_for(10ms);
        const auto after = s.axis(1);
        s.idle(0);
        s.idle(1);
        const auto& rows = recorder.finish();
        const int fire = first(rows, [](auto& r) { return std::abs(r.pos[1]) > 0; });
        std::cout << "    " << what << ": waiting opState " << waiting.opState << " detail " << waiting.detailOpState << ", then opState " << after.opState << " detail "
                  << after.detailOpState << ", axis 1 starts when axis 0 is at " << (fire < 0 ? -1 : rows[fire - 1].pos[0]) << ", ends at " << rows.back().pos[1] << '\n';
    };
    wait_for("nothing", [](auto&) {});
    wait_for("ClearTrigger on the sent object", [](auto& c) { c.ClearTrigger(); });
    wait_for("Stop(1)", [&](auto&) { show("Stop(1)", s.core.motion->Stop(1)); });
    wait_for("new StartPos without a trigger", [&](auto&) { auto c = s.to(1, 50); show("StartPos", s.core.motion->StartPos(&c)); });
    wait_for("new StartPos with another trigger", [&](auto&) { auto c = s.to(1, 50); c.SetTrigger(Trigger(0, TriggerType::RemainingDistance, 400)); show("StartPos", s.core.motion->StartPos(&c)); });
    wait_for("OverridePos(1, 80)", [&](auto&) { auto c = s.to(1, 80); show("OverridePos", s.core.motion->OverridePos(&c)); });
    wait_for("SetServoOn(1, false)", [&](auto&) { show("SetServoOn", s.core.axisControl->SetServoOn(1, false)); });
    check(s.core.axisControl->SetServoOn(1, true, timeout_ms), "SetServoOn");
    s.until("servo on", [&] { return s.axis(1).servoOn; });

    // Input 0.0 AND the remaining distance of axis 0.
    std::cout << "  input AND remaining distance\n";
    for (double on_at : {300.0, 900.0, -1.0}) {
        s.home();
        s.input(0, false);
        Recorder recorder(s);
        s.move(0, 1000);
        TriggerEvents t;
        t.numEvents = 3;
        t.event[0].inputFunction = TriggerEventInputFunction::IOBit;
        t.event[0].input.ioBit = {0, 0, false, IOSourceType::Input};
        t.event[0].outputFunction = TriggerEventOutputFunction::SetReg;
        t.event[0].output.setReg.regNumber = 0;
        t.event[1].inputFunction = TriggerEventInputFunction::RemainingDistance;
        t.event[1].input.remainingDistance.axis = 0;
        t.event[1].input.remainingDistance.distance = 200;
        t.event[1].outputFunction = TriggerEventOutputFunction::SetReg;
        t.event[1].output.setReg.regNumber = 1;
        t.event[2].inputFunction = TriggerEventInputFunction::AndReg;
        t.event[2].input.andReg.regNumber[0] = 0;
        t.event[2].input.andReg.regNumber[1] = 1;
        t.event[2].outputFunction = TriggerEventOutputFunction::TriggerMotion;
        auto next = s.to(1, 200);
        check(s.core.motion->StartPos(&next, &t), "StartPos with trigger events");
        if (on_at > 0) { s.until("position", [&] { return s.axis(0).posCmd > on_at; }); s.input(0, true); }
        s.idle(0);
        if (on_at < 0) { std::this_thread::sleep_for(200ms); s.input(0, true); }
        s.idle(1);
        const auto& rows = recorder.finish();
        const int on = first(rows, [](auto& r) { return r.in & 1; });
        const int fire = first(rows, [](auto& r) { return r.pos[1] > 0; }) - 1;
        std::cout << "    input on at " << rows[on].pos[0] << ", axis 1 starts at " << rows[fire].pos[0] << ", " << rows[fire].cycle - rows[on].cycle << " cycles after the input\n";
    }
    s.input(0, false);

    std::cout << "  refused settings\n";
    s.home();
    auto refuse = [&](const std::string& what, Trigger t) {
        auto c = s.to(1, 10);
        c.SetTrigger(t);
        const int code = s.core.motion->StartPos(&c);
        std::this_thread::sleep_for(50ms);
        std::cout << "    " << what << " -> " << code << ", axis 1 at " << s.axis(1).posCmd << '\n';
        s.core.motion->Stop(1);
        s.home();
    };
    refuse("trigger axis 1000", Trigger(1000, TriggerType::RemainingTime, 0));
    refuse("trigger axis -1", Trigger(-1, TriggerType::RemainingTime, 0));
    refuse("RemainingTime -5", Trigger(0, TriggerType::RemainingTime, -5));
    TriggerEvents many;
    many.numEvents = 9;
    auto c = s.to(1, 10);
    show("numEvents 9", s.core.motion->StartPos(&c, &many));
    many.numEvents = 0;
    show("numEvents 0", s.core.motion->StartPos(&c, &many));
    std::this_thread::sleep_for(50ms);
    std::cout << "  axis 1 at " << s.axis(1).posCmd << '\n';
}

// ---------------------------------------------------------------- event

IOEventInput bit_input(int bit, bool invert = false) {
    IOEventInput in;
    in.inputFunction = IOEventInput::IOBit;
    in.input.ioBit = {0, static_cast<unsigned char>(bit), invert, IOSourceType::Input};
    return in;
}
IOEventOutput bit_output(int bit, bool set_off, bool invert = false) {
    IOEventOutput out;
    out.outputFunction = IOEventOutput::SetIOOutBit;
    out.output.setIOOutBit.byteAddress = 0;
    out.output.setIOOutBit.bitAddress = bit;
    out.output.setIOOutBit.invert = invert;
    out.output.setIOOutBit.setOffState = set_off;
    return out;
}
EventOption option(bool enable = true, bool disable_after = false, bool single = false) {
    EventOption o;
    o.enable = enable; o.disableAfterActivate = disable_after; o.singleShot = single;
    return o;
}
int event_count(Session& s) {
    AllEventID ids;
    check(s.event.GetAllEventID(&ids), "GetAllEventID");
    return ids.count;
}
void clear_events(Session& s) {
    check(s.event.ClearAllEvent(), "ClearAllEvent");
    for (int i = 0; i < 4; ++i) s.input(i, false);
    unsigned char zero = 0;
    check(s.io.SetOutBytes(0, 1, &zero), "clear outputs");
    std::this_thread::sleep_for(20ms);
}

void event(Session& s) {
    std::cout << "event\n";
    const EventOption defaults;
    std::cout << "  EventOption(): enable " << defaults.enable << ", singleShot " << defaults.singleShot << ", disableAfterActivate " << defaults.disableAfterActivate << '\n';

    // A sensor (input 0.0) turns on three times. The event writes output 0.0.
    struct Case { const char* name; bool set_off, disable_after, single; };
    auto trace = s.create("event-options.csv");
    trace << "case,ms,input,output\n";
    for (const Case& c : {Case{"setOffState", true, false, false}, {"keep", false, false, false}, {"disableAfterActivate", true, true, false}, {"singleShot", true, false, true}}) {
        clear_events(s);
        auto in = bit_input(0);
        auto out = bit_output(0, c.set_off);
        auto o = option(true, c.disable_after, c.single);
        int id = -1;
        check(s.event.SetEvent(&id, &in, &out, &o), "SetEvent");
        Recorder recorder(s);
        for (int i = 0; i < 3; ++i) {
            s.input(0, true);
            std::this_thread::sleep_for(60ms);
            s.input(0, false);
            std::this_thread::sleep_for(60ms);
        }
        const auto& rows = recorder.finish();
        const int begin = first(rows, [](auto& r) { return r.in & 1; });
        int last_in = -1, last_out = -1;
        for (int i = std::max(0, begin - 20); i < int(rows.size()); ++i) {
            const int a = rows[i].in & 1, b = rows[i].out & 1;
            if (a != last_in || b != last_out) trace << c.name << ',' << rows[i].cycle - rows[begin].cycle << ',' << a << ',' << b << '\n';
            last_in = a; last_out = b;
        }
        EventOption now;
        const int got = s.event.GetEventOption(id, &now);
        std::cout << "  " << c.name << ": id " << id << ", events left " << event_count(s) << ", GetEventOption " << got << " enable " << now.enable << ", EnableEvent " << s.event.EnableEvent(id, true) << '\n';
    }

    // Does an event act when it is enabled while the condition already holds?
    std::cout << "  condition already true\n";
    for (int kind = 0; kind < 3; ++kind) {
        clear_events(s);
        s.input(0, true);
        std::this_thread::sleep_for(20ms);
        auto in = bit_input(0);
        auto out = bit_output(0, false);
        auto o = option(kind == 1);
        int id = -1;
        check(kind == 0 ? s.event.SetEvent(&id, &in, &out) : s.event.SetEvent(&id, &in, &out, &o), "SetEvent");
        std::this_thread::sleep_for(20ms);
        std::cout << "    " << (kind == 0 ? "no option" : kind == 1 ? "enable = true" : "enable = false") << ": output " << s.out_bit(0);
        if (kind != 1) {
            check(s.event.EnableEvent(id, true), "EnableEvent");
            std::this_thread::sleep_for(20ms);
            std::cout << ", after EnableEvent: output " << s.out_bit(0);
        }
        // The output is cleared by the application while the condition stays true.
        check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
        std::this_thread::sleep_for(20ms);
        std::cout << ", cleared by the app: output " << s.out_bit(0);
        check(s.event.EnableEvent(id, true), "EnableEvent");
        std::this_thread::sleep_for(20ms);
        std::cout << ", EnableEvent again: output " << s.out_bit(0) << '\n';
    }

    // Two conditions: sensor AND door. The ID order decides the delay.
    std::cout << "  AndEvent\n";
    for (bool and_first : {false, true}) {
        for (bool enable_inputs : {true, false}) {
            clear_events(s);
            auto sensor = bit_input(0), door = bit_input(1);
            EventApiEventOutput none;
            none.outputFunction = EventApiEventOutput::None;
            EventApiEventInput both;
            both.inputFunction = EventApiEventInput::AndEvent;
            const unsigned a = and_first ? 1 : 0, b = and_first ? 2 : 1, c = and_first ? 0 : 2;
            both.input.andEvent.eventID[0] = a; both.input.andEvent.eventID[1] = b;
            both.input.andEvent.invert[0] = both.input.andEvent.invert[1] = both.input.andEvent.invertResult = false;
            auto out = bit_output(0, true);
            auto on = option(), parts = option(enable_inputs);
            int id;
            check(s.event.SetEvent(&id, &sensor, &none, a, &parts), "SetEvent(sensor)");
            check(s.event.SetEvent(&id, &door, &none, b, &parts), "SetEvent(door)");
            check(s.event.SetEvent(&id, &both, &out, c, &on), "SetEvent(and)");
            Recorder recorder(s);
            s.input(0, true);
            std::this_thread::sleep_for(30ms);
            s.input(1, true);
            std::this_thread::sleep_for(30ms);
            const auto& rows = recorder.finish();
            const int in = first(rows, [](auto& r) { return (r.in & 3) == 3; });
            const int fired = first(rows, [](auto& r) { return r.out & 1; });
            std::cout << "    and-event ID " << c << ", parts " << (enable_inputs ? "enabled" : "disabled") << ": output "
                      << (fired < 0 ? "stays off" : std::to_string(rows[fired].cycle - rows[in].cycle) + " cycles after both inputs") << '\n';
        }
    }

    // Changing the parts of an event.
    std::cout << "  changing and reading\n";
    {
        clear_events(s);
        auto in = bit_input(0);
        auto out = bit_output(0, true);
        auto o = option();
        int id = -1, second = -1;
        check(s.event.SetEvent(&id, &in, &out, 10, &o), "SetEvent");
        show("SetEvent with the same ID", s.event.SetEvent(&second, &in, &out, 10, &o));
        show("SetEvent with ID 512", s.event.SetEvent(&second, &in, &out, 512, &o));
        auto other = bit_input(1);
        auto other_out = bit_output(1, true);
        show("SetEventInput while enabled", s.event.SetEventInput(id, &other));
        show("SetEventOutput while enabled", s.event.SetEventOutput(id, &other_out));
        show("EnableEvent(false)", s.event.EnableEvent(id, false));
        std::this_thread::sleep_for(5ms);
        show("SetEventInput while disabled", s.event.SetEventInput(id, &other));
        show("SetEventOutput while disabled", s.event.SetEventOutput(id, &other_out));
        show("EnableEvent(true)", s.event.EnableEvent(id, true));
        s.input(1, true);
        std::this_thread::sleep_for(20ms);
        std::cout << "  input 0.1 on: output 0.1 " << s.out_bit(1) << '\n';
        IOEventInput got_in;
        IOEventOutput got_out;
        CoreMotionEventInput wrong;
        int input_module = 0, output_module = 0;
        show("GetEvent", s.event.GetEvent(id, &got_in, &got_out));
        std::cout << "    input bit " << int(got_in.input.ioBit.bitAddress) << ", output bit " << int(got_out.output.setIOOutBit.bitAddress) << '\n';
        show("GetEventInput with another class", s.event.GetEventInput(id, &wrong));
        show("GetEventOutput", s.event.GetEventOutput(id, &got_out));
        show("GetEventModuleId", s.event.GetEventModuleId(id, &input_module, &output_module));
        std::cout << "    modules " << input_module << ", " << output_module << '\n';
        show("RemoveEvent", s.event.RemoveEvent(id));
        show("RemoveEvent again", s.event.RemoveEvent(id));
        show("EnableEvent after RemoveEvent", s.event.EnableEvent(id, true));
        std::cout << "  output 0.1 after RemoveEvent " << s.out_bit(1) << '\n';
        s.input(1, false);
        std::this_thread::sleep_for(20ms);
        std::cout << "  input 0.1 off after RemoveEvent: output 0.1 " << s.out_bit(1) << '\n';
        clear_events(s);
        int made = 0, code = 0;
        while ((code = s.event.SetEvent(&second, &in, &out)) == 0) ++made;
        std::cout << "  " << made << " events, then " << code << '\n';
    }

    // Who owns an event?
    std::cout << "  lifetime\n";
    {
        clear_events(s);
        auto in = bit_input(0);
        auto out = bit_output(0, true);
        auto o = option();
        int id = -1, device = -1;
        {
            Device other(s.sdk);
            check(other.api.GetDeviceID(&device), "GetDeviceID");
            check(other.event.SetEvent(&id, &in, &out, &o), "SetEvent");
            // Turn on output 0.2 when that device is closed.
            EventApiEventInput closed;
            closed.inputFunction = EventApiEventInput::DeviceCloseEvent;
            closed.input.deviceCloseEvent.deviceId = device;
            auto alarm = bit_output(2, false);
            int close_id;
            check(s.event.SetEvent(&close_id, &closed, &alarm, &o), "SetEvent(close)");
            std::this_thread::sleep_for(20ms);
            std::cout << "    while the device is open: output 0.2 " << s.out_bit(2) << '\n';
        }
        std::this_thread::sleep_for(50ms);
        std::cout << "    after CloseDevice: events " << event_count(s) << ", output 0.2 " << s.out_bit(2) << '\n';
        s.input(0, true);
        std::this_thread::sleep_for(20ms);
        std::cout << "    input on after CloseDevice: output " << s.out_bit(0) << '\n';
        s.input(0, false);
        check(s.api.StopCommunication(timeout_ms), "StopCommunication");
        std::cout << "    communication stopped: events " << event_count(s) << '\n';
        s.start();
        s.input(0, true);
        std::this_thread::sleep_for(20ms);
        std::cout << "    communication restarted: events " << event_count(s) << ", input on: output " << s.out_bit(0) << '\n';
    }
    clear_events(s);
}

// ---------------------------------------------------------------- probe

void probe(Session& s) {
    std::cout << "probe\n";
    using Mode = EventControl::TouchProbeMode;
    clear_events(s);

    // The mark is seen by input 0.0. Channel 0 latches its rising edge, channel 1 its falling edge. Channel 2 latches axis 1.
    auto file = s.create("probe-speed.csv");
    file << "velocity,direction,trial,command,feedback,previous_feedback,latched,axis1_feedback,axis1_latched\n" << std::setprecision(10);
    for (double velocity : {1000.0, 5000.0}) for (int direction : {1, -1}) for (int trial = 1; trial <= 3; ++trial) {
        s.home();
        const double from = direction > 0 ? 0 : 3000, to = 3000 - from;
        s.move(0, from, 5000); s.move(1, from / 2, 5000);
        s.idle(0); s.idle(1);
        check(s.event.SetSoftwareTouchProbe(0, true, 0, 0, 0, true, Mode::LatchFirst), "SetSoftwareTouchProbe");
        check(s.event.SetSoftwareTouchProbe(1, true, 0, 0, 0, false, Mode::LatchFirst), "SetSoftwareTouchProbe");
        check(s.event.SetSoftwareTouchProbe(2, true, 1, 0, 0, true, Mode::LatchFirst), "SetSoftwareTouchProbe");
        std::this_thread::sleep_for(5ms);
        Recorder recorder(s);
        s.move(0, to, velocity); s.move(1, to / 2, velocity / 2);
        s.until("mark", [&] { return direction * (s.axis(0).posCmd - 1500) > 0; });
        s.input(0, true);
        std::this_thread::sleep_for(30ms);
        s.input(0, false);
        s.idle(0); s.idle(1);
        bool latched[3];
        double value[3];
        for (int i = 0; i < 3; ++i) check(s.event.GetSoftwareTouchProbeCounterValue(i, &latched[i], &value[i]), "GetSoftwareTouchProbeCounterValue");
        const auto& rows = recorder.finish();
        const int on = first(rows, [](auto& r) { return r.in & 1; });
        const int off = first(rows, [](auto& r) { return !(r.in & 1); }, on);
        file << velocity << ',' << (direction > 0 ? "forward" : "backward") << ',' << trial << ',' << rows[on].pos[0] << ',' << rows[on].feedback[0] << ',' << rows[on - 1].feedback[0] << ',' << value[0] << ',' << rows[on].feedback[1] << ',' << value[2] << '\n';
        std::cout << "  v " << velocity * direction << ": input on at " << rows[on].pos[0] << " feedback " << rows[on].feedback[0] << " latched " << value[0] << " (" << latched[0] << "), off at " << rows[off].pos[0]
                  << " latched " << value[1] << " (" << latched[1] << "), axis 1 feedback " << rows[on].feedback[1] << " latched " << value[2] << '\n';
    }

    // The order of enabling, latching, and reading.
    std::cout << "  states\n";
    s.home();
    auto print = [&](const std::string& what) {
        bool latched;
        check(s.event.IsSoftwareTouchProbeLatched(0, &latched), "IsSoftwareTouchProbeLatched");
        std::cout << "    " << what << ": latched " << latched << '\n';
    };
    auto pulse = [&] { s.input(0, true); std::this_thread::sleep_for(10ms); s.input(0, false); std::this_thread::sleep_for(10ms); };
    auto value = [&] {
        bool latched; double v;
        check(s.event.GetSoftwareTouchProbeCounterValue(0, &latched, &v), "GetSoftwareTouchProbeCounterValue");
        std::cout << "    read: latched " << latched << " value " << v << '\n';
    };
    check(s.event.SetSoftwareTouchProbe(0, true, 0, 0, 0, true, Mode::LatchFirst), "SetSoftwareTouchProbe");
    s.move(0, 100); s.idle(0); pulse(); print("pulse at 100");
    check(s.event.EnableSoftwareTouchProbe(0, false), "EnableSoftwareTouchProbe");
    std::this_thread::sleep_for(5ms); print("disabled");
    s.move(0, 200); s.idle(0); pulse(); print("pulse at 200 while disabled");
    check(s.event.EnableSoftwareTouchProbe(0, true), "EnableSoftwareTouchProbe");
    std::this_thread::sleep_for(5ms); print("enabled again");
    value(); value();
    s.move(0, 300); s.idle(0); pulse(); print("pulse at 300");
    check(s.event.SetSoftwareTouchProbe(0, true, 0, 0, 0, true, Mode::LatchFirst), "SetSoftwareTouchProbe");
    std::this_thread::sleep_for(5ms); print("SetSoftwareTouchProbe again");
    value();
    bool enabled, logic; int axis, byte, bit; Mode::T mode;
    check(s.event.GetSoftwareTouchProbe(0, &enabled, &axis, &byte, &bit, &logic, &mode), "GetSoftwareTouchProbe");
    std::cout << "    settings: enabled " << enabled << " axis " << axis << " address " << byte << '.' << bit << " logic " << logic << " mode " << mode << '\n';
    show("channel 64", s.event.SetSoftwareTouchProbe(64, true, 0, 0, 0, true, Mode::LatchFirst));
    show("axis 1000", s.event.SetSoftwareTouchProbe(3, true, 1000, 0, 0, true, Mode::LatchFirst));
    show("input byte 8000", s.event.SetSoftwareTouchProbe(3, true, 0, 8000, 0, true, Mode::LatchFirst));
    show("read a channel that was never set", [&] { bool l; double v; return s.event.GetSoftwareTouchProbeCounterValue(40, &l, &v); }());
    for (int i = 0; i < 3; ++i) check(s.event.EnableSoftwareTouchProbe(i, false), "EnableSoftwareTouchProbe");

    // The drive latches its own encoder. Simulation can give that value.
    std::cout << "  hardware\n";
    for (Mode::T m : {Mode::LatchFirst, Mode::LatchLast}) {
        std::cout << "   " << (m == Mode::LatchFirst ? "LatchFirst" : "LatchLast") << '\n';
        auto status = [&](const std::string& what) {
            auto h = std::make_unique<EventControl::HardwareTouchProbeStatus>();
            const int code = s.event.GetHardwareTouchProbeStatus(0, h.get());
            std::cout << "    " << what << " -> " << code << ": enabled " << h->enabled << " latched " << h->latched << " count " << h->latchedValueCount;
            for (unsigned i = 0; i < std::min(h->latchedValueCount, 4u); ++i) std::cout << " [" << h->latchedValue[i] << ", " << h->latchedPos[i] << ']';
            std::cout << '\n';
        };
        show("SetHardwareTouchProbe", s.event.SetHardwareTouchProbe(0, true, m, EventControl::TouchProbeSource::TouchProbe, 0));
        std::this_thread::sleep_for(20ms); status("set");
        show("SetTouchProbe0Detected(1234)", s.simu.SetTouchProbe0Detected(0, 1234));
        std::this_thread::sleep_for(20ms); status("detected");
        show("ClearTouchProbe0Detected", s.simu.ClearTouchProbe0Detected(0));
        std::this_thread::sleep_for(20ms); status("cleared in Simulation");
        show("SetTouchProbe0Detected(2345)", s.simu.SetTouchProbe0Detected(0, 2345));
        std::this_thread::sleep_for(20ms); status("detected again");
        show("ClearTouchProbe0Detected", s.simu.ClearTouchProbe0Detected(0));
        show("EnableHardwareTouchProbe(false)", s.event.EnableHardwareTouchProbe(0, false));
        std::this_thread::sleep_for(20ms); status("disabled");
        show("EnableHardwareTouchProbe(true)", s.event.EnableHardwareTouchProbe(0, true));
        std::this_thread::sleep_for(20ms); status("enabled");
        show("SetTouchProbe0Detected(3456)", s.simu.SetTouchProbe0Detected(0, 3456));
        std::this_thread::sleep_for(20ms); status("detected after enabling");
        show("ClearTouchProbe0Detected", s.simu.ClearTouchProbe0Detected(0));
        show("EnableHardwareTouchProbe(false)", s.event.EnableHardwareTouchProbe(0, false));
        std::this_thread::sleep_for(20ms);
    }
    // With 10 pulses per user unit, the latched position is converted.
    s.home();
    check(s.core.config->SetGearRatio(0, 10, 1), "SetGearRatio");
    std::this_thread::sleep_for(20ms);
    check(s.event.SetHardwareTouchProbe(0, true, Mode::LatchFirst, EventControl::TouchProbeSource::TouchProbe, 0), "SetHardwareTouchProbe");
    std::this_thread::sleep_for(20ms);
    check(s.simu.SetTouchProbe0Detected(0, 1234), "SetTouchProbe0Detected");
    std::this_thread::sleep_for(20ms);
    {
        auto h = std::make_unique<EventControl::HardwareTouchProbeStatus>();
        check(s.event.GetHardwareTouchProbeStatus(0, h.get()), "GetHardwareTouchProbeStatus");
        std::cout << "    10 pulses per unit: value " << h->latchedValue[0] << ", position " << h->latchedPos[0] << '\n';
    }
    s.simu.ClearTouchProbe0Detected(0);
    s.event.EnableHardwareTouchProbe(0, false);
    check(s.core.config->SetGearRatio(0, 1, 1), "SetGearRatio");
    show("hardware channel 2", s.event.SetHardwareTouchProbe(0, true, Mode::LatchFirst, EventControl::TouchProbeSource::TouchProbe, 2));
}

// ---------------------------------------------------------------- pso

void pso(Session& s) {
    std::cout << "pso\n";
    clear_events(s);
    // A setting right after StopPSO can return PrevSettingsBeingApplied, so every stop here waits a few cycles.
    auto stop = [&](int channel) { check(s.event.StopPSO(channel), "StopPSO"); std::this_thread::sleep_for(5ms); };
    EventControl::ComparatorSource source(Source::PosCommand, 0);
    auto output = [](int bit, bool invert = false) { return EventControl::PSOOutput(EventControl::PSOOutputType::IOOutput, 0, bit, invert); };
    double points[] = {100, 200, 300};

    // Five comparisons on one round trip.
    const std::pair<const char*, Comparison::T> types[] = {{"Equal", Comparison::Equal}, {"PositiveDirection", Comparison::PositiveDirection},
        {"NegativeDirection", Comparison::NegativeDirection}, {"MoreThan", Comparison::MoreThan}, {"LessThan", Comparison::LessThan}};
    s.home();
    for (int i = 0; i < 5; ++i) {
        auto o = output(i);
        check(s.event.SetPSOConfig(i, types[i].second, &source, &o, 20), "SetPSOConfig");
        check(s.event.SetPSOMultipleData(i, 3, points), "SetPSOMultipleData");
    }
    {
        Recorder recorder(s);
        for (int i = 0; i < 5; ++i) check(s.event.StartPSO(i), "StartPSO");
        std::this_thread::sleep_for(50ms);
        s.move(0, 400, 500); s.idle(0);
        std::this_thread::sleep_for(100ms);
        s.move(0, 0, 500); s.idle(0);
        std::this_thread::sleep_for(50ms);
        for (int i = 0; i < 5; ++i) stop(i);
        const auto& rows = recorder.finish();
        const int begin = first(rows, [](auto& r) { return r.pos[0] > 0; }) - 1;
        auto edges = s.create("pso-comparison.csv");
        edges << "comparison,on_ms,off_ms,on_position,off_position\n";
        for (int i = 0; i < 5; ++i) {
            int on = first(rows, [&](auto& r) { return r.out >> i & 1; });
            while (on >= 0) {
                int off = first(rows, [&](auto& r) { return !(r.out >> i & 1); }, on);
                const bool open = off < 0;  // Still on when the recording ends.
                if (open) off = rows.size() - 1;
                edges << types[i].first << ',' << rows[on].cycle - rows[begin].cycle << ',' << rows[off].cycle - rows[begin].cycle << ',' << rows[on].pos[0] << ',' << rows[off].pos[0] << '\n';
                on = open ? -1 : first(rows, [&](auto& r) { return r.out >> i & 1; }, off);
            }
        }
        auto path = s.create("pso-position.csv");
        path << "ms,position\n";
        for (int i = std::max(0, begin - 50); i < int(rows.size()); i += 10) path << rows[i].cycle - rows[begin].cycle << ',' << rows[i].pos[0] << '\n';
        std::cout << "  after StopPSO, output byte " << rows.back().out << '\n';
    }

    // The status while passing three points, and the index of points set by an interval.
    std::cout << "  points\n";
    for (bool interval : {false, true}) {
        s.home();
        auto o = output(0);
        check(s.event.SetPSOConfig(0, Comparison::Equal, &source, &o, 20), "SetPSOConfig");
        if (interval) check(s.event.SetPSOIntervalData(0, 0, 300, 100), "SetPSOIntervalData");
        else check(s.event.SetPSOMultipleData(0, 3, points), "SetPSOMultipleData");
        check(s.event.StartPSO(0), "StartPSO");
        std::cout << "    " << (interval ? "interval" : "multiple") << ": index";
        for (double target : {50.0, 150.0, 250.0, 350.0}) {
            s.move(0, target); s.idle(0);
            EventControl::PSOStatus status;
            check(s.event.GetPSOStatus(0, &status), "GetPSOStatus");
            std::cout << ' ' << status.activeDataIndex;
        }
        double got[200], a, b, step;
        int count = -1;
        const int data = s.event.GetPSOData(0, &count, got, 200);
        std::cout << ", GetPSOData " << data << " count " << count;
        count = -1;
        const int counted = s.event.GetPSODataCount(0, &count);
        std::cout << ", GetPSODataCount " << counted << " count " << count << ", GetPSOIntervalData " << s.event.GetPSOIntervalData(0, &a, &b, &step) << '\n';
        // Changing a running channel.
        show("SetPSOConfig while running", s.event.SetPSOConfig(0, Comparison::Equal, &source, &o, 20));
        show("SetPSOSingleData while running", s.event.SetPSOSingleData(0, 100));
        stop(0);
        std::this_thread::sleep_for(5ms);
    }
    std::vector<double> many(129);
    for (int i = 0; i < 129; ++i) many[i] = i;
    show("128 points", settled([&] { return s.event.SetPSOMultipleData(0, 128, many.data()); }));
    show("129 points", settled([&] { return s.event.SetPSOMultipleData(0, 129, many.data()); }));
    show("interval 0", settled([&] { return s.event.SetPSOIntervalData(0, 0, 100, 0); }));
    show("interval from 300 to 0, step -100", settled([&] { return s.event.SetPSOIntervalData(0, 300, 0, -100); }));
    show("channel 64", s.event.SetPSOSingleData(64, 1));

    // A channel that was never set still runs. Its default output is output 0.0.
    s.home();
    show("StartPSO without a setting", s.event.StartPSO(30));
    show("StopPSO at once", s.event.StopPSO(30));
    std::this_thread::sleep_for(5ms);
    {
        EventControl::PSOStatus status;
        check(s.event.GetPSOStatus(30, &status), "GetPSOStatus");
        std::cout << "    enabled " << status.enabled;
        check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
        std::this_thread::sleep_for(5ms);
        std::cout << ", SetOutBit(0, 0, 1): output " << s.out_bit(0);
        stop(30);
        check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
        std::this_thread::sleep_for(5ms);
        std::cout << ", after StopPSO: output " << s.out_bit(0) << '\n';
        check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
    }

    // Starting the channel when the axis already stands on a point.
    std::cout << "  start on a point\n";
    for (bool allow : {false, true}) {
        s.home();
        s.move(0, 100); s.idle(0);
        auto o = output(0);
        EventControl::PSOOption opt;
        opt.allowTriggerOnStart = allow;
        check(s.event.SetPSOConfig(0, Comparison::Equal, &source, &o, 20, &opt), "SetPSOConfig");
        check(s.event.SetPSOSingleData(0, 100), "SetPSOSingleData");
        Recorder recorder(s);
        check(s.event.StartPSO(0), "StartPSO");
        std::this_thread::sleep_for(60ms);
        const auto& rows = recorder.finish();
        int on = 0;
        for (const auto& r : rows) on += r.out & 1;
        std::cout << "    allowTriggerOnStart " << allow << ": output on for " << on << " cycles\n";
        stop(0);
    }

    // Stopping while the output is on, the inverted output, and other writers.
    std::cout << "  output ownership\n";
    {
        s.home();
        auto o = output(0);
        for (auto [name, type] : {std::pair{"Equal", Comparison::Equal}, {"MoreThan", Comparison::MoreThan}}) {
            check(s.event.SetPSOConfig(0, type, &source, &o, 0), "SetPSOConfig");
            check(s.event.SetPSOSingleData(0, 100), "SetPSOSingleData");
            check(s.event.StartPSO(0), "StartPSO");
            std::this_thread::sleep_for(5ms);
            check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
            std::this_thread::sleep_for(5ms);
            std::cout << "    " << name << ", SetOutBit(0, 0, 1) below the point: output " << s.out_bit(0) << '\n';
            stop(0);
            check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
        }
        check(s.event.SetPSOConfig(0, Comparison::MoreThan, &source, &o, 0), "SetPSOConfig");
        check(s.event.SetPSOSingleData(0, 100), "SetPSOSingleData");
        check(s.event.StartPSO(0), "StartPSO");
        s.move(0, 200); s.idle(0);
        std::cout << "    above the point: output " << s.out_bit(0);
        stop(0);
        std::this_thread::sleep_for(5ms);
        std::cout << ", after StopPSO: output " << s.out_bit(0);
        s.move(0, 0); s.idle(0);
        std::cout << ", back below the point: output " << s.out_bit(0) << '\n';
        check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
        auto inverted = output(0, true);
        check(s.event.SetPSOConfig(0, Comparison::MoreThan, &source, &inverted, 0), "SetPSOConfig");
        std::cout << "    inverted, before StartPSO: output " << s.out_bit(0);
        check(s.event.StartPSO(0), "StartPSO");
        std::this_thread::sleep_for(5ms);
        std::cout << ", after StartPSO: output " << s.out_bit(0) << '\n';
        stop(0);
        check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
        // The output mask protects bit 0.
        check(s.io.SetOutBitMaskByte(0, 0xFE), "SetOutBitMaskByte");
        check(s.io.SetOutBitMaskMode(true), "SetOutBitMaskMode");
        check(s.event.SetPSOConfig(0, Comparison::MoreThan, &source, &o, 0), "SetPSOConfig");
        s.move(0, 200); s.idle(0);
        check(s.event.StartPSO(0), "StartPSO");
        std::this_thread::sleep_for(5ms);
        std::cout << "    bit masked, above the point: output " << s.out_bit(0) << '\n';
        check(s.io.SetOutBitMaskMode(false), "SetOutBitMaskMode");
        check(s.io.SetOutBitMaskByte(0, 0xFF), "SetOutBitMaskByte");
        stop(0);
    }

    std::cout << "  lifetime\n";
    {
        s.home();
        check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
        auto o = output(0);
        {
            Device other(s.sdk);
            check(other.event.SetPSOConfig(0, Comparison::MoreThan, &source, &o, 0), "SetPSOConfig");
            check(other.event.SetPSOSingleData(0, 100), "SetPSOSingleData");
            check(other.event.StartPSO(0), "StartPSO");
        }
        s.move(0, 200); s.idle(0);
        std::cout << "    after CloseDevice, above the point: output " << s.out_bit(0) << '\n';
        check(s.api.StopCommunication(timeout_ms), "StopCommunication");
        s.start();
        std::this_thread::sleep_for(20ms);
        EventControl::PSOStatus status;
        check(s.event.GetPSOStatus(0, &status), "GetPSOStatus");
        std::cout << "    after restarting communication: enabled " << status.enabled << ", position " << s.axis(0).posCmd << ", output " << s.out_bit(0) << '\n';
        s.event.StopPSO(0);
    }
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
            if (mode == "trigger") trigger(s);
            else if (mode == "event") event(s);
            else if (mode == "probe") probe(s);
            else if (mode == "pso") pso(s);
            else throw std::runtime_error("Unknown mode: " + mode);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
