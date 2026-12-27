// Events, software touch probe, position synchronous output (PSO), trigger events, and API buffer control.
#include "harness.hpp"
#include <SimuApi.h>
#pragma comment(lib, "SimuApi.lib")

namespace {
using S = Session;
using Probe = EventControl::TouchProbeMode;
using Compare = EventControl::ComparisonType;

CoreMotionEventInput above(int axis, double position, bool negative = false) {
    CoreMotionEventInput in;
    in.inputFunction = CoreMotionEventInput::GreaterPos;
    in.input.greaterPos = {static_cast<unsigned>(axis), position, false, negative, false, false};
    return in;
}
CoreMotionEventOutput start_pos(int axis, double target, double v = speed) {
    CoreMotionEventOutput out;
    out.outputFunction = CoreMotionEventOutput::StartSinglePos;
    auto& p = out.output.startSinglePos;
    p = {};
    p.axis = axis;
    p.target = target;
    p.type = ProfileType::Trapezoidal;
    p.velocity = v;
    p.acc = p.dec = accel;
    return out;
}
EventOption once() {
    EventOption o;
    o.enable = true;
    o.disableAfterActivate = true;
    return o;
}
// Wait in engine cycles: under load the simulated cycles can lag behind wall-clock time.
void cycles(S& s, long long n) {
    const auto end = s.status().cycleCounter[0] + n;
    s.until("cycles", [=](const auto& x) { return x.cycleCounter[0] >= end; });
}
std::string number(double v) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}

// --- Software touch probe ---
// Simulated input 0.0 is mirrored to output 0.0 by an event, so the log shows when the engine saw it.
struct ProbeSetup {
    std::shared_ptr<simuApi::Simu> simu;
    void input(S& s, bool on) const {
        s.must(on ? "SetInBit(1)" : "SetInBit(0)", [&] { return simu->SetInBit(0, 0, on); });
    }
};
ProbeSetup probe(S& s, Probe::T mode) {
    ProbeSetup p{std::make_shared<simuApi::Simu>(&s.api)};
    check(p.simu->SetInBit(0, 0, 0), "SetInBit");
    s.defer([&s, p] {
        s.events_api.EnableSoftwareTouchProbe(0, false);
        p.simu->SetInBit(0, 0, 0);
        p.simu->ClearInBit(0, 0);
    });
    IOEventInput in;
    in.inputFunction = IOEventInput::IOBit;
    in.input.ioBit = {0, 0, false, IOSourceType::Input};
    IOEventOutput out;
    out.outputFunction = IOEventOutput::SetIOOutBit;
    out.output.setIOOutBit = {0, 0, false, true};
    EventOption o;
    o.enable = true;
    int id = -1;
    check(s.events_api.SetEvent(&id, &in, &out, &o), "Mirror event");
    check(s.events_api.SetSoftwareTouchProbe(0, true, 0, 0, 0, true, mode), "SetSoftwareTouchProbe");
    cycles(s, 20);
    return p;
}
void read_probe(S& s) {
    bool latched = false;
    double value = 0;
    check(s.events_api.GetSoftwareTouchProbeCounterValue(0, &latched, &value), "GetSoftwareTouchProbeCounterValue");
    s.note("latched " + std::to_string(latched) + " value " + number(value));
}

void inspect_probe(S& s, const std::string& checkpoint) {
    bool latched = false;
    check(s.events_api.IsSoftwareTouchProbeLatched(0, &latched), "IsSoftwareTouchProbeLatched");
    s.note(checkpoint + " latched " + std::to_string(latched));
}

void probe_arm(S& s, bool initially_high, bool new_edge) {
    const ProbeSetup p{std::make_shared<simuApi::Simu>(&s.api)};
    s.defer([&s, p] {
        s.events_api.EnableSoftwareTouchProbe(0, false);
        p.simu->SetInBit(0, 0, 0);
        p.simu->ClearInBit(0, 0);
    });
    p.input(s, false);
    check(s.events_api.SetSoftwareTouchProbe(0, false, 0, 0, 0, true, Probe::LatchFirst),
          "SetSoftwareTouchProbe");
    s.must("StartPos", [&] { return s.start(0, 1000); });
    s.until_pos(200);
    if (initially_high) p.input(s, true);
    s.until_pos(300);
    s.must("EnableSoftwareTouchProbe", [&] { return s.events_api.EnableSoftwareTouchProbe(0, true); });
    s.until_pos(400);
    inspect_probe(s, "after enable");
    if (initially_high && new_edge) {
        p.input(s, false);
        s.until_pos(500);
        inspect_probe(s, "after falling edge");
    }
    s.until_pos(600);
    if (new_edge) p.input(s, true);
    s.until_pos(700);
    inspect_probe(s, "final check");
    read_probe(s);
}

void probe_reenable(S& s, bool toggle) {
    const auto p = probe(s, Probe::LatchFirst);
    s.must("StartPos", [&] { return s.start(0, 1000); });
    s.until_pos(200);
    p.input(s, true);
    s.until_pos(300);
    inspect_probe(s, "first edge");
    p.input(s, false);
    s.until_pos(400);
    if (toggle) {
        s.must("DisableSoftwareTouchProbe", [&] { return s.events_api.EnableSoftwareTouchProbe(0, false); });
    }
    s.until_pos(450);
    inspect_probe(s, "before reenable");
    s.until_pos(500);
    if (toggle) {
        s.must("EnableSoftwareTouchProbe", [&] { return s.events_api.EnableSoftwareTouchProbe(0, true); });
    }
    s.until_pos(550);
    inspect_probe(s, "before second edge");
    s.until_pos(600);
    p.input(s, true);
    s.until_pos(700);
    read_probe(s);
}

// --- PSO ---
void pso(S& s, unsigned ch, Compare::T type, double from, double to, double interval, double min_duration_ms = 0) {
    EventControl::ComparatorSource source(EventControl::ComparatorSourceType::PosCommand, 0);
    EventControl::PSOOutput output(EventControl::PSOOutputType::IOOutput, 0, static_cast<unsigned char>(ch), false);
    check(s.events_api.SetPSOConfig(ch, type, &source, &output, min_duration_ms), "SetPSOConfig");
    check(s.events_api.SetPSOIntervalData(ch, from, to, interval), "SetPSOIntervalData");
    s.defer([&s, ch] { s.events_api.StopPSO(ch); });
    check(s.events_api.StartPSO(ch), "StartPSO");
}

// --- API buffer ---
void open_buffer(S& s, unsigned ch = channel, bool auto_rewind = false) {
    check(s.buffer.CreateApiBuffer(ch, 1024 * 1024), "CreateApiBuffer");
    ApiBufferOptions o;
    o.autoRewind = auto_rewind;
    check(s.buffer.SetOptions(ch, &o), "SetOptions");
    if (ch != channel) s.defer([&s, ch] { s.buffer.Halt(ch); s.buffer.FreeApiBuffer(ch); });
}
void record_buffer(S& s, const std::function<void()>& commands, unsigned ch = channel) {
    check(s.buffer.StartRecordBufferChannel(ch), "Record");
    commands();
    check(s.buffer.EndRecordBufferChannel(), "End record");
}
void execute(S& s) { s.must("Execute", [&] { return s.buffer.Execute(channel); }); }
}

static void add_events_buffers(Catalog& m) {
    for (int v : {1000, 2000, 5000}) {
        m["probe-v" + std::to_string(v)] = {1, [v](S& s) {
            const auto p = probe(s, Probe::LatchFirst);
            s.start(0, 2.0 * v, trapezoid(v, 10.0 * v));
            s.until_pos(v * 0.5);
            p.input(s, true);
            cycles(s, 50);
            read_probe(s);
        }};
    }
    const auto two_edges = [](Probe::T mode, bool read_between) {
        return [=](S& s) {
            const auto p = probe(s, mode);
            s.start(0, 1000);
            for (double x : {300, 600}) {
                s.until_pos(x);
                p.input(s, true);
                cycles(s, 30);
                if (x == 600 || read_between) read_probe(s);
                p.input(s, false);
            }
            cycles(s, 30);
            read_probe(s);
        };
    };
    m["probe-first"] = {1, two_edges(Probe::LatchFirst, false)};
    m["probe-last"] = {1, two_edges(Probe::LatchLast, false)};
    m["probe-first-read"] = {1, two_edges(Probe::LatchFirst, true)};

    m["probe-arm-low"] = {1, [](S& s) { probe_arm(s, false, true); }, true};
    m["probe-arm-high"] = {1, [](S& s) { probe_arm(s, true, false); }, true};
    m["probe-arm-reedge"] = {1, [](S& s) { probe_arm(s, true, true); }, true};

    m["probe-reenable-control"] = {1, [](S& s) { probe_reenable(s, false); }, true};
    m["probe-reenable-toggle"] = {1, [](S& s) { probe_reenable(s, true); }, true};

    // 100 points, 10 apart, all passed at constant speed.
    for (int v : {2000, 9000, 20000}) {
        m["pso-v" + std::to_string(v)] = {1, [v](S& s) {
            pso(s, 0, Compare::Equal, 1495, 2495, 10);
            s.start(0, 4000, trapezoid(v, 200000));
        }};
    }
    for (int width_ms : {0, 3, 8}) {
        m["pso-width-" + std::to_string(width_ms)] = {1, [width_ms](S& s) {
            pso(s, 0, Compare::Equal, 500, 511, 5, width_ms);
            s.must("StartPos", [&] { return s.start(0, 1000); });
            s.until_pos(999);
            s.until_idle();
        }};
    }
    const auto round_trip = [](double far_end) {
        return [=](S& s) {
            pso(s, 0, Compare::Equal, 0, 500, 100);
            pso(s, 1, Compare::PositiveDirection, 0, 500, 100);
            pso(s, 2, Compare::NegativeDirection, 0, 500, 100);
            s.start(0, far_end);
            s.until_pos(far_end - 0.001);
            s.until_idle();
            cycles(s, 30);
            s.start(0, 0);
        };
    };
    m["pso-return-700"] = {1, round_trip(700)};
    m["pso-return-500"] = {1, round_trip(500)};

    // Axis 0 passes 300 upward three times; each trigger moves axis 1 by +100.
    const auto option = [](bool single, bool disable) {
        return [=](S& s) {
            auto in = above(0, 300);
            auto out = start_pos(1, 100);
            out.outputFunction = CoreMotionEventOutput::StartSingleMov;
            out.output.startSingleMov = {};
            auto& p = out.output.startSingleMov;
            p.axis = 1;
            p.target = 100;
            p.type = ProfileType::Trapezoidal;
            p.velocity = speed;
            p.acc = p.dec = accel;
            EventOption o;
            o.enable = true;
            o.singleShot = single;
            o.disableAfterActivate = disable;
            int id = -1;
            s.must("SetEvent", [&] { return s.events_api.SetEvent(&id, &in, &out, &o); });
            for (int pass = 1; pass <= 3; ++pass) {
                if (pass == 3) s.call("EnableEvent", [&] { return s.events_api.EnableEvent(id, true); });
                s.start(0, 500);
                s.until_pos(499.999);
                s.settle();
                s.start(0, 0);
                s.settle();
            }
        };
    };
    m["evopt-none"] = {2, option(false, false)};
    m["evopt-disable"] = {2, option(false, true)};
    m["evopt-single"] = {2, option(true, false)};

    // Two events with the same condition command axis 1 to opposite sides.
    const auto same_cycle = [](int id_plus, int id_minus, bool plus_first) {
        return [=](S& s) {
            auto in = above(0, 500);
            auto plus = start_pos(1, 300), minus = start_pos(1, -300);
            auto o = once();
            const auto set = [&](bool p) {
                int id = -1;
                s.must(std::string("SetEvent(") + (p ? "+300" : "-300") + ",id " + std::to_string(p ? id_plus : id_minus) + ")",
                       [&] { return s.events_api.SetEvent(&id, &in, p ? &plus : &minus, p ? id_plus : id_minus, &o); });
            };
            set(plus_first);
            set(!plus_first);
            cycles(s, 10);
            s.start(0, 1000);
        };
    };
    m["evid-plus1-minus2"] = {2, same_cycle(1, 2, true)};
    m["evid-plus2-minus1"] = {2, same_cycle(2, 1, true)};
    m["evid-plus2-minus1-late"] = {2, same_cycle(2, 1, false)};

    // Event A starts axis 1 at axis 0 = 200. Event B stops it at axis 1 = 200 with a slow deceleration.
    // Event C sends it back at axis 0 = 500, while it is still slowing down.
    const auto chain = [](bool restart) {
        return [=](S& s) {
            Motion::PosCommand slow;
            auto o = once();
            int id = -1;
            auto in_a = above(0, 200);
            auto out_a = start_pos(1, 1000);
            out_a.output.startSinglePos.dec = 2000;
            s.must("SetEvent(start)", [&] { return s.events_api.SetEvent(&id, &in_a, &out_a, &o); });
            auto in_b = above(1, 200);
            CoreMotionEventOutput out_b;
            out_b.outputFunction = CoreMotionEventOutput::StopSingleAxis;
            out_b.output.stopSingleAxis.axis = 1;
            s.must("SetEvent(stop)", [&] { return s.events_api.SetEvent(&id, &in_b, &out_b, &o); });
            if (restart) {
                auto in_c = above(0, 600);
                auto out_c = start_pos(1, 0);
                s.must("SetEvent(return)", [&] { return s.events_api.SetEvent(&id, &in_c, &out_c, &o); });
            }
            cycles(s, 10);
            s.start(0, 1000);
        };
    };
    m["evchain-stop"] = {2, chain(false)};
    m["evchain-return"] = {2, chain(true)};

    // --- Trigger events: axis 0 is fast, axis 1 is slow, axis 2 waits for both or either ---
    enum Logic { Or, And, AndFirst, AndMissed };
    const auto trigger = [](Logic logic) {
        return [=](S& s) {
            using In = TriggerEventInputFunction;
            using Out = TriggerEventOutputFunction;
            TriggerEvents t;
            const int shift = logic == AndFirst ? 1 : 0;
            t.numEvents = logic == Or ? 2 : 3;
            for (int i = 0; i < 2; ++i) {
                auto& e = t.event[i + shift];
                e.inputFunction = In::GreaterPos;
                e.input.greaterPos = {static_cast<unsigned>(i), 500, false, false, false, false};
                e.outputFunction = logic == Or ? Out::TriggerMotion : Out::SetReg;
                if (logic != Or) e.output.setReg.regNumber = i;
            }
            if (logic == AndMissed) {
                t.event[0].inputFunction = In::GreaterVelocity;
                t.event[0].input.greaterVelocity = {0, 900, false, false, false};
                t.event[1].input.greaterPos.pos = 700;
            }
            if (logic != Or) {
                auto& e = t.event[logic == AndFirst ? 0 : 2];
                e.inputFunction = In::AndReg;
                e.input.andReg = {{0, 1}, {false, false}};
                e.outputFunction = Out::TriggerMotion;
            }
            Motion::PosCommand c(2, 300, trapezoid());
            s.must("StartPos(axis2,TriggerEvents)", [&] { return s.core.motion->StartPos(&c, &t); });
            s.start(0, 1000);
            s.start(1, 1000, trapezoid(500));
            s.settle();
            if (logic == AndMissed) s.note("axis2 opState " + std::to_string(s.axis(2).opState));
        };
    };
    m["trigev-or"] = {3, trigger(Or)};
    m["trigev-and"] = {3, trigger(And)};
    m["trigev-and-first"] = {3, trigger(AndFirst)};
    m["trigev-and-missed"] = {3, trigger(AndMissed)};

    // --- Rewind while the buffer runs: four moves to 300, 600, 900, 1200, each followed by Wait ---
    const auto rewind = [](int block, bool halt) {
        return [=](S& s) {
            open_buffer(s);
            record_buffer(s, [&] {
                for (int i = 1; i <= 4; ++i) {
                    s.start(0, 300 * i);
                    s.buffer.Wait(0);
                }
            });
            execute(s);
            s.until_pos(750);
            if (halt) s.must("Halt", [&] { return s.buffer.Halt(channel); });
            s.must("Rewind(" + std::to_string(block) + ")", [&] { return s.buffer.Rewind(channel, block); });
            if (halt) {
                s.settle();
                std::this_thread::sleep_for(60ms);
                execute(s);
            }
            s.until_pos(1199.999);
        };
    };
    m["rewind-block0"] = {1, rewind(0, false)};
    m["rewind-block2"] = {1, rewind(2, false)};
    m["rewind-halted"] = {1, rewind(0, true)};

    // --- Loop: 0 -> 200 -> 0, three times ---
    enum Loop { Auto, Flat, App };
    const auto loop = [](Loop kind) {
        return [=](S& s) {
            open_buffer(s, channel, kind == Auto);
            record_buffer(s, [&] {
                for (int i = 0; i < (kind == Flat ? 3 : 1); ++i) {
                    s.start(0, 200);
                    s.buffer.Wait(0);
                    s.start(0, 0);
                    s.buffer.Wait(0);
                }
            });
            execute(s);
            for (int i = 1; i <= 3; ++i) {
                s.until("outward", [](const auto& x) { return x.axesStatus[0].posCmd > 190 && x.axesStatus[0].velocityCmd < 0; });
                if (kind == Auto && i == 3) s.must("Halt", [&] { return s.buffer.Halt(channel); });
                s.until("home", [](const auto& x) { return x.axesStatus[0].posCmd < 1e-6 || x.axesStatus[0].velocityCmd > 0; });
                if (kind == App && i < 3) {
                    ApiBufferStatus b;
                    do {
                        Sleep(1);
                        check(s.buffer.GetStatus(channel, &b), "Buffer status");
                    } while (b.remainingBlockCount > 0);
                    s.must("Rewind", [&] { return s.buffer.Rewind(channel); });
                }
            }
        };
    };
    m["loop-auto"] = {1, loop(Auto)};
    m["loop-flat"] = {1, loop(Flat)};
    m["loop-app"] = {1, loop(App)};

    // --- Two channels command axis 0: channel 0 to 200, channel 1 to -200, executed by one call ---
    m["twobuf-tie"] = {1, [](S& s) {
        open_buffer(s, 0);
        open_buffer(s, 1);
        for (int trial = 1; trial <= 10; ++trial) {
            const bool reversed = trial % 2 == 0;
            for (unsigned ch : {0u, 1u}) {
                check(s.buffer.Halt(ch), "Halt");
                check(s.buffer.Clear(ch), "Clear");
                record_buffer(s, [&] { s.start(0, ch == 0 ? 200 : -200); }, ch);
            }
            ApiBufferChannelSelection c;
            c.channelCount = 2;
            c.channel[0] = reversed;
            c.channel[1] = !reversed;
            check(s.buffer.Execute(&c), "Execute");
            cycles(s, 350);
            s.settle();
            std::string errors;
            for (unsigned ch : {0u, 1u}) {
                ApiBufferStatus b;
                check(s.buffer.GetStatus(ch, &b), "Buffer status");
                errors += " ch" + std::to_string(ch) + "=" + std::to_string(b.errorCount ? b.errorLog[0].errorCode : 0);
            }
            s.note("trial " + std::to_string(trial) + (reversed ? " order 1,0" : " order 0,1") + " end " + number(s.axis(0).posCmd) + errors);
            s.start(0, 0);
            cycles(s, 100);
            s.settle();
        }
    }};
    // Channel 1 moves the axis while channel 0 is still waiting for it.
    m["twobuf-late"] = {3, [](S& s) {
        open_buffer(s, 0);
        open_buffer(s, 1);
        record_buffer(s, [&] { s.start(0, 600); s.buffer.Wait(0); s.start(1, 100); }, 0);
        record_buffer(s, [&] { s.buffer.Sleep(200); s.start(0, -300); s.buffer.Wait(0); s.start(2, 100); }, 1);
        ApiBufferChannelSelection c;
        c.channelCount = 2;
        c.channel[0] = 0;
        c.channel[1] = 1;
        s.must("Execute(0,1)", [&] { return s.buffer.Execute(&c); });
        cycles(s, 1300);
    }};

    // --- Start axis 1 after axis 0: completion versus deceleration start ---
    const auto wait_for = [](bool deceleration, bool slow_down) {
        return [=](S& s) {
            open_buffer(s);
            record_buffer(s, [&] {
                s.start(0, 1000, trapezoid(1000, 10000, 5000));
                if (deceleration) {
                    ApiBufferCondition c;
                    c.bufferConditionType = ApiBufferConditionType::DecelerationStarted;
                    c.arg.decelerationStarted.axis = 0;
                    s.buffer.Wait(&c);
                } else {
                    s.buffer.Wait(0);
                }
                s.start(1, 300);
            });
            execute(s);
            if (slow_down) {
                s.until_pos(400);
                s.must("OverrideVel(500)", [&] { return s.override_vel(500); });
            }
            cycles(s, slow_down ? 1500 : 1700);
        };
    };
    m["bufwait-idle"] = {2, wait_for(false, false)};
    m["bufwait-dec"] = {2, wait_for(true, false)};
    m["bufwait-dec-slowed"] = {2, wait_for(true, true)};
}
static Register registered(add_events_buffers);
