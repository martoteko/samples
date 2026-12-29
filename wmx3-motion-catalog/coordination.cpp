#include "harness.hpp"

#include <SimuApi.h>
#pragma comment(lib, "SimuApi.lib")

#include <cstdio>

// Several things acting together: start commands in a row, events before the end of a move, events that share an output,
// a time limit for a wait in the API buffer, and homing an axis that another axis follows.
namespace {
using S = Session;

void apply() { std::this_thread::sleep_for(20ms); }
std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
std::string flag(const char* name, long long value) { return std::string(name) + "=" + std::to_string(value); }

// Wait in engine cycles: the clock of a virtual machine can differ from them.
void cycles(S& s, long long n) {
    const auto end = s.status().cycleCounter[0] + n;
    s.until("cycles", [=](const auto& x) { return x.cycleCounter[0] >= end; });
}

void open_buffer(S& s) { check(s.buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer"); }
void record_buffer(S& s, const std::function<void()>& commands) {
    check(s.buffer.StartRecordBufferChannel(channel), "Record");
    commands();
    check(s.buffer.EndRecordBufferChannel(), "End record");
}
void execute(S& s) { s.must("Execute", [&] { return s.buffer.Execute(channel); }); }
std::string buffer_text(S& s) {
    ApiBufferStatus b;
    check(s.buffer.GetStatus(channel, &b), "Buffer status");
    return "buffer " + flag("state", b.state) + " " + flag("remaining", b.remainingBlockCount) + " " + flag("errors", b.errorCount) +
           (b.errorCount ? " " + flag("code", b.errorLog[0].errorCode) : "");
}

// --- Events ---
CoreMotionEventInput greater(double position) {
    CoreMotionEventInput in;
    in.inputFunction = CoreMotionEventInput::GreaterPos;
    in.input.greaterPos = {0, position, false, false, false, false};
    return in;
}
CoreMotionEventInput less(double position) {
    CoreMotionEventInput in;
    in.inputFunction = CoreMotionEventInput::LessPos;
    in.input.lessPos = {0, position, false, false, false, false};
    return in;
}
// Output bit 0.0. off_state: also write the opposite value when the condition turns false.
IOEventOutput output_bit(bool on, bool off_state = false) {
    IOEventOutput out;
    out.outputFunction = IOEventOutput::SetIOOutBit;
    out.output.setIOOutBit.byteAddress = 0;
    out.output.setIOOutBit.bitAddress = 0;
    out.output.setIOOutBit.invert = !on;
    out.output.setIOOutBit.setOffState = off_state;
    return out;
}
// An event that only evaluates its condition, for other events and the API buffer to look at.
EventApiEventOutput nothing() {
    EventApiEventOutput out;
    out.outputFunction = EventApiEventOutput::None;
    return out;
}
void add_event(S& s, int id, EventInput& in, EventOutput& out, bool once = false) {
    EventOption o;
    o.enable = true;
    o.disableAfterActivate = once;
    int given = -1;
    s.must("SetEvent(" + std::to_string(id) + ")", [&] { return s.events_api.SetEvent(&given, &in, &out, id, &o); });
}
EventApiEventInput both(unsigned a, unsigned b) {
    EventApiEventInput in;
    in.inputFunction = EventApiEventInput::AndEvent;
    in.input.andEvent = {{a, b}, {false, false}, false};
    return in;
}
EventApiEventInput either(unsigned a, unsigned b) {
    EventApiEventInput in;
    in.inputFunction = EventApiEventInput::OrEvent;
    in.input.orEvent = {{a, b}, {false, false}, false};
    return in;
}
}

static void add_coordination(Catalog& m) {
    // --- StartPos of three axes in a row, with and without apiWaitUntilMotionStart ---
    const auto wait_param = [](S& s, bool on) {
        for (int i = 0; i < axis_count; ++i) {
            Config::MotionParam p;
            check(s.core.config->GetMotionParam(i, &p), "GetMotionParam");
            if (i == 0) s.note("default " + flag("apiWaitUntilMotionStart", p.apiWaitUntilMotionStart));
            p.apiWaitUntilMotionStart = on;
            check(s.core.config->SetMotionParam(i, &p), "SetMotionParam");
        }
    };
    enum { buffer_each, buffer_array, app_each };
    const auto row = [=](bool wait, int way) {
        return [=](S& s) {
            wait_param(s, wait);
            const auto each = [&s] { for (int i = 0; i < 3; ++i) check(s.start(i, 300), "StartPos"); };
            if (way == app_each) {
                each();
            } else {
                open_buffer(s);
                record_buffer(s, [&] {
                    if (way == buffer_each) return each();
                    Motion::PosCommand commands[3];
                    for (int i = 0; i < 3; ++i) commands[i] = Motion::PosCommand(i, 300, trapezoid());
                    check(s.core.motion->StartPos(3, commands), "StartPos(3)");
                });
                execute(s);
            }
            cycles(s, 450);
        };
    };
    m["startrow-buffer"] = {3, row(true, buffer_each)};
    m["startrow-buffer-nowait"] = {3, row(false, buffer_each)};
    m["startrow-array"] = {3, row(true, buffer_array)};
    m["startrow-app"] = {3, row(true, app_each)};
    m["startrow-app-nowait"] = {3, row(false, app_each)};
    // The same setting when the next command changes the move that has just been started.
    const auto change = [=](bool wait) {
        return [=](S& s) {
            wait_param(s, wait);
            open_buffer(s);
            record_buffer(s, [&] {
                check(s.start(0, 500), "StartPos");
                check(s.override_vel(500), "OverrideVel");
            });
            execute(s);
            cycles(s, 1150);
            s.note(buffer_text(s));
        };
    };
    m["startrow-override"] = {1, change(true)};
    m["startrow-override-nowait"] = {1, change(false)};

    // --- An event 100 ms before the end of a move ---
    // once: disableAfterActivate. moving: register the event during the first move instead of before it.
    const auto remaining = [](bool ignore_idle, bool once, bool moving) {
        return [=](S& s) {
            CoreMotionEventInput in;
            in.inputFunction = CoreMotionEventInput::RemainingTime;
            in.input.remainingTime.axis = 0;
            in.input.remainingTime.invert = false;
            in.input.remainingTime.timeMilliseconds = 100;
            in.input.remainingTime.disableIdleAxisTrigger = ignore_idle;
            auto out = output_bit(true, true);
            if (!moving) {
                add_event(s, 0, in, out, once);
                cycles(s, 100);
            }
            for (double target : {500., 0.}) {
                s.must("StartPos(" + num(target) + ")", [&] { return s.start(0, target); });
                if (moving && target > 0) {
                    s.until_pos(100);
                    add_event(s, 0, in, out, once);
                }
                cycles(s, 750);
            }
        };
    };
    m["remevent-default"] = {1, remaining(false, false, false)};
    m["remevent-noidle"] = {1, remaining(true, false, false)};
    m["remevent-moving"] = {1, remaining(false, false, true)};
    m["remevent-once"] = {1, remaining(false, true, false)};
    m["remevent-once-noidle"] = {1, remaining(true, true, false)};

    // --- Two events write the same output bit ---
    const auto same_bit = [](int on_id, int off_id) {
        return [=](S& s) {
            auto in = greater(500);
            auto on = output_bit(true), off = output_bit(false);
            add_event(s, on_id, in, on);
            add_event(s, off_id, in, off);
            cycles(s, 10);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            cycles(s, 1150);
        };
    };
    m["samebit-on-last"] = {1, same_bit(2, 1)};
    m["samebit-off-last"] = {1, same_bit(1, 2)};
    // The output is wanted from 200 to 500 and from 400 to 800, so from 200 to 800.
    const auto windows = [](bool merged) {
        return [=](S& s) {
            const double edge[2][2] = {{200, 500}, {400, 800}};
            auto none = nothing();
            auto out = output_bit(true, true);
            for (int i = 0; i < 2; ++i) {
                auto from = greater(edge[i][0]);
                auto to = less(edge[i][1]);
                add_event(s, 3 * i, from, none);
                add_event(s, 3 * i + 1, to, none);
                auto window = both(3 * i, 3 * i + 1);
                if (merged) add_event(s, 3 * i + 2, window, none);
                else add_event(s, 3 * i + 2, window, out);
            }
            if (merged) {
                auto any = either(2, 5);
                add_event(s, 6, any, out);
            }
            cycles(s, 10);
            for (double target : {1000., 0.}) {
                s.must("StartPos(" + num(target) + ")", [&] { return s.start(0, target); });
                cycles(s, 1150);
            }
        };
    };
    m["samebit-windows"] = {1, windows(false)};
    m["samebit-merged"] = {1, windows(true)};

    // --- Wait for an input in the API buffer, at most 500 ms ---
    // Output 0.0 asks for a part, input 0.0 answers. Output 0.1 reports that no answer came.
    struct Part {
        std::shared_ptr<simuApi::Simu> simu;
        explicit Part(S& s) : simu(std::make_shared<simuApi::Simu>(&s.api)) {
            check(simu->SetInBit(0, 0, 0), "SetInBit");
            apply();
            s.defer([simu = simu] {
                simu->SetInBit(0, 0, 0);
                apply();
                simu->ClearInBit(0, 0);
                apply();
            });
        }
        void answer(S& s, bool on) const {
            s.must(on ? "SetInBit(1)" : "SetInBit(0)", [&] { return simu->SetInBit(0, 0, on); });
        }
    };
    // A virtual part sensor requests an ordinary controlled stop on axis 0.
    // Use the logged input transition as the reference. The injection call is asynchronous.
    for (int velocity : {1000, 2000}) {
        m["sensor-stop-" + std::to_string(velocity)] = {1, [velocity](S& s) {
            const Part sensor(s);
            IOEventInput in;
            in.inputFunction = IOEventInput::IOBit;
            in.input.ioBit = {0, 0, false, IOSourceType::Input};
            CoreMotionEventOutput out;
            out.outputFunction = CoreMotionEventOutput::StopSingleAxis;
            out.output.stopSingleAxis.axis = 0;
            add_event(s, 0, in, out, true);
            s.must("StartPos", [&] { return s.start(0, 1500, trapezoid(velocity, 10000)); });
            s.until_pos(500);
            sensor.answer(s, true);
            s.until_idle();
            if (s.axis(0).posCmd >= 1500) throw std::runtime_error("No stop before target");
            cycles(s, 160);  // Keep the stopped state visible while comparing the two speeds.
        }, true};
    }

    const auto part_arrived = [] {
        ApiBufferCondition c;
        c.bufferConditionType = ApiBufferConditionType::IOInput;
        c.arg.ioInput.byteAddress = 0;
        c.arg.ioInput.bitAddress = 0;
        c.arg.ioInput.invert = false;
        return c;
    };
    // Event 0 becomes true when output 0.0 has been on for 500 ms.
    const auto add_limit = [](S& s) {
        IOEventInput late;
        late.inputFunction = IOEventInput::DelayIOBit;
        late.input.delayIOBit.byteAddress = 0;
        late.input.delayIOBit.bitAddress = 0;
        late.input.delayIOBit.invert = false;
        late.input.delayIOBit.ioSourceType = IOSourceType::Output;
        late.input.delayIOBit.delayTime = 500;
        auto none = nothing();
        add_event(s, 0, late, none);
    };
    // Record: ask, wait for the input or for event 0, then move axis 1 or report.
    const auto ask = [=](S& s, double target) {
        ApiBufferCondition input = part_arrived(), late;
        late.bufferConditionType = ApiBufferConditionType::Event;
        late.arg.event.eventID = 0;
        ApiBufferMultiCondition arrived, any;
        arrived.AddLeafNode(&input);
        const int root = any.AddGateNode(ApiBufferConditionNodeType::Or);
        any.AddLeafNode(&input, root);
        any.AddLeafNode(&late, root);
        check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
        check(s.buffer.FlowIf(&arrived, &any), "FlowIf");
        check(s.start(1, target), "StartPos(1)");
        check(s.buffer.FlowElse(), "FlowElse");
        check(s.io.SetOutBit(0, 1, 1), "SetOutBit");
        check(s.buffer.FlowEndIf(), "FlowEndIf");
    };
    const auto limited = [=](bool limit, bool arrives) {
        return [=](S& s) {
            const Part part(s);
            open_buffer(s);
            if (limit) add_limit(s);
            record_buffer(s, [&] {
                check(s.start(0, 300), "StartPos(0)");
                check(s.buffer.Wait(0), "Wait");
                if (limit) {
                    ask(s, 300);
                } else {
                    ApiBufferCondition input = part_arrived();
                    check(s.io.SetOutBit(0, 0, 1), "SetOutBit");
                    check(s.buffer.Wait(&input), "Wait(input)");
                    check(s.start(1, 300), "StartPos(1)");
                }
                check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
            });
            execute(s);
            if (arrives) {
                s.until_pos(299.999);
                cycles(s, 200);
                part.answer(s, true);
            }
            cycles(s, arrives ? 600 : 1500);
            s.note(buffer_text(s));
        };
    };
    m["waitlimit-none"] = {2, limited(false, false), true};
    m["waitlimit-arrives"] = {2, limited(true, true), true};
    m["waitlimit-late"] = {2, limited(true, false), true};
    // Ask twice. The part arrives about 200 ms after each request.
    const auto twice = [=](bool reset) {
        return [=](S& s) {
            const Part part(s);
            open_buffer(s);
            add_limit(s);
            record_buffer(s, [&] {
                check(s.start(0, 300), "StartPos(0)");
                check(s.buffer.Wait(0), "Wait");
                ask(s, 300);
                if (reset) check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
                check(s.buffer.Wait(1), "Wait(1)");
                ask(s, 0);
                check(s.io.SetOutBit(0, 0, 0), "SetOutBit");
            });
            execute(s);
            s.until_pos(299.999);
            cycles(s, 200);
            part.answer(s, true);
            s.until_pos(100, 1);
            part.answer(s, false);
            s.until_pos(299.999, 1);
            cycles(s, 200);
            part.answer(s, true);
            cycles(s, 600);
            s.note(buffer_text(s));
        };
    };
    m["waitlimit-again"] = {2, twice(true), true};
    m["waitlimit-again-kept"] = {2, twice(false), true};

    // --- Home the master while a slave follows it 100 ahead ---
    enum { rewrite, home, home_keep };  // SetCommandPos, StartHome, StartHome with homePosition of the slave
    const auto home_master = [](int way) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] {
                simu->SetHomeSwitch(0, 0);
                apply();
                simu->ClearHomeSwitch(0);
                apply();
            });
            for (int i : {0, 1}) {
                Config::HomeParam h;
                check(s.core.config->GetHomeParam(i, &h), "GetHomeParam");
                h.homeType = Config::HomeType::HS;
                h.homeDirection = Config::HomeDirection::Positive;
                h.homingVelocityFast = h.homingVelocitySlow = h.homeShiftVelocity = 200;
                h.homingVelocityFastAcc = h.homingVelocityFastDec = h.homingVelocitySlowAcc = h.homingVelocitySlowDec = accel;
                h.homeShiftAcc = h.homeShiftDec = accel;
                h.homeShiftDistance = 0;
                h.homePosition = i == 1 && way == home_keep ? 100 : 0;
                check(s.core.config->SetHomeParam(i, &h), "SetHomeParam");
                check(s.core.home->SetHomeDone(i, false), "SetHomeDone");
            }
            const auto start = s.status();
            const auto say = [&](const std::string& when) {
                const auto x = s.status();
                const auto &a = x.axesStatus[0], &b = x.axesStatus[1];
                s.note(when + ": master " + num(a.posCmd) + " slave " + num(b.posCmd) + ", place " + std::to_string(a.encoderCommand - start.axesStatus[0].encoderCommand) +
                       " and " + std::to_string(b.encoderCommand - start.axesStatus[1].encoderCommand) + ", homeDone " + std::to_string(a.homeDone) + std::to_string(b.homeDone) +
                       ", slave opState " + std::to_string(int(b.opState)));
            };
            s.must("StartPos(1,100)", [&] { return s.start(1, 100); });
            apply();
            s.settle();
            s.must("SetSyncMasterSlave", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
            if (way == rewrite) {
                s.must("StartPos(0,200)", [&] { return s.start(0, 200, trapezoid(200)); });
                apply();
                s.settle();
                say("before");
                s.must("SetCommandPos(0,0)", [&] { return s.core.home->SetCommandPos(0, 0); });
            } else {
                say("before");
                s.must("StartHome(0)", [&] { return s.core.home->StartHome(0); });
                bool on = false, began = false;
                s.until("home done", [&](const auto& x) {
                    const auto& a = x.axesStatus[0];
                    began = began || a.opState == OperationState::Home;
                    if (began && a.homeDone) return true;
                    if (!on && a.encoderCommand - start.axesStatus[0].encoderCommand >= 200) {
                        on = true;
                        check(simu->SetHomeSwitch(0, 1), "SetHomeSwitch");
                    }
                    return false;
                });
            }
            cycles(s, 50);
            s.settle();
            say("after");
            s.must("StartPos(0,200)", [&] { return s.start(0, 200); });
            apply();
            s.settle();
            say("moved together");
            // Without the synchronization, the same absolute target now means another place.
            s.must("ResolveSync", [&] { return s.core.sync->ResolveSync(1); });
            cycles(s, 20);
            s.must("StartPos(1,400)", [&] { return s.start(1, 400); });
            apply();
            s.settle();
            say("moved alone");
        };
    };
    m["synchome-home"] = {2, home_master(home)};
    m["synchome-home-keep"] = {2, home_master(home_keep)};
    m["synchome-setpos"] = {2, home_master(rewrite)};
}
static Register registered(add_coordination);
