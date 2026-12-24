#include "harness.hpp"

namespace {
using S = Session;

void create_buffer(S& s, bool stop_on_error = false) {
    check(s.buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
    ApiBufferOptions o;
    o.stopOnError = stop_on_error;
    check(s.buffer.SetOptions(channel, &o), "SetOptions");
}
void drained(S& s) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    ApiBufferStatus b;
    do {
        std::this_thread::sleep_for(2ms);
        check(s.buffer.GetStatus(channel, &b), "Buffer status");
        if (std::chrono::steady_clock::now() > deadline) throw std::runtime_error("API buffer did not drain");
    } while (b.remainingBlockCount > 0 && b.state != ApiBufferState::Stop);
}
void buffer_note(S& s) {
    ApiBufferStatus b;
    std::this_thread::sleep_for(3ms);
    check(s.buffer.GetStatus(channel, &b), "Buffer status");
    s.note("buffer state " + std::to_string(b.state) + " remaining " + std::to_string(b.remainingBlockCount) +
           " errors " + std::to_string(b.errorCount) + (b.errorCount ? " code " + std::to_string(b.errorLog[0].errorCode) : ""));
}
}

static void add_engine(Catalog& m) {
    // --- PVT, PT, VT ---
    const auto pvt = [](double middle) {
        return [=](S& s) {
            check(s.core.motion->CreatePVTBuffer(0, 100), "CreatePVTBuffer");
            auto c = std::make_unique<Motion::PVTCommand>();
            c->axis = 0;
            const double p[] = {0, 250, 750, 1000}, v[] = {0, middle, middle, 0}, t[] = {0, 250, 750, 1000};  // Time from the start, not per segment
            c->pointCount = 4;
            for (int i = 0; i < 4; ++i) {
                c->points[i].pos = p[i];
                c->points[i].velocity = v[i];
                c->points[i].timeMilliseconds = t[i];
            }
            s.must("StartPVT", [&] { return s.core.motion->StartPVT(c.get()); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["pvt-mid1000"] = {1, pvt(1000)};
    m["pvt-mid0"] = {1, pvt(0)};
    m["pvt-mid2500"] = {1, pvt(2500)};
    m["pt-points"] = {1, [](S& s) {
        check(s.core.motion->CreatePVTBuffer(0, 100), "CreatePVTBuffer");
        auto c = std::make_unique<Motion::PTCommand>();
        c->axis = 0;
        const double p[] = {0, 250, 750, 1000}, t[] = {0, 250, 750, 1000};  // Time from the start, not per segment
        c->pointCount = 4;
        for (int i = 0; i < 4; ++i) {
            c->points[i].pos = p[i];
            c->points[i].timeMilliseconds = t[i];
        }
        s.must("StartPT", [&] { return s.core.motion->StartPT(c.get()); });
        std::this_thread::sleep_for(50ms);
    }};

    // --- API buffer ---
    m["sleep-app"] = {1, [](S& s) {
        for (int i = 1; i <= 10; ++i) {
            check(s.io.SetOutBit(0, 0, i % 2), "SetOutBit");
            std::this_thread::sleep_for(10ms);
        }
    }};
    m["sleep-app-1ms"] = {1, [](S& s) {
        for (int i = 1; i <= 10; ++i) {
            check(s.io.SetOutBit(0, 0, i % 2), "SetOutBit");
            std::this_thread::sleep_for(1ms);
        }
    }};
    for (int ms : {10, 1}) {
        m[ms == 10 ? "sleep-buffer" : "sleep-buffer-1ms"] = {1, [ms](S& s) {
            create_buffer(s);
            check(s.buffer.StartRecordBufferChannel(channel), "Record");
            for (int i = 1; i <= 10; ++i) {
                s.io.SetOutBit(0, 0, i % 2);
                s.buffer.Sleep(ms);
            }
            check(s.buffer.EndRecordBufferChannel(), "End record");
            s.must("Execute", [&] { return s.buffer.Execute(channel); });
            std::this_thread::sleep_for(200ms);
        }};
    }
    // The condition is false while recording; 'on' makes it true before Execute.
    const auto flow = [](bool on) {
        return [=](S& s) {
            create_buffer(s);
            ApiBufferCondition c;
            c.bufferConditionType = ApiBufferConditionType::IOOutput;
            c.arg.ioOutput.byteAddress = 0;
            c.arg.ioOutput.bitAddress = 3;
            c.arg.ioOutput.invert = false;
            check(s.buffer.StartRecordBufferChannel(channel), "Record");
            s.buffer.FlowIf(&c);
            s.start(0, 600);
            s.buffer.FlowElse();
            s.start(0, -300);
            s.buffer.FlowEndIf();
            check(s.buffer.EndRecordBufferChannel(), "End record");
            if (on) s.must("SetOutBit(3,1)", [&] { return s.io.SetOutBit(0, 3, 1); });
            std::this_thread::sleep_for(20ms);
            s.must("Execute", [&] { return s.buffer.Execute(channel); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["flow-true"] = {1, flow(true)};
    m["flow-false"] = {1, flow(false)};
    m["buffer-halt"] = {1, [](S& s) {
        create_buffer(s);
        check(s.buffer.StartRecordBufferChannel(channel), "Record");
        for (int i = 1; i <= 3; ++i) {
            s.start(0, 300 * i);
            s.buffer.Wait(0);
        }
        check(s.buffer.EndRecordBufferChannel(), "End record");
        s.must("Execute", [&] { return s.buffer.Execute(channel); });
        s.until_pos(450);
        s.must("Halt", [&] { return s.buffer.Halt(channel); });
        s.settle();
        std::this_thread::sleep_for(60ms);
        buffer_note(s);
        s.must("Execute again", [&] { return s.buffer.Execute(channel); });
        std::this_thread::sleep_for(50ms);
    }};
    const auto on_error = [](bool stop) {
        return [=](S& s) {
            create_buffer(s, stop);
            check(s.buffer.StartRecordBufferChannel(channel), "Record");
            s.start(0, 300);
            s.buffer.Wait(0);
            s.call("record OverridePos", [&] { return s.override_pos(500); });  // Fails when executed: the axis is idle.
            s.start(0, 600);
            s.buffer.Wait(0);
            check(s.buffer.EndRecordBufferChannel(), "End record");
            s.must("Execute", [&] { return s.buffer.Execute(channel); });
            s.until_pos(299);
            std::this_thread::sleep_for(100ms);
            s.settle();
            buffer_note(s);
        };
    };
    m["buffer-error-continue"] = {1, on_error(false)};
    m["buffer-error-stop"] = {1, on_error(true)};

    // --- Events: engine reaction versus application reaction ---
    const auto add_event = [](S& s, CoreMotionEventOutput& out, double position) {
        CoreMotionEventInput in;
        in.inputFunction = CoreMotionEventInput::GreaterPos;
        in.input.greaterPos = {0, position, false, false, false, false};
        EventOption o;
        o.enable = true;
        o.singleShot = false;
        o.disableAfterActivate = true;
        int id = -1;
        s.must("SetEvent", [&] { return s.events_api.SetEvent(&id, &in, &out, &o); });
    };
    m["evstart-engine"] = {2, [=](S& s) {
        CoreMotionEventOutput out;
        out.outputFunction = CoreMotionEventOutput::StartSinglePos;
        auto& p = out.output.startSinglePos;
        p = {};
        p.axis = 1;
        p.target = 300;
        p.type = ProfileType::Trapezoidal;
        p.velocity = speed;
        p.acc = p.dec = accel;
        add_event(s, out, 500);
        s.start(0, 1000);
    }};
    m["evstart-app"] = {2, [](S& s) {
        s.start(0, 1000);
        while (s.axis(0).posCmd <= 500) Sleep(1);
        s.must("StartPos(axis1)", [&] { return s.start(1, 300); });
    }};
    m["evstop-engine"] = {1, [=](S& s) {
        CoreMotionEventOutput out;
        out.outputFunction = CoreMotionEventOutput::StopSingleAxis;
        out.output.stopSingleAxis.axis = 0;
        add_event(s, out, 500);
        s.start(0, 1000);
    }};
    m["evstop-app"] = {1, [](S& s) {
        s.start(0, 1000);
        while (s.axis(0).posCmd <= 500) Sleep(1);
        s.must("Stop", [&] { return s.core.motion->Stop(0); });
    }};
    const auto planned = [](bool reverse) {
        return [=](S& s) {
            EventControl::ComparatorSource source(EventControl::ComparatorSourceType::PosCommand, 0);
            check(s.events_api.SetPlannedVelOverrideConfig(0, EventControl::ComparisonType::PositiveDirection, &source, 0), "Planned config");
            EventControl::PlannedVelocityData data[] = {{300, 400}, {600, 1500}};
            check(s.events_api.SetPlannedVelOverrideMultipleData(0, 2, data), "Planned data");
            s.must("StartPlannedVelOverride", [&] { return s.events_api.StartPlannedVelOverride(0); });
            std::this_thread::sleep_for(10ms);
            s.start(0, 1000);
            if (reverse) {
                s.until_pos(999.9);
                s.until_idle();
                s.start(0, 0);
                std::this_thread::sleep_for(20ms);
            }
        };
    };
    m["planned-forward"] = {1, planned(false)};
    m["planned-return"] = {1, planned(true)};
}
static Register registered(add_engine);
