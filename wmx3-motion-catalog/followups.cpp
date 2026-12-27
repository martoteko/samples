#include "harness.hpp"

#include <UserMemoryApi.h>

// Jerk ratio and sine profiles, VT and AT commands, elapsed time under a slowdown factor, and a stop bit in user memory.
namespace {
using S = Session;

constexpr unsigned stop_byte = 2000;

// The bit is written through a second connection, as another application would do.
struct Button {
    WMX3Api api;
    UserMemory memory{&api};
    explicit Button(S& s) {
        check(api.CreateDevice(s.engine_directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms), "CreateDevice(button)");
        check(memory.SetMBit(stop_byte, 0, 0), "SetMBit");
    }
    ~Button() {
        memory.SetMBit(stop_byte, 0, 0);
        api.CloseDevice();
    }
};
}

static void add_followups(Catalog& m) {
    // --- Jerk ratio: the same average acceleration, or the same peak of 10000 ---
    const auto move = [](Profile p) { return [=](S& s) { s.must("StartPos", [&] { return s.start(0, 1000, p); }); }; };
    m["jratio-0"] = {1, move(Profile::SetupJerkRatio(1000, 10000, 10000, 0, 0))};
    m["jratio-50"] = {1, move(Profile::SetupJerkRatio(1000, 10000, 10000, 0.5, 0.5))};
    m["jratio-100"] = {1, move(Profile::SetupJerkRatio(1000, 10000, 10000, 1, 1))};
    m["jratio-50-acc7500"] = {1, move(Profile::SetupJerkRatio(1000, 7500, 7500, 0.5, 0.5))};

    // --- Sine, with the same peak acceleration as a trapezoid and an S-curve ---
    m["sine-trapezoidal"] = {1, move(trapezoid())};
    m["sine-sine"] = {1, move(Profile::SetupSin(1000, 10000, 10000))};
    m["sine-scurve-avg5000"] = {1, move(Profile::SetupSCurve(1000, 5000, 5000))};

    // --- VT and AT: the time of each point counts from the start ---
    const auto vt = [](std::vector<std::pair<double, double>> points) {
        return [=](S& s) {
            check(s.core.motion->CreatePVTBuffer(0, 100), "CreatePVTBuffer");
            auto c = std::make_unique<Motion::VTCommand>();
            c->axis = 0;
            c->pointCount = unsigned(points.size());
            for (std::size_t i = 0; i < points.size(); ++i) {
                c->points[i].timeMilliseconds = points[i].first;
                c->points[i].velocity = points[i].second;
            }
            s.must("StartVT", [&] { return s.core.motion->StartVT(c.get()); });
            std::this_thread::sleep_for(50ms);
            s.until_idle();
        };
    };
    const auto at = [](std::vector<std::pair<double, double>> points) {
        return [=](S& s) {
            check(s.core.motion->CreatePVTBuffer(0, 100), "CreatePVTBuffer");
            auto c = std::make_unique<Motion::ATCommand>();
            c->axis = 0;
            c->pointCount = unsigned(points.size());
            for (std::size_t i = 0; i < points.size(); ++i) {
                c->points[i].timeMilliseconds = points[i].first;
                c->points[i].acc = points[i].second;
            }
            s.must("StartAT", [&] { return s.core.motion->StartAT(c.get()); });
            std::this_thread::sleep_for(50ms);
            s.until_idle();
        };
    };
    m["vt-return"] = {1, vt({{0, 0}, {500, 1000}, {1000, -1000}})};
    m["vt-return-zero"] = {1, vt({{0, 0}, {500, 1000}, {1000, -1000}, {1100, 0}})};
    m["at-balanced"] = {1, at({{0, 0}, {500, 2000}, {1000, -2000}})};
    m["at-left"] = {1, at({{0, 0}, {500, 2000}, {800, -2000}})};

    // --- Time triggers of axis 1 while a slowdown factor of 2 stretches the move of axis 0 ---
    const auto timed = [](TriggerType::T type, double value, unsigned factor) {
        return [=](S& s) {
            const auto set = [&s](unsigned f) {
                Config::MotionSlowdownParam p;
                p.slowdownFactor = f;
                return s.core.config->SetMotionSlowdownParam(0, &p);
            };
            s.defer([set] { check(set(1), "Restore slowdown factor"); });
            s.must("slowdownFactor=" + std::to_string(factor), [&] { return set(factor); });
            Trigger t;
            t.triggerAxis = 0;
            t.triggerType = type;
            t.triggerValue = value;
            s.must("StartPos(axis0)", [&] { return s.start(0, 1000); });
            s.must("StartPos(axis1)", [&] { return s.start_after(1, 100, t); });
            s.until("start", [](const auto& x) { return x.axesStatus[1].posCmd > 0; });
            s.until_idle();
            s.until_idle(1);
        };
    };
    for (const unsigned f : {1u, 2u}) {
        m["slowtrig-comptime-" + std::to_string(f)] = {2, timed(TriggerType::CompletedTime, 400, f)};
        m["slowtrig-remtime-" + std::to_string(f)] = {2, timed(TriggerType::RemainingTime, 200, f)};
    }

    // --- Another connection sets a bit to stop the axis ---
    // The application polls the bit every 10 ms. The event is registered once and stays enabled.
    const auto set_stop_event = [](S& s) {
        UserMemoryEventInput in;
        in.inputFunction = UserMemoryEventInput::MBit;
        in.input.mBit = {stop_byte, 0, 0};
        CoreMotionEventOutput out;
        out.outputFunction = CoreMotionEventOutput::StopSingleAxis;
        out.output.stopSingleAxis.axis = 0;
        EventOption option;
        option.enable = true;
        int id = -1;
        s.must("SetEvent", [&] { return s.events_api.SetEvent(&id, &in, &out, &option); });
        std::this_thread::sleep_for(20ms);
    };
    for (int n = 1; n <= 3; ++n) {
        m["stopbit-app-" + std::to_string(n)] = {1, [=](S& s) {
            Button button(s);
            UserMemory memory(&s.api);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            int error = 0;
            std::thread app([&] {
                unsigned char bit = 0;
                while (!(error = memory.GetMBit(stop_byte, 0, &bit)) && !bit) Sleep(10);
                if (!error) error = s.core.motion->Stop(0);
            });
            int set = 0;
            try {
                s.until_pos(400);
                set = s.call("SetMBit(1)", [&] { return button.memory.SetMBit(stop_byte, 0, 1); });
            } catch (...) {
                button.memory.SetMBit(stop_byte, 0, 1);
                app.join();
                throw;
            }
            app.join();
            check(set, "SetMBit");
            check(error, "GetMBit or Stop");
            s.settle();
        }};
        m["stopbit-event-" + std::to_string(n)] = {1, [=](S& s) {
            Button button(s);
            set_stop_event(s);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            s.until_pos(400);
            s.must("SetMBit(1)", [&] { return button.memory.SetMBit(stop_byte, 0, 1); });
            s.settle();
            // The bit is still set when the next move starts.
            s.must("StartPos(1000) with the bit set", [&] { return s.start(0, 1000); });
            s.until_pos(600);
            s.must("SetMBit(0)", [&] { return button.memory.SetMBit(stop_byte, 0, 0); });
            s.until_pos(800);
            s.must("SetMBit(1) again", [&] { return button.memory.SetMBit(stop_byte, 0, 1); });
            s.settle();
        }};
    }
    m["stopbit-preset"] = {1, [=](S& s) {
        Button button(s);
        s.must("SetMBit(1)", [&] { return button.memory.SetMBit(stop_byte, 0, 1); });
        std::this_thread::sleep_for(20ms);
        set_stop_event(s);
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        std::this_thread::sleep_for(50ms);
    }};
    // Read the bit right after the start command, so that a bit set before or during the call is not missed.
    m["stopbit-guard"] = {1, [=](S& s) {
        Button button(s);
        UserMemory memory(&s.api);
        s.must("SetMBit(1)", [&] { return button.memory.SetMBit(stop_byte, 0, 1); });
        std::this_thread::sleep_for(20ms);
        set_stop_event(s);
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        unsigned char bit = 0;
        const int error = memory.GetMBit(stop_byte, 0, &bit);
        if (error || bit) s.must("Stop", [&] { return s.core.motion->Stop(0); });
        check(error, "GetMBit");
        std::this_thread::sleep_for(50ms);
    }};
}
static Register registered(add_followups);
