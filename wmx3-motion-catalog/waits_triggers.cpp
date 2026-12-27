#include "harness.hpp"

#include <SimuApi.h>
#ifdef _WIN32
#pragma comment(lib, "SimuApi.lib")
#endif

// Wait during homing, triggers whose reference axis changes its target, and Sleep in the API buffer under a slowdown factor.
namespace {
using S = Session;

void apply() { std::this_thread::sleep_for(20ms); }

std::string text(double v) {
    std::string t = std::to_string(v);
    t.erase(t.find_last_not_of('0') + 1);
    if (t.back() == '.') t.pop_back();
    return t;
}
}

static void add_waits_triggers(Catalog& m) {
    // --- Wait(0) while homing: finished, stopped from another thread, or ended by a home error ---
    enum { finish, stop, fail };
    const auto home_wait = [](int ending) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            const bool homed = s.axis(0).homeDone;
            s.defer([&s, simu, homed] {
                simu->SetHomeSwitch(0, 0);
                apply();
                simu->ClearHomeSwitch(0);
                apply();
                s.core.home->SetHomeDone(0, homed);
            });
            check(s.core.home->SetHomeDone(0, true), "SetHomeDone");
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = Config::HomeType::HS;
            p.homingVelocitySlow = p.homingVelocityFast = p.homeShiftVelocity = 200;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 5000;
            p.homeShiftAcc = p.homeShiftDec = 5000;
            p.homeShiftDistance = 0;
            p.maxHSOnAtStartReverseDistance = ending == fail ? 50 : 0;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            check(simu->SetHomeSwitch(0, ending == fail), "SetHomeSwitch");  // On from the start: the axis backs away from it.
            apply();
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            int error = 0;
            std::thread other([&] {
                if (ending == fail) return;
                CoreMotionStatus x;
                do {
                    if ((error = s.core.GetStatus(&x))) return;
                    std::this_thread::yield();
                } while (x.axesStatus[0].posCmd < 100);
                error = ending == stop ? s.core.motion->Stop(0) : simu->SetHomeSwitch(0, 1);
            });
            const int result = s.call("Wait", [&] { return s.core.motion->Wait(0, timeout_ms); });
            const auto a = s.axis(0);
            s.note("Wait returned " + std::to_string(result) + ", homeDone " + std::to_string(a.homeDone) +
                   ", homeError " + std::to_string(int(a.homeError)) + ", position " + text(a.posCmd));
            other.join();
            check(error, "Stop or SetHomeSwitch");
        };
    };
    m["homewait-done"] = {1, home_wait(finish)};
    m["homewait-stopped"] = {1, home_wait(stop)};
    m["homewait-error"] = {1, home_wait(fail)};

    // --- Axis 1 is reserved on the remaining distance or time of axis 0, whose target then changes at 500 ---
    const auto retarget = [](TriggerType::T type, double target) {
        return [=](S& s) {
            s.must("StartPos(axis0,1000)", [&] { return s.start(0, 1000); });
            s.until("start", [](const auto& x) { return x.axesStatus[0].posCmd > 0; });
            s.must("StartPos(axis1,trigger)", [&] { return s.start_after(1, 100, Trigger(0, type, 200)); });
            s.until_pos(500);
            if (target != 1000) s.must("OverridePos(axis0," + text(target) + ")", [&] { return s.override_pos(target); });
            s.until_idle();
            s.until_idle(1);
        };
    };
    for (const auto& [name, type] : {std::pair<const char*, TriggerType::T>{"dist", TriggerType::RemainingDistance}, {"time", TriggerType::RemainingTime}}) {
        for (const int target : {1000, 1500, 600}) m["trigtarget-" + std::string(name) + "-" + std::to_string(target)] = {2, retarget(type, target)};
    }

    // --- An API buffer starts axis 0, sleeps 400 ms and starts axis 1, with a slowdown factor ---
    for (const unsigned f : {1u, 2u}) {
        m["slowsleep-" + std::to_string(f)] = {2, [=](S& s) {
            const auto set = [&s](unsigned v) {
                Config::MotionSlowdownParam p;
                p.slowdownFactor = v;
                return s.core.config->SetMotionSlowdownParam(0, &p);
            };
            s.defer([set] { check(set(1), "Restore slowdown factor"); });
            s.must("slowdownFactor=" + std::to_string(f), [&] { return set(f); });
            check(s.buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
            check(s.buffer.StartRecordBufferChannel(channel), "Record");
            s.start(0, 1000);
            s.buffer.Sleep(400);
            s.start(1, 100);
            check(s.buffer.EndRecordBufferChannel(), "End record");
            s.must("Execute", [&] { return s.buffer.Execute(channel); });
            s.until("axis 1", [](const auto& x) { return x.axesStatus[1].posCmd > 0; });
            s.until_idle();
            s.until_idle(1);
        }};
    }
}
static Register registered(add_waits_triggers);
