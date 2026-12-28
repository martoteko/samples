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

    // --- Wait(0) for a move to 1000 that finishes, or that something else ends near position 400 ---
    enum class End { none, stop, limit, servo_off, alarm, estop };
    // late: call Wait only 100 ms after the axis has stopped. recover: also turn the servo on again before Wait.
    const auto move_wait = [](End ending, bool late = false, bool recover = false) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([&s, simu] {
                simu->SetAlarm(0, 0);
                apply();
                simu->ClearAlarm(0);
                apply();
                s.core.axisControl->ClearAmpAlarm(0);
                apply();
            });
            if (ending == End::limit) {
                const bool homed = s.axis(0).homeDone;
                s.defer([&s, homed] { s.core.home->SetHomeDone(0, homed); });
                check(s.core.home->SetHomeDone(0, true), "SetHomeDone");  // Soft limits need HomeDone.
                Config::LimitParam p;
                check(s.core.config->GetLimitParam(0, &p), "GetLimitParam");
                p.softLimitType = Config::LimitSwitchType::Dec;
                p.softLimitPositivePos = 400;
                p.softLimitNegativePos = -400;
                p.lsDec = accel;
                check(s.core.config->SetLimitParam(0, &p), "SetLimitParam");
            }
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            int error = 0;
            bool reached = true;
            std::atomic<bool> cancel{false};
            std::thread other([&] {
                if (ending == End::none || ending == End::limit) return;
                CoreMotionStatus x;
                do {
                    if (cancel) {
                        reached = false;
                        return;
                    }
                    if ((error = s.core.GetStatus(&x))) return;
                    std::this_thread::yield();
                } while (x.axesStatus[0].posCmd < 400);
                switch (ending) {
                    case End::stop: error = s.core.motion->Stop(0); break;
                    case End::servo_off: error = s.core.axisControl->SetServoOn(0, false); break;
                    case End::alarm: error = simu->SetAlarm(0, 1); break;
                    default: error = s.core.ExecEStop(EStopLevel::Level1); break;
                }
            });
            // Also stops and joins the thread when a call below throws.
            const auto finish_other = [&] {
                cancel = true;
                if (other.joinable()) other.join();
            };
            struct Guard {
                const decltype(finish_other)& finish;
                ~Guard() { finish(); }
            } guard{finish_other};
            const auto read = [&s](const std::string& when) {
                const auto x = s.status();
                const auto& a = x.axesStatus[0];
                s.note(when + ": position " + text(a.posCmd) + ", servoOn " + std::to_string(a.servoOn) + ", ampAlarm " + std::to_string(a.ampAlarm) +
                       ", emergencyStop " + std::to_string(x.emergencyStop) + ", positiveSoftLimit " + std::to_string(a.positiveSoftLimit) +
                       ", motionComplete " + std::to_string(a.motionComplete) + ", inPos " + std::to_string(a.inPos) + ", posSet " + std::to_string(a.posSet) +
                       ", profileTargetPos " + text(a.profileTargetPos));
            };
            if (late) {
                s.until_idle();
                std::this_thread::sleep_for(100ms);
                if (recover) s.must("SetServoOn(true)", [&] { return s.core.axisControl->SetServoOn(0, true, timeout_ms); });
            }
            const int result = s.call("Wait", [&] { return s.core.motion->Wait(0, timeout_ms); });
            read("Wait returned " + std::to_string(result));
            finish_other();  // Wait has returned, so the axis will not get any further.
            check(error, "Ending the move");
            if (!reached) throw std::runtime_error("The axis stopped before position 400");
            std::this_thread::sleep_for(50ms);
            read("50 ms later");
            s.call("StartPos(1200)", [&] { return s.start(0, 1200); });  // What an application would do next.
            std::this_thread::sleep_for(50ms);
        };
    };
    m["movewait-done"] = {1, move_wait(End::none)};
    m["movewait-stop"] = {1, move_wait(End::stop)};
    m["movewait-limit"] = {1, move_wait(End::limit)};
    m["movewait-servooff"] = {1, move_wait(End::servo_off)};
    m["movewait-alarm"] = {1, move_wait(End::alarm)};
    m["movewait-estop"] = {1, move_wait(End::estop)};
    m["movewait-late-off"] = {1, move_wait(End::servo_off, true)};
    m["movewait-late-on"] = {1, move_wait(End::servo_off, true, true)};
    m["movewait-late-limit"] = {1, move_wait(End::limit, true)};

    // --- A move that is refused leaves motionComplete from the previous move ---
    m["movewait-refused"] = {1, [](S& s) {
        s.must("StartPos(500)", [&] { return s.start(0, 500); });
        s.must("Wait", [&] { return s.core.motion->Wait(0, timeout_ms); });
        s.must("SetServoOn(false)", [&] { return s.core.axisControl->SetServoOn(0, false, timeout_ms); });
        const int result = s.call("StartPos(1000) servo off", [&] { return s.start(0, 1000); });
        s.note("StartPos returned " + std::to_string(result) + ": motionComplete " + std::to_string(s.axis(0).motionComplete) + ", position " + text(s.axis(0).posCmd));
    }};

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
