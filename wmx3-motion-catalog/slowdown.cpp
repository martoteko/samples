#include "harness.hpp"

namespace {
using S = Session;

int set_factor(S& s, unsigned factor) {
    Config::MotionSlowdownParam p;
    p.slowdownFactor = factor;
    return s.core.config->SetMotionSlowdownParam(0, &p);
}
void restore_later(S& s) {
    s.defer([&s] { check(set_factor(s, 1), "Restore slowdown factor"); });
}
void change(S& s, unsigned factor) {
    s.must("slowdownFactor=" + std::to_string(factor), [&] { return set_factor(s, factor); });
}
void note_factor(S& s) {
    Config::MotionSlowdownParam p;
    check(s.core.config->GetMotionSlowdownParam(0, &p), "GetMotionSlowdownParam");
    s.note("slowdownFactor=" + std::to_string(p.slowdownFactor));
}
// A slowed axis reports velocity 0 between profile steps, so wait for Idle instead of zero velocity.
void started(S& s) {
    s.until("start", [](const auto& x) { return x.axesStatus[0].opState != OperationState::Idle; });
}
}

static void add_slowdown(Catalog& m) {
    // --- The same move with a different slowdown factor ---
    for (const unsigned factor : {1u, 2u, 4u}) {
        m["slowfactor-" + std::to_string(factor)] = {1, [=](S& s) {
            restore_later(s);
            change(s, factor);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            started(s);
            s.until_idle();
        }};
    }

    // --- Stop during cruise, called a chosen number of cycles after the position advanced to 500 ---
    // The effect depends on whether the engine handles the stop right after a profile step or after a cycle without one.
    const auto stop = [](unsigned factor, int wait, bool quick) {
        return [=](S& s) {
            restore_later(s);
            change(s, factor);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            long long step = 0;
            s.until("position 500", [&](const auto& x) {
                step = x.cycleCounter[0];
                return x.axesStatus[0].posCmd >= 500;
            });
            s.until("cycle", [&](const auto& x) { return x.cycleCounter[0] >= step + wait; });
            if (quick) s.must("ExecQuickStop", [&] { return s.core.motion->ExecQuickStop(0); });
            else s.must("Stop", [&] { return s.core.motion->Stop(0, accel); });
            s.until_idle();
        };
    };
    m["slowfactor-stop-1"] = {1, stop(1, 0, false)};
    m["slowfactor-quickstop-1"] = {1, stop(1, 0, true)};
    for (const int wait : {0, 1}) {
        m["slowfactor-stop-2-wait" + std::to_string(wait)] = {1, stop(2, wait, false)};
        m["slowfactor-quickstop-2-wait" + std::to_string(wait)] = {1, stop(2, wait, true)};
    }
    for (const int wait : {0, 1, 2, 3}) m["slowfactor-stop-4-wait" + std::to_string(wait)] = {1, stop(4, wait, false)};

    // --- Half speed for the middle of one move: slowdown factor or velocity override ---
    m["slowfactor-change"] = {1, [](S& s) {
        restore_later(s);
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        s.until_pos(300);
        change(s, 2);
        s.until_pos(700);
        change(s, 1);
        s.until_idle();
    }};
    m["slowfactor-overridevel"] = {1, [](S& s) {
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        s.until_pos(300);
        s.must("OverrideVel(500)", [&] { return s.override_vel(500); });
        s.until_pos(700);
        s.must("OverrideVel(1000)", [&] { return s.override_vel(1000); });
        s.until_idle();
    }};

    // --- 0 is outside the documented range ---
    m["slowfactor-zero"] = {1, [](S& s) {
        restore_later(s);
        change(s, 2);
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        s.until_pos(300);
        s.call("slowdownFactor=0", [&] { return set_factor(s, 0); });
        note_factor(s);
        s.until_idle();
    }};
}
static Register registered(add_slowdown);
