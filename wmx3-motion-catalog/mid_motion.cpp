#include "harness.hpp"

#include <array>
#include <cstdio>

// New commands while an axis is moving: a jog the other way, an interpolation with other axes, a new slave coordinate.
// Also a step in a spline, and an output that stays on for a fixed time after a position.
namespace {
using S = Session;

void apply() { std::this_thread::sleep_for(20ms); }
std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
// Wait in engine cycles: the clock of a virtual machine can differ from them.
void cycles(S& s, long long n) {
    const auto end = s.status().cycleCounter[0] + n;
    s.until("cycles", [=](const auto& x) { return x.cycleCounter[0] >= end; });
}

// Linear interpolation of axes 0 to N-1.
template <std::size_t N>
int linear(S& s, const std::array<double, N>& target) {
    Motion::LinearIntplCommand c;
    c.axisCount = N;
    for (std::size_t i = 0; i < N; ++i) {
        c.axis[i] = int(i);
        c.target[i] = target[i];
    }
    c.profile = trapezoid();
    return s.core.motion->StartLinearIntplPos(&c);
}

// An event that writes output bit 0.0. off_state: also write the opposite value when the condition turns false.
void output_event(S& s, int id, EventInput& in, bool on, bool off_state = false) {
    IOEventOutput out;
    out.outputFunction = IOEventOutput::SetIOOutBit;
    out.output.setIOOutBit.byteAddress = 0;
    out.output.setIOOutBit.bitAddress = 0;
    out.output.setIOOutBit.invert = !on;
    out.output.setIOOutBit.setOffState = off_state;
    EventOption o;
    o.enable = true;
    int given = -1;
    s.must("SetEvent(" + std::to_string(id) + ")", [&] { return s.events_api.SetEvent(&given, &in, &out, id, &o); });
}
}

static void add_mid_motion(Catalog& m) {
    // --- A jog or a velocity command in the other direction ---
    enum { direct, stop_first };
    const auto velocity = [](S& s, double v, double a, double d) {
        Velocity::VelCommand c;
        c.axis = 0;
        c.profile = trapezoid(v, a, d);
        return s.core.velocity->StartVel(&c);
    };
    const auto reverse_jog = [](int way, double acc, double dec) {
        return [=](S& s) {
            s.must("StartJog(1000)", [&] { return s.jog(1000); });
            s.until_pos(500);
            if (way == stop_first) {
                s.must("Stop", [&] { return s.core.motion->Stop(0); });
                s.must("Wait", [&] { return s.core.motion->Wait(0); });
            }
            s.must("StartJog(-1000)", [&] { return s.jog(-1000, acc, dec); });
            cycles(s, 700);
            s.must("Stop", [&] { return s.core.motion->Stop(0); });
        };
    };
    m["revjog-direct"] = {1, reverse_jog(direct, accel, accel)};
    m["revjog-stop"] = {1, reverse_jog(stop_first, accel, accel)};
    m["revjog-dec2500"] = {1, reverse_jog(direct, accel, 2500)};
    m["revjog-acc2500"] = {1, reverse_jog(direct, 2500, accel)};
    m["revjog-stop-dec2500"] = {1, reverse_jog(stop_first, accel, 2500)};
    m["revjog-velocity"] = {1, [=](S& s) {
        s.must("SetAxisCommandMode(Velocity)", [&] { return s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Velocity); });
        s.defer([&s] { check(s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Position), "SetAxisCommandMode"); apply(); });
        apply();
        s.must("StartVel(1000)", [&] { return velocity(s, 1000, accel, accel); });
        s.until_pos(500);
        s.must("StartVel(-1000)", [&] { return velocity(s, -1000, accel, accel); });
        cycles(s, 700);
        s.must("Stop", [&] { return s.core.velocity->Stop(0); });
        s.until("stopped", [](const auto& x) { return std::abs(x.axesStatus[0].velocityCmd) < 1e-6; });
        cycles(s, 20);
    }};

    // --- A new linear interpolation for two of the three axes ---
    const auto subset = [](Config::LinearIntplOverrideType::T type, bool all) {
        return [=](S& s) {
            for (int i = 0; i < 3; ++i) {
                Config::MotionParam p;
                check(s.core.config->GetMotionParam(i, &p), "GetMotionParam");
                if (i == 0) s.note("default linearIntplOverrideType=" + std::to_string(p.linearIntplOverrideType));
                p.linearIntplOverrideType = type;
                check(s.core.config->SetMotionParam(i, &p), "SetMotionParam");
            }
            s.must("StartLinearIntplPos(600,600,600)", [&] { return linear<3>(s, {600, 600, 600}); });
            s.until_pos(200);
            if (all) s.must("StartLinearIntplPos(600,0,600)", [&] { return linear<3>(s, {600, 0, 600}); });
            else s.must("StartLinearIntplPos(600,0)", [&] { return linear<2>(s, {600, 0}); });
            cycles(s, 100);
            for (int i = 0; i < 3; ++i) s.must("Wait(" + std::to_string(i) + ")", [&] { return s.core.motion->Wait(i); });
            const auto x = s.status();
            s.note("stopped at " + num(x.axesStatus[0].posCmd) + ", " + num(x.axesStatus[1].posCmd) + ", " + num(x.axesStatus[2].posCmd));
        };
    };
    using Type = Config::LinearIntplOverrideType;
    m["linsub-fastblending"] = {3, subset(Type::FastBlending, false)};
    m["linsub-smoothing"] = {3, subset(Type::Smoothing, false)};
    m["linsub-blending"] = {3, subset(Type::Blending, false)};
    m["linsub-all"] = {3, subset(Type::FastBlending, true)};

    // --- A linear interpolation with an axis that is already moving ---
    enum { by_pos, by_jog, by_pos_stop, by_linear };
    const auto join = [](int way) {
        return [=](S& s) {
            if (way == by_jog) s.must("StartJog", [&] { return s.jog(1000); });
            else if (way == by_linear) s.must("StartLinearIntplPos(1000,0)", [&] { return linear<2>(s, {1000, 0}); });
            else s.must("StartPos(0,1000)", [&] { return s.start(0, 1000); });
            s.until_pos(300);
            if (way == by_pos_stop) {
                s.must("Stop", [&] { return s.core.motion->Stop(0); });
                s.must("Wait", [&] { return s.core.motion->Wait(0); });
            }
            s.call("StartLinearIntplPos(1000,500)", [&] { return linear<2>(s, {1000, 500}); });
            cycles(s, 300);
            if (way == by_jog) s.must("Stop", [&] { return s.core.motion->Stop(0); });
        };
    };
    m["linjoin-pos"] = {2, join(by_pos)};
    m["linjoin-jog"] = {2, join(by_jog)};
    m["linjoin-stop"] = {2, join(by_pos_stop)};
    m["linjoin-linear"] = {2, join(by_linear)};

    // --- Rewrite the coordinate of a slave while it follows, with matchPos FALSE and TRUE ---
    const auto rewrite = [](bool match, bool release) {
        return [=](S& s) {
            Config::SyncParam p;
            check(s.core.config->GetSyncParam(1, &p), "GetSyncParam");
            s.note("default matchPos=" + std::to_string(p.matchPos));
            const auto before = p;
            s.defer([&s, before] { auto b = before; check(s.core.config->SetSyncParam(1, &b), "SetSyncParam"); });
            p.matchPos = match;
            check(s.core.config->SetSyncParam(1, &p), "SetSyncParam");
            const auto start = s.status().axesStatus[1].encoderCommand;
            const auto say = [&](const std::string& when) {
                const auto x = s.status();
                const auto& b = x.axesStatus[1];
                s.note(when + ": master " + num(x.axesStatus[0].posCmd) + " slave " + num(b.posCmd) + ", syncPosCmd " + num(b.syncPosCmd) +
                       ", place " + std::to_string(b.encoderCommand - start));
            };
            s.must("StartPos(1,100)", [&] { return s.start(1, 100); });
            apply();
            s.settle();
            s.must("SetSyncMasterSlave", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
            s.must("StartPos(0,300)", [&] { return s.start(0, 300); });
            apply();
            s.settle();
            say("before");
            if (release) {
                s.must("ResolveSync", [&] { return s.core.sync->ResolveSync(1); });
                cycles(s, 20);
            }
            s.must("SetCommandPos(1,0)", [&] { return s.core.home->SetCommandPos(1, 0); });
            cycles(s, 50);
            say("rewritten");
            if (release) {
                s.must("SetSyncMasterSlave", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
                cycles(s, 20);
            }
            s.must("StartPos(0,500)", [&] { return s.start(0, 500); });
            apply();
            s.settle();
            say("moved together");
            s.must("ResolveSync", [&] { return s.core.sync->ResolveSync(1); });
            cycles(s, 50);
            say("released");
            s.must("StartPos(1,400)", [&] { return s.start(1, 400); });
            apply();
            s.settle();
            say("moved alone");
        };
    };
    m["slavepos-default"] = {2, rewrite(false, false)};
    m["slavepos-match"] = {2, rewrite(true, false)};
    m["slavepos-released"] = {2, rewrite(false, true)};

    // --- A short step of 50 between two long lines of a spline ---
    using Points = std::vector<std::array<double, 2>>;
    const auto step = [](Points source) {
        return [=](S& s) {
            check(s.advanced.advMotion->CreateSplineBuffer(0, 2000), "CreateSplineBuffer");
            s.defer([&s] { check(s.advanced.advMotion->FreeSplineBuffer(0), "FreeSplineBuffer"); });
            std::vector<AdvMotion::SplinePoint> p(source.size());
            for (std::size_t i = 0; i < p.size(); ++i) {
                p[i].pos[0] = source[i][0];
                p[i].pos[1] = source[i][1];
            }
            AdvMotion::TotalTimeSplineCommand c;
            c.dimensionCount = 2;
            c.axis[0] = 0;
            c.axis[1] = 1;
            c.totalTimeMilliseconds = 2000;
            s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, unsigned(p.size()), p.data()); });
        };
    };
    m["splinestep-none"] = {2, step({{0, 0}, {500, 0}, {550, 50}, {1050, 50}})};
    m["splinestep-middle"] = {2, step({{0, 0}, {250, 0}, {500, 0}, {550, 50}, {800, 50}, {1050, 50}})};
    m["splinestep-near"] = {2, step({{0, 0}, {450, 0}, {500, 0}, {550, 50}, {600, 50}, {1050, 50}})};
    m["splinestep-gradual"] = {2, step({{0, 0}, {200, 0}, {350, 0}, {450, 0}, {500, 0}, {550, 50}, {600, 50}, {700, 50}, {850, 50}, {1050, 50}})};
    m["splinestep-even"] = {2, [=](S& s) {
        Points p;
        for (int x = 0; x <= 500; x += 50) p.push_back({double(x), 0});
        for (int x = 550; x <= 1050; x += 50) p.push_back({double(x), 50});
        step(p)(s);
    }};

    // --- Output 0.0 on for 100 ms after axis 0 passes 500 ---
    // timed: a second event looks at the output itself. Otherwise: a window of +-50 around 500.
    const auto pulse = [](bool timed, double v, double target) {
        return [=](S& s) {
            CoreMotionEventInput at;
            if (timed) {
                at.inputFunction = CoreMotionEventInput::GreaterPos;
                at.input.greaterPos = {0, 500, false, false, false, false};
                output_event(s, 0, at, true);
                IOEventInput late;
                late.inputFunction = IOEventInput::DelayIOBit;
                late.input.delayIOBit.byteAddress = 0;
                late.input.delayIOBit.bitAddress = 0;
                late.input.delayIOBit.invert = false;
                late.input.delayIOBit.ioSourceType = IOSourceType::Output;
                late.input.delayIOBit.delayTime = 100;
                output_event(s, 1, late, false);
            } else {
                at.inputFunction = CoreMotionEventInput::EqualPos;
                at.input.equalPos = {0, 500, false, false, false, false, true, 50};
                output_event(s, 0, at, true, true);
            }
            cycles(s, 10);
            for (int i = 0; i < 2; ++i) {
                s.must("StartPos(" + num(target) + ")", [&] { return s.start(0, target, trapezoid(v, 4 * accel)); });
                cycles(s, 100);
                s.until_idle();
                cycles(s, 200);
                s.must("StartPos(0)", [&] { return s.start(0, 0, trapezoid(v, 4 * accel)); });
                cycles(s, 100);
                s.until_idle();
                cycles(s, 100);
            }
        };
    };
    m["pulse100-timed-1000"] = {1, pulse(true, 1000, 1000)};
    m["pulse100-timed-4000"] = {1, pulse(true, 4000, 1000)};
    m["pulse100-timed-near"] = {1, pulse(true, 1000, 520)};
    m["pulse100-window-1000"] = {1, pulse(false, 1000, 1000)};
    m["pulse100-window-4000"] = {1, pulse(false, 4000, 1000)};
    m["pulse100-window-near"] = {1, pulse(false, 1000, 520)};
}
static Register registered(add_mid_motion);
