#include "harness.hpp"

namespace {
using S = Session;

void set_overtravel(S& s, Config::ProhibitOvertravelType::T type) {
    Config::MotionParam p;
    check(s.core.config->GetMotionParam(0, &p), "GetMotionParam");
    p.prohibitOvertravel = type;
    check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
}

void still(S& s) { s.until("standstill", [](const auto& x) { return x.axesStatus[0].opState == OperationState::Idle && x.axesStatus[0].velocityCmd == 0; }); }

Profile cti(double v, double a) {
    auto p = trapezoid(v, a);
    p.type = ProfileType::CycleTimeIndependentTrapezoidal;
    return p;
}
}

static void add_profiles(Catalog& m) {
    // --- Targets that are too close, or already passed ---
    using Over = Config::ProhibitOvertravelType;
    const auto retarget = [](Over::T type, double target) {
        return [=](S& s) {
            set_overtravel(s, type);
            s.start(0, 1000);
            s.until_pos(400);
            s.call("StartPos(" + std::to_string(int(target)) + ")", [&] { return s.start(0, target); });
        };
    };
    m["overtravel-close-disabled"] = {1, retarget(Over::Disabled, 430)};
    m["overtravel-close-changedec"] = {1, retarget(Over::ChangeDeceleration, 430)};
    m["overtravel-close-changevel"] = {1, retarget(Over::ChangeInitialVelocity, 430)};
    m["overtravel-behind-disabled"] = {1, retarget(Over::Disabled, 200)};
    m["overtravel-behind-changedec"] = {1, retarget(Over::ChangeDeceleration, 200)};
    m["overtravel-behind-changevel"] = {1, retarget(Over::ChangeInitialVelocity, 200)};

    // --- End velocity: next command before the target, after it, or never ---
    const auto end_velocity = [](int next) {
        return [=](S& s) {
            s.start(0, 500, Profile::SetupTrapezoidal(1000, 10000, 10000, 0, 300));
            if (next == 1) s.until_pos(480);  // Already slowing toward 300
            if (next == 2) { still(s); std::this_thread::sleep_for(30ms); }
            if (next) s.call("StartPos(1000)", [&] { return s.start(0, 1000); });
        };
    };
    m["endvel-no-next"] = {1, end_velocity(0)};
    m["endvel-next-early"] = {1, end_velocity(1)};
    m["endvel-next-late"] = {1, end_velocity(2)};

    // --- Profile shapes ---
    const auto move = [](double target, Profile p) { return [=](S& s) { s.must("StartPos", [&] { return s.start(0, target, p); }); }; };
    const auto curves = [&](const std::string& prefix, double target) {
        m[prefix + "-trapezoidal"] = {1, move(target, trapezoid())};
        m[prefix + "-scurve-avg10000"] = {1, move(target, Profile::SetupSCurve(1000, 10000, 10000))};
        m[prefix + "-scurve-avg5000"] = {1, move(target, Profile::SetupSCurve(1000, 5000, 5000))};
        m[prefix + "-jerklimited"] = {1, move(target, Profile::SetupJerkLimited(1000, 10000, 10000, 400000, 400000))};
    };
    curves("shape-long", 1000);
    curves("shape-short", 50);

    m["twovel-1000"] = {1, move(1000, Profile::SetupTwoVelocityTrapezoidal(300, 10000, 10000, 1000))};
    m["twovel-100"] = {1, move(100, Profile::SetupTwoVelocityTrapezoidal(300, 10000, 10000, 1000))};
    m["twovel-20"] = {1, move(20, Profile::SetupTwoVelocityTrapezoidal(300, 10000, 10000, 1000))};
    m["twovel-5"] = {1, move(5, Profile::SetupTwoVelocityTrapezoidal(300, 10000, 10000, 1000))};

    const auto time_acc = [](double v) {
        return [=](S& s) {
            s.start(0, 1000, Profile::SetupTimeAccTrapezoidal(500, 100, 100));
            s.until_pos(200);
            s.call("OverrideVel(" + std::to_string(int(v)) + ")", [&] { return s.override_vel(v); });
        };
    };
    m["timeacc-to-600"] = {1, time_acc(600)};
    m["timeacc-to-2000"] = {1, time_acc(2000)};
    m["timeacc-to-250"] = {1, time_acc(250)};
    m["timeacc-short"] = {1, move(10, Profile::SetupTimeAccTrapezoidal(500, 100, 100))};

    m["fraction-trapezoidal"] = {1, move(10, trapezoid(777, 100000))};
    m["fraction-cti"] = {1, move(10, cti(777, 100000))};
    auto with_end_velocity = Profile::SetupTrapezoidal(777, 100000, 100000, 0, 300);
    m["fraction-trapezoidal-end300"] = {1, move(10, with_end_velocity)};
    with_end_velocity.type = ProfileType::CycleTimeIndependentTrapezoidal;
    m["fraction-cti-end300"] = {1, move(10, with_end_velocity)};
    m["fraction-trapezoidal-long"] = {1, move(1000, trapezoid(777, 100000))};
    m["fraction-cti-long"] = {1, move(1000, cti(777, 100000))};

    // --- Soft limits with a separate stop type for each direction ---
    const auto limited_jog = [](double v, Config::LimitSwitchType::T positive, Config::LimitSwitchType::T negative) {
        return [=](S& s) {
            const bool homed = s.axis(0).homeDone;
            s.defer([&s, homed] { check(s.core.home->SetHomeDone(0, homed), "Restore HomeDone"); });
            check(s.core.home->SetHomeDone(0, true), "SetHomeDone");
            Config::LimitParam p;
            check(s.core.config->GetLimitParam(0, &p), "GetLimitParam");
            p.softLimitType = Config::LimitSwitchType::SeparatePositiveLSNegativeLS;
            p.positiveSoftLimitType = positive;
            p.negativeSoftLimitType = negative;
            p.softLimitPositivePos = 300;
            p.softLimitNegativePos = -300;
            p.lsDec = 10000;
            p.lsSlowDec = 2500;
            check(s.core.config->SetLimitParam(0, &p), "SetLimitParam");
            s.jog(v);
            s.until("limit", [](const auto& x) { return std::abs(x.axesStatus[0].posCmd) > 300 || !x.axesStatus[0].servoOn; });
            s.until("standstill", [](const auto& x) { return x.axesStatus[0].velocityCmd == 0; });
            std::this_thread::sleep_for(50ms);
            s.call("StartJog(same direction)", [&] { return s.jog(v / 10); });
            std::this_thread::sleep_for(50ms);
            s.core.motion->Stop(0);
            std::this_thread::sleep_for(50ms);
            s.call("StartJog(away)", [&] { return s.jog(-v / 5); });
            std::this_thread::sleep_for(300ms);
            s.call("Stop", [&] { return s.core.motion->Stop(0); });
        };
    };
    using L = Config::LimitSwitchType;
    m["softsplit-positive-dec"] = {1, limited_jog(1000, L::Dec, L::SlowDec)};
    m["softsplit-negative-slowdec"] = {1, limited_jog(-1000, L::Dec, L::SlowDec)};
    m["softsplit-negative-servooff"] = {1, limited_jog(-1000, L::Dec, L::ServoOff)};
}
static Register registered(add_profiles);
