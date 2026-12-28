#include "harness.hpp"

#include <cstdio>

// Choosing and changing the speed of one axis: a zero or negative OverrideVel, moves that take the same time
// for every distance, constant deceleration to a target, braking with other profile types, and unequal
// acceleration and deceleration.
namespace {
using S = Session;

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
void state(S& s, const std::string& when) {
    const auto a = s.axis(0);
    const char* op = a.opState == OperationState::Idle ? "Idle" : a.opState == OperationState::Pos ? "Pos" : a.opState == OperationState::Jog ? "Jog" : a.opState == OperationState::Velocity ? "Velocity" : "other";
    s.note(when + ": pos=" + num(a.posCmd) + " vel=" + num(a.velocityCmd) + " opState=" + op);
}
}

static void add_speed_profiles(Catalog& m) {
    // --- OverrideVel with 0 or a negative velocity, 300 ms later 1000 again ---
    const auto override_moving = [](bool jog, double v) {
        return [=](S& s) {
            if (jog) s.must("StartJog(1000)", [&] { return s.jog(1000); });
            else s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            s.until_pos(400);
            s.call("OverrideVel(" + num(v) + ")", [&] { return s.override_vel(v); });
            std::this_thread::sleep_for(300ms);
            state(s, "300 ms later");
            s.call("OverrideVel(1000)", [&] { return s.override_vel(1000); });
            std::this_thread::sleep_for(200ms);
            if (jog) s.call("Stop", [&] { return s.core.motion->Stop(0); });
        };
    };
    m["ovzero-pos-zero"] = {1, override_moving(false, 0)};
    m["ovzero-pos-negative"] = {1, override_moving(false, -500)};
    m["ovzero-jog-zero"] = {1, override_moving(true, 0)};
    m["ovzero-jog-negative"] = {1, override_moving(true, -500)};
    const auto override_velocity_mode = [](double v) {
        return [=](S& s) {
            check(s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Velocity), "SetAxisCommandMode");
            std::this_thread::sleep_for(5ms);
            Velocity::VelCommand run(0, trapezoid());
            s.must("StartVel(1000)", [&] { return s.core.velocity->StartVel(&run); });
            s.until_pos(400);
            Velocity::VelCommand c;
            c.axis = 0;
            c.profile.velocity = v;
            s.call("Velocity::OverrideVel(" + num(v) + ")", [&] { return s.core.velocity->OverrideVel(&c); });
            std::this_thread::sleep_for(300ms);
            state(s, "300 ms later");
            c.profile.velocity = 1000;
            s.call("Velocity::OverrideVel(1000)", [&] { return s.core.velocity->OverrideVel(&c); });
            std::this_thread::sleep_for(200ms);
            s.call("Velocity::Stop", [&] { return s.core.velocity->Stop(0); });
        };
    };
    m["ovzero-vel-zero"] = {1, override_velocity_mode(0)};
    m["ovzero-vel-negative"] = {1, override_velocity_mode(-500)};

    // --- The same time for every distance ---
    const auto move = [](double target, Profile p) { return [=](S& s) { s.must("StartPos(" + num(target) + ")", [&] { return s.start(0, target, p); }); }; };
    const auto parabolic_velocity = [](double jerk_ratio) {
        Profile p;
        p.type = ProfileType::ParabolicVelocity;
        p.velocity = speed;  // Not used by this profile type
        p.accTimeMilliseconds = 200;
        p.decTimeMilliseconds = 200;
        p.jerkAccRatio = jerk_ratio;
        p.jerkDecRatio = jerk_ratio;
        return p;
    };
    for (int distance : {50, 200, 800}) {
        m["equaltime-trapezoidal-" + std::to_string(distance)] = {1, move(distance, trapezoid())};
        m["equaltime-parabolic-" + std::to_string(distance)] = {1, move(distance, parabolic_velocity(0))};
    }
    m["equaltime-parabolic-800-jerk1"] = {1, move(800, parabolic_velocity(1))};

    // --- From 1000 at position 400 to a stop at the target ---
    const auto approach = [](ProfileType::T type, double v, double target) {
        return [=](S& s) {
            s.must("StartPos(2000)", [&] { return s.start(0, 2000); });
            s.until_pos(400);
            auto p = trapezoid(v);
            p.type = type;
            s.call("StartPos(" + num(target) + ")", [&] { return s.start(0, target, p); });
        };
    };
    m["constdec-trapezoidal-800"] = {1, approach(ProfileType::Trapezoidal, 1000, 800)};
    m["constdec-v0-800"] = {1, approach(ProfileType::ConstantDec, 0, 800)};
    m["constdec-v400-800"] = {1, approach(ProfileType::ConstantDec, 400, 800)};
    m["constdec-v600-800"] = {1, approach(ProfileType::ConstantDec, 600, 800)};
    m["constdec-trapezoidal-1800"] = {1, approach(ProfileType::Trapezoidal, 1000, 1800)};
    m["constdec-v0-1800"] = {1, approach(ProfileType::ConstantDec, 0, 1800)};

    // --- Braking with each profile type: Stop, and a target 70 ahead of position 400 ---
    const std::map<std::string, Profile> types = {
        {"trapezoidal", trapezoid()},
        {"scurve", Profile::SetupSCurve(1000, 10000, 10000)},
        {"jerklimited", Profile::SetupJerkLimited(1000, 10000, 10000, 100000, 100000)},
    };
    for (const auto& [name, profile] : types) {
        const auto brake = [p = profile](bool stop) {
            return [=](S& s) {
                s.must("StartPos(1000)", [&] { return s.start(0, 1000, p); });
                s.until_pos(400);
                if (stop) s.call("Stop", [&] { return s.core.motion->Stop(0); });
                else s.call("OverridePos(470)", [&] { return s.override_pos(470); });
            };
        };
        m["brake-stop-" + name] = {1, brake(true)};
        m["brake-near-" + name] = {1, brake(false)};
    }

    // --- Softer deceleration, with and without stronger acceleration to make up the time ---
    for (int distance : {50, 400}) {
        const auto d = std::to_string(distance);
        m["asym-equal-" + d] = {1, move(distance, Profile::SetupTrapezoidal(1000, 10000, 10000))};
        m["asym-softdec-" + d] = {1, move(distance, Profile::SetupTrapezoidal(1000, 10000, 6000))};
        m["asym-balanced-" + d] = {1, move(distance, Profile::SetupTrapezoidal(1000, 30000, 6000))};
    }
}
static Register registered(add_speed_profiles);
