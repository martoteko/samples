#include "harness.hpp"

#include <array>

namespace {
using S = Session;
using Points = std::vector<std::array<double, 2>>;
constexpr double pi = 3.14159265358979323846;

const Points corner_points = {{0, 0}, {300, 0}, {300, 300}, {600, 300}, {600, 0}};

// An arch of ten segments. Only its middle point (index 5) is raised.
Points arch_points(double raise) {
    Points p = {{0, 0}, {100, 10}, {200, 35}, {300, 65}, {400, 90}, {500, 100},
                {600, 90}, {700, 65}, {800, 35}, {900, 10}, {1000, 0}};
    p[5][1] += raise;
    return p;
}

Points circle_points(int segments) {
    Points p;
    for (int i = 0; i <= segments; ++i) {
        const double a = 2 * pi * i / segments;
        p.push_back({200 - 200 * std::cos(a), 200 * std::sin(a)});
    }
    return p;
}

std::vector<AdvMotion::SplinePoint> spline_points(const Points& source) {
    std::vector<AdvMotion::SplinePoint> p(source.size());
    for (std::size_t i = 0; i < p.size(); ++i) {
        p[i].pos[0] = source[i][0];
        p[i].pos[1] = source[i][1];
    }
    return p;
}

void spline_buffer(S& s) {
    check(s.advanced.advMotion->CreateSplineBuffer(0, 2000), "CreateSplineBuffer");
    s.defer([&s] { check(s.advanced.advMotion->FreeSplineBuffer(0), "FreeSplineBuffer"); });
}

template <class Command>
Command spline_command() {
    Command c;
    c.dimensionCount = 2;
    c.axis[0] = 0;
    c.axis[1] = 1;
    return c;
}

// The whole curve in a fixed time. basis = true uses a cubic basis spline.
auto total_time_spline(Points source, double milliseconds, bool basis = false) {
    return [=](S& s) {
        spline_buffer(s);
        auto p = spline_points(source);
        auto c = spline_command<AdvMotion::TotalTimeSplineCommand>();
        c.totalTimeMilliseconds = milliseconds;
        const auto n = static_cast<unsigned>(p.size());
        if (basis) s.must("StartCBSplinePos", [&] { return s.advanced.advMotion->StartCBSplinePos(0, &c, n, p.data()); });
        else s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, n, p.data()); });
        s.until("idle", [](const auto& x) { return x.axesStatus[0].opState != OperationState::Idle; });
        s.until_idle();
    };
}

// The same arch with every point 200 ms apart.
auto point_time_arch(double raise, bool basis = false) {
    return [=](S& s) {
        spline_buffer(s);
        auto p = spline_points(arch_points(raise));
        auto c = spline_command<AdvMotion::PointTimeSplineCommand>();
        std::vector<double> at;
        for (std::size_t i = 0; i < p.size(); ++i) at.push_back(200.0 * i);
        const auto n = static_cast<unsigned>(p.size());
        if (basis) s.must("StartCBSplinePos", [&] { return s.advanced.advMotion->StartCBSplinePos(0, &c, n, p.data(), at.data()); });
        else s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, n, p.data(), at.data()); });
        std::this_thread::sleep_for(50ms);
        s.until_idle();
    };
}

// The same arch as fast as the axis limits allow.
auto limited_arch(double raise) {
    return [=](S& s) {
        spline_buffer(s);
        auto p = spline_points(arch_points(raise));
        auto c = spline_command<AdvMotion::VelAccLimitedSplineCommand>();
        for (int i : {0, 1}) {
            c.velLimit[i] = 1000;
            c.accLimit[i] = 10000;
        }
        c.compositeVel = 1000;
        c.compositeAcc = 10000;
        c.sampleMultiplier = 50;
        const auto n = static_cast<unsigned>(p.size());
        s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, n, p.data()); });
        std::this_thread::sleep_for(50ms);
        s.until_idle();
    };
}

template <class Circle>
void plane(Circle& c) {
    c.axis[0] = 0;
    c.axis[1] = 1;
    c.profile = trapezoid();
}

Motion::CenterAndLengthCircularIntplCommand half_circle(double center, bool clockwise) {
    Motion::CenterAndLengthCircularIntplCommand c;
    plane(c);
    c.centerPos[0] = center;
    c.centerPos[1] = 0;
    c.arcLengthDegree = 180;
    c.clockwise = clockwise;
    return c;
}

void motion_param(S& s, const std::function<void(Config::MotionParam&)>& edit) {
    for (int i : {0, 1}) {
        Config::MotionParam p;
        check(s.core.config->GetMotionParam(i, &p), "GetMotionParam");
        edit(p);
        check(s.core.config->SetMotionParam(i, &p), "SetMotionParam");
    }
    std::this_thread::sleep_for(20ms);
}

std::string xy(S& s) {
    const auto x = s.status();
    return std::to_string(std::lround(x.axesStatus[0].posCmd)) + "," + std::to_string(std::lround(x.axesStatus[1].posCmd));
}
}

static void add_paths(Catalog& m) {
    // --- Splines ---
    m["spline-total-time"] = {2, total_time_spline(corner_points, 1500)};
    m["spline-point-time"] = {2, [](S& s) {
        spline_buffer(s);
        auto p = spline_points(corner_points);
        auto c = spline_command<AdvMotion::PointTimeSplineCommand>();
        double at[] = {0, 300, 900, 1200, 1500};  // The second segment gets twice the time.
        s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, 5, p.data(), at); });
        std::this_thread::sleep_for(50ms);
        s.until_idle();
    }};
    const auto vel_limit = [](unsigned samples) { return [=](S& s) {
        spline_buffer(s);
        auto p = spline_points(corner_points);
        auto c = spline_command<AdvMotion::VelAccLimitedSplineCommand>();
        for (int i : {0, 1}) {
            c.velLimit[i] = 1000;
            c.accLimit[i] = 10000;
        }
        c.compositeVel = 1000;
        c.compositeAcc = 10000;
        c.sampleMultiplier = samples;
        s.must("StartCSplinePos", [&] { return s.advanced.advMotion->StartCSplinePos(0, &c, 5, p.data()); });
        std::this_thread::sleep_for(50ms);
        s.until_idle();
    }; };
    m["spline-vel-limit"] = {2, vel_limit(50)};
    m["spline-vel-limit-300"] = {2, vel_limit(300)};
    for (int n : {4, 8, 32}) m["spline-circle-" + std::to_string(n)] = {2, total_time_spline(circle_points(n), 1500)};
    m["spline-basis"] = {2, total_time_spline(corner_points, 1500, true)};

    // --- One point of a spline moved by 20 or 40 ---
    for (int raise : {0, 20, 40}) {
        const auto suffix = "-" + std::to_string(raise);
        m["splinemove-pointtime" + suffix] = {2, point_time_arch(raise)};
        m["splinemove-basis" + suffix] = {2, point_time_arch(raise, true)};
        m["splinemove-totaltime" + suffix] = {2, total_time_spline(arch_points(raise), 2000)};
        m["splinemove-limited" + suffix] = {2, limited_arch(raise)};
    }

    // --- Helix: two turns of radius 100 while Z moves 500 ---
    const auto helix = [](Motion::HelicalIntplProfileType::T type) {
        return [=](S& s) {
            Motion::HelicalIntplCommand c;
            plane(c);
            c.zAxis = 2;
            c.centerPos[0] = 100;
            c.centerPos[1] = 0;
            c.zEndPos = 500;
            c.arcLengthDegree = 720;
            c.clockwise = true;
            c.helicalProfileType = type;
            s.must("StartHelicalIntplPos", [&] { return s.core.motion->StartHelicalIntplPos(&c); });
            std::this_thread::sleep_for(50ms);
            s.until_idle(2);
        };
    };
    m["helix-helical"] = {3, helix(Motion::HelicalIntplProfileType::Helical)};
    m["helix-circular"] = {3, helix(Motion::HelicalIntplProfileType::Circular)};
    m["helix-linear"] = {3, helix(Motion::HelicalIntplProfileType::Linear)};

    // --- A second arc while the first is running ---
    const auto arc_override = [](Config::CircularIntplOverrideType::T type) {
        return [=](S& s) {
            motion_param(s, [=](auto& p) { p.circularIntplOverrideType = type; });
            auto first = half_circle(200, true);
            check(s.core.motion->StartCircularIntplPos(&first), "First arc");
            s.until_pos(200);
            auto second = half_circle(600, false);
            s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&second); });
        };
    };
    m["arc-override-fast"] = {2, arc_override(Config::CircularIntplOverrideType::FastBlending)};
    m["arc-override-blend"] = {2, arc_override(Config::CircularIntplOverrideType::Blending)};
    m["arc-after-idle"] = {2, [](S& s) {
        auto first = half_circle(200, true);
        check(s.core.motion->StartCircularIntplPos(&first), "First arc");
        std::this_thread::sleep_for(50ms);
        s.until_idle();
        auto second = half_circle(600, false);
        s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&second); });
    }};

    // --- Center and end that do not describe one circle ---
    const auto center_end = [](double cx, double cy, double ex, double ey) {
        return [=](S& s) {
            Motion::CenterAndEndCircularIntplCommand c;
            plane(c);
            c.centerPos[0] = cx;
            c.centerPos[1] = cy;
            c.endPos[0] = ex;
            c.endPos[1] = ey;
            c.clockwise = true;
            s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["arc-end-match"] = {2, center_end(200, 0, 400, 0)};
    m["arc-end-off"] = {2, center_end(200, 0, 500, 0)};
    m["arc-end-side"] = {2, center_end(200, 0, 300, 300)};
    m["arc-radius-small"] = {2, [](S& s) {
        Motion::RadiusAndEndCircularIntplCommand c;
        plane(c);
        c.radius = 100;  // Endpoints 400 apart need at least 200.
        c.endPos[0] = 400;
        c.endPos[1] = 0;
        c.clockwise = true;
        s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
        std::this_thread::sleep_for(50ms);
    }};

    // --- Which axis sets the speed of a line ---
    const auto calc = [](Config::LinearIntplProfileCalcMode::T mode) {
        return [=](S& s) {
            motion_param(s, [=](auto& p) { p.linearIntplProfileCalcMode = mode; });
            Motion::LinearIntplCommand c;
            c.axisCount = 2;
            c.axis[0] = 0;
            c.axis[1] = 1;
            c.target[0] = 1000;
            c.target[1] = 500;
            c.profile = trapezoid();
            c.maxVelocity[0] = 1000;
            c.maxVelocity[1] = 300;
            for (int i : {0, 1}) c.maxAcc[i] = c.maxDec[i] = 10000;
            s.must("StartLinearIntplPos", [&] { return s.core.motion->StartLinearIntplPos(&c); });
            std::this_thread::sleep_for(50ms);
            s.until_idle();
        };
    };
    m["linecalc-limit"] = {2, calc(Config::LinearIntplProfileCalcMode::AxisLimit)};
    m["linecalc-slowest"] = {2, calc(Config::LinearIntplProfileCalcMode::MatchSlowestAxis)};
    m["linecalc-farthest"] = {2, calc(Config::LinearIntplProfileCalcMode::MatchFarthestAxis)};

    // --- Path interpolation speed multiplier ---
    const auto multiplier = [](std::vector<double> values, int pause_ms, bool resume = false) {
        return [=](S& s) {
            check(s.advanced.advMotion->CreatePathIntplBuffer(0, 100), "CreatePathIntplBuffer");
            s.defer([&s] { check(s.advanced.advMotion->FreePathIntplBuffer(0), "FreePathIntplBuffer"); });
            auto c = std::make_unique<AdvMotion::PathIntplCommand>();
            c->axis[0] = 0;
            c->axis[1] = 1;
            c->numPoints = 1;
            c->type[0] = AdvMotion::PathIntplSegmentType::Linear;
            c->profile[0] = trapezoid();
            c->target[0][0] = 1500;
            c->target[1][0] = 0;
            check(s.advanced.advMotion->StartPathIntplPos(c.get()), "StartPathIntplPos");
            s.until_pos(400);
            for (double v : values) {
                s.call("Multiplier(" + std::to_string(v).substr(0, 4) + ")", [&] { return s.advanced.advMotion->OverridePathIntplVelocityMultiplier(0, v); });
                std::this_thread::sleep_for(std::chrono::milliseconds(pause_ms));
            }
            if (resume) s.call("Resume", [&] { return s.core.motion->Resume(0); });
        };
    };
    m["pathmult-zero"] = {2, multiplier({0, 1}, 300)};
    m["pathmult-resume"] = {2, multiplier({0.5, 0}, 300, true)};
    m["pathmult-range"] = {2, multiplier({2.5, 2}, 100)};

    // --- Path interpolation with a rotational axis: an L-shaped path ---
    const auto rotation = [](int style) {  // 0: default, 1: ignore the corner angle, 2: smooth the corner
        return [=](S& s) {
            check(s.core.config->SetSingleTurn(2, true, 360), "SetSingleTurn");
            std::this_thread::sleep_for(20ms);
            auto* a = s.advanced.advMotion;
            check(a->CreatePathIntplWithRotationBuffer(0, 100), "CreatePathIntplWithRotationBuffer");
            s.defer([&s] {
                s.advanced.advMotion->ClearPathIntplWithRotation(0);
                check(s.advanced.advMotion->FreePathIntplWithRotationBuffer(0), "FreePathIntplWithRotationBuffer");
            });
            AdvMotion::PathIntplWithRotationConfiguration f;
            f.axis[0] = 0;
            f.axis[1] = 1;
            f.rotationalAxis = 2;
            f.disableXYRotationalMotion = true;
            f.angleCorrectionProfile = trapezoid(360, 3600);
            if (style) {
                f.enableConstProfile = true;
                f.angleCorrectionMinimumAngle = style == 1 ? 100 : 0.01;
                f.enableAutoSmooth = style == 2;
            }
            check(a->SetPathIntplWithRotationConfiguration(0, &f), "SetPathIntplWithRotationConfiguration");
            auto c = std::make_unique<AdvMotion::PathIntplWithRotationCommand>();
            c->numPoints = 2;
            for (int i : {0, 1}) {
                c->point[i].type = AdvMotion::PathIntplSegmentType::Linear;
                c->point[i].profile = trapezoid();
                c->point[i].target[0] = 500;
                c->point[i].target[1] = i ? 500 : 0;
                c->point[i].autoSmoothRadius = 100;
            }
            check(a->AddPathIntplWithRotationCommand(0, c.get()), "AddPathIntplWithRotationCommand");
            s.must("StartPathIntplWithRotation", [&] { return a->StartPathIntplWithRotation(0); });
            std::this_thread::sleep_for(50ms);
            s.until("path idle", [&](const auto&) {
                AdvMotion::PathIntplWithRotationStatus p;
                check(a->GetPathIntplWithRotationStatus(0, &p), "GetPathIntplWithRotationStatus");
                return p.state == AdvMotion::PathIntplWithRotationState::Idle;
            });
        };
    };
    m["pathrot-default"] = {3, rotation(0)};
    m["pathrot-ignore"] = {3, rotation(1)};
    m["pathrot-smooth"] = {3, rotation(2)};

    // --- Output bit mask ---
    m["outmask-write"] = {1, [](S& s) {
        s.defer([&s] {
            check(s.io.SetOutBitMaskByte(0, 0xFF), "Restore the bit mask");
            check(s.io.SetOutBitMaskMode(false), "Disable the bit mask");
        });
        const auto show = [&] {
            std::this_thread::sleep_for(20ms);
            unsigned char v = 0;
            check(s.io.GetOutByte(0, &v), "GetOutByte");
            s.note("GetOutByte=" + std::to_string(v));
            std::this_thread::sleep_for(20ms);
        };
        check(s.io.SetOutBitMaskByte(0, 0xFE), "SetOutBitMaskByte");  // Bit 0 is protected.
        s.must("SetOutBitMaskMode(true)", [&] { return s.io.SetOutBitMaskMode(true); });
        s.call("SetOutBit(0,0,1)", [&] { return s.io.SetOutBit(0, 0, 1); });
        show();
        s.call("SetOutBit(0,1,1)", [&] { return s.io.SetOutBit(0, 1, 1); });
        show();
        s.call("SetOutByte(0,0x0F)", [&] { return s.io.SetOutByte(0, 0x0F); });
        show();
        s.must("SetOutBitMaskMode(false)", [&] { return s.io.SetOutBitMaskMode(false); });
        show();
        s.call("SetOutBit(0,0,1) unmasked", [&] { return s.io.SetOutBit(0, 0, 1); });
        show();
    }};
}
static Register registered(add_paths);
