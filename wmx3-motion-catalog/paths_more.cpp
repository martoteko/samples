#include "harness.hpp"

#include <algorithm>
#include <array>
#include <cstdio>

// Paths that are easy to describe wrongly or hard to continue: arcs through a point, groups of PVT axes,
// a speed for each segment, the center of a rotary table, and restarting a path after Stop.
namespace {
using S = Session;
constexpr double pi = 3.14159265358979323846;

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
std::string place(S& s, int axes = 2) {
    const auto x = s.status();
    std::string t = "(";
    for (int i = 0; i < axes; ++i) t += (i ? ", " : "") + num(x.axesStatus[i].posCmd);
    return t + ")";
}
void rest(S& s) {
    std::this_thread::sleep_for(50ms);
    for (int i = 0; i < axis_count; ++i) {
        s.until("idle or servo off", [=](const auto& x) {
            return x.axesStatus[i].opState == OperationState::Idle || !x.axesStatus[i].servoOn;
        });
    }
    s.settle();
}

using RotationPath = AdvMotion::PathIntplWithRotationCommand;
void rotation_buffer(S& s) {
    check(s.advanced.advMotion->CreatePathIntplWithRotationBuffer(0, 100), "CreatePathIntplWithRotationBuffer");
    s.defer([&s] {
        s.advanced.advMotion->ClearPathIntplWithRotation(0);
        check(s.advanced.advMotion->FreePathIntplWithRotationBuffer(0), "FreePathIntplWithRotationBuffer");
    });
}
int try_lines(S& s, const std::vector<std::array<double, 2>>& points) {
    auto c = std::make_unique<RotationPath>();
    c->numPoints = static_cast<unsigned>(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        c->point[i].type = AdvMotion::PathIntplSegmentType::Linear;
        c->point[i].profile = trapezoid();
        c->point[i].target[0] = points[i][0];
        c->point[i].target[1] = points[i][1];
    }
    return s.advanced.advMotion->AddPathIntplWithRotationCommand(0, c.get());
}
void add_lines(S& s, const std::vector<std::array<double, 2>>& points) { check(try_lines(s, points), "AddPathIntplWithRotationCommand"); }
AdvMotion::PathIntplWithRotationStatus path_status(S& s) {
    AdvMotion::PathIntplWithRotationStatus p;
    check(s.advanced.advMotion->GetPathIntplWithRotationStatus(0, &p), "GetPathIntplWithRotationStatus");
    return p;
}
void path_end(S& s) {
    std::this_thread::sleep_for(50ms);
    s.until("path idle", [&](const auto&) { return path_status(s).state == AdvMotion::PathIntplWithRotationState::Idle; });
    rest(s);
}
}

static void add_paths_more(Catalog& m) {
    // --- Arc through a point: a half circle of radius 200 from (0, 0) over (200, 200) to (400, 0) ---
    const auto through = [](double x, double y, double end_x = 400, double end_y = 0) {
        return [=](S& s) {
            Motion::ThroughAndEndCircularIntplCommand c;
            c.axis[0] = 0;
            c.axis[1] = 1;
            c.throughPos[0] = x;
            c.throughPos[1] = y;
            c.endPos[0] = end_x;
            c.endPos[1] = end_y;
            c.profile = trapezoid();
            s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
            rest(s);
            s.note("end " + place(s));
        };
    };
    // The point at this angle along the arc, moved inward by an error.
    const auto taught = [=](double degrees, double error) {
        const double a = degrees * pi / 180, r = 200 - error;
        return through(200 - r * std::cos(a), r * std::sin(a));
    };
    m["arcthru-true"] = {2, taught(90, 0)};
    m["arcthru-off90"] = {2, taught(90, 2)};
    m["arcthru-off45"] = {2, taught(45, 2)};
    m["arcthru-off5"] = {2, taught(5, 2)};
    m["arcthru-swapped"] = {2, through(400, 0, 200, 200)};  // The through point and the end point exchanged
    m["arcthru-line"] = {2, through(200, 0)};

    // --- PVT: one command for two axes, or one command for each axis. The points describe a circle. ---
    const auto pvt = [](bool group, int ending) {  // 0: none, 1: Stop, 2: servo off
        return [=](S& s) {
            for (int i : {0, 1}) check(s.core.motion->CreatePVTBuffer(i, 100), "CreatePVTBuffer");
            constexpr int n = 41;
            Motion::PVTPoint p[2][n];
            for (int k = 0; k < n; ++k) {  // Smooth start and end, 1000 ms
                const double t = double(k) / (n - 1);
                const double a = 2 * pi * t * t * t * (10 - 15 * t + 6 * t * t), v = 2 * pi * 30 * t * t * (1 - t) * (1 - t);
                p[0][k].pos = 200 - 200 * std::cos(a);
                p[0][k].velocity = 200 * std::sin(a) * v;
                p[1][k].pos = 200 * std::sin(a);
                p[1][k].velocity = 200 * std::cos(a) * v;
                for (int i : {0, 1}) p[i][k].timeMilliseconds = 1000 * t;
            }
            if (group) {
                auto c = std::make_unique<Motion::PVTIntplCommand>();
                c->axisCount = 2;
                for (int i : {0, 1}) {
                    c->axis[i] = i;
                    c->pointCount[i] = n;
                    std::copy(p[i], p[i] + n, c->points[i]);
                }
                s.must("StartPVT", [&] { return s.core.motion->StartPVT(c.get()); });
            } else {
                std::unique_ptr<Motion::PVTCommand> c[2];
                for (int i : {0, 1}) {
                    c[i] = std::make_unique<Motion::PVTCommand>();
                    c[i]->axis = i;
                    c[i]->pointCount = n;
                    std::copy(p[i], p[i] + n, c[i]->points);
                }
                for (int i : {0, 1}) s.must("StartPVT(" + std::to_string(i) + ")", [&] { return s.core.motion->StartPVT(c[i].get()); });
            }
            if (ending) {
                Config::MotionParam q;
                check(s.core.config->GetMotionParam(1, &q), "GetMotionParam");
                s.note("quickStopDec of axis 1: " + num(q.quickStopDec));
                s.until_pos(300);
                if (ending == 1) s.must("Stop(0)", [&] { return s.core.motion->Stop(0); });
                else s.must("SetServoOn(0, false)", [&] { return s.core.axisControl->SetServoOn(0, false); });
            }
            rest(s);
            s.note("end " + place(s));
        };
    };
    m["pvtgroup-separate"] = {2, pvt(false, 0)};
    m["pvtgroup-group"] = {2, pvt(true, 0)};
    m["pvtgroup-stop-separate"] = {2, pvt(false, 1)};
    m["pvtgroup-stop-group"] = {2, pvt(true, 1)};
    m["pvtgroup-off-separate"] = {2, pvt(false, 2)};
    m["pvtgroup-off-group"] = {2, pvt(true, 2)};

    // --- A path with one profile for each segment: 300 at speed 1000, 300 at 300, 300 at 1000 ---
    const auto segments = [](bool constant, double end_velocity) {
        return [=](S& s) {
            auto* a = s.advanced.advMotion;
            check(a->CreatePathIntplBuffer(0, 100), "CreatePathIntplBuffer");
            s.defer([&s] { check(s.advanced.advMotion->FreePathIntplBuffer(0), "FreePathIntplBuffer"); });
            auto c = std::make_unique<AdvMotion::PathIntplCommand>();
            c->axis[0] = 0;
            c->axis[1] = 1;
            c->enableConstProfile = constant;
            c->numPoints = 3;
            const double v[] = {1000, 300, 1000};
            for (int i = 0; i < 3; ++i) {
                c->type[i] = AdvMotion::PathIntplSegmentType::Linear;
                c->target[0][i] = 300 * (i + 1);
                c->target[1][i] = 0;
                c->profile[i] = trapezoid(v[i]);
                c->profile[i].endVelocity = i < 2 ? end_velocity : 0;
            }
            s.must("StartPathIntplPos", [&] { return a->StartPathIntplPos(c.get()); });
            rest(s);
            s.note("end " + place(s));
        };
    };
    m["pathseg-end0"] = {2, segments(false, 0)};
    m["pathseg-end300"] = {2, segments(false, 300)};
    m["pathseg-end1000"] = {2, segments(false, 1000)};
    m["pathseg-const"] = {2, segments(true, 0)};

    // --- Path with a rotary table: an L from (0, 0) over (400, 0) to (400, 400) ---
    const auto table = [](bool follow, double cx, double cy) {
        return [=](S& s) {
            check(s.core.config->SetSingleTurn(2, true, 360), "SetSingleTurn");
            std::this_thread::sleep_for(20ms);
            rotation_buffer(s);
            AdvMotion::PathIntplWithRotationConfiguration f;
            f.axis[0] = 0;
            f.axis[1] = 1;
            f.rotationalAxis = 2;
            f.disableXYRotationalMotion = !follow;
            f.centerOfRotation[0] = cx;
            f.centerOfRotation[1] = cy;
            f.angleCorrectionProfile = trapezoid(360, 3600);
            check(s.advanced.advMotion->SetPathIntplWithRotationConfiguration(0, &f), "SetPathIntplWithRotationConfiguration");
            add_lines(s, {{400, 0}, {400, 400}});
            s.must("StartPathIntplWithRotation", [&] { return s.advanced.advMotion->StartPathIntplWithRotation(0); });
            path_end(s);
            s.note("end " + place(s, 3));
        };
    };
    m["rotcenter-off"] = {3, table(false, 0, 0)};
    m["rotcenter-corner"] = {3, table(true, 400, 0)};
    m["rotcenter-middle"] = {3, table(true, 200, 200)};
    m["rotcenter-start"] = {3, table(true, 0, 0)};
    m["rotcenter-far"] = {3, table(true, 200, 1000)};

    // --- Stop halfway along a path of three lines, then start the same channel again ---
    enum Way { Continue, Back, Point, Returned, Moved };
    const auto resume = [](Way way) {
        return [=](S& s) {
            auto* a = s.advanced.advMotion;
            rotation_buffer(s);
            AdvMotion::PathIntplWithRotationConfiguration f;
            f.axis[0] = 0;
            f.axis[1] = 1;
            f.disableRotationalAxis = true;  // A plain XY path
            check(a->SetPathIntplWithRotationConfiguration(0, &f), "SetPathIntplWithRotationConfiguration");
            add_lines(s, {{300, 0}, {300, 300}, {600, 300}});
            const auto show = [&](const std::string& when) {
                const auto p = path_status(s);
                s.note(when + " " + place(s) + " path position " + num(p.pos) + " of " + num(p.totalDist));
            };
            s.must("StartPathIntplWithRotation", [&] { return a->StartPathIntplWithRotation(0); });
            s.until_pos(150, 1);
            s.must("Stop", [&] { return s.core.motion->Stop(0); });
            rest(s);
            show("stopped");
            const double x = s.axis(0).posCmd;
            if (way == Returned || way == Moved) {
                s.must("StartPos(0, +50)", [&] { return s.start(0, x + 50); });
                rest(s);
            }
            if (way == Returned) {
                s.must("StartPos(0, back)", [&] { return s.start(0, x); });
                rest(s);
            }
            AdvMotion::PathIntplWithRotationStartOptions o;
            if (way == Back) o.SetTargetPoint(0);
            if (way == Point) o.SetTargetPoint(1);
            s.call("StartPathIntplWithRotation again", [&] { return a->StartPathIntplWithRotation(0, o); });
            path_end(s);
            if (way == Moved) {
                show("after the error");
                s.must("ClearPathIntplWithRotation", [&] { return a->ClearPathIntplWithRotation(0); });
                // Clear also removes the configuration, so this returns 94235.
                s.call("AddPathIntplWithRotationCommand", [&] { return try_lines(s, {{300, 300}, {600, 300}}); });
                check(a->SetPathIntplWithRotationConfiguration(0, &f), "SetPathIntplWithRotationConfiguration");
                add_lines(s, {{300, 300}, {600, 300}});
                s.must("StartPathIntplWithRotation new path", [&] { return a->StartPathIntplWithRotation(0); });
                path_end(s);
            }
            show("end");
        };
    };
    m["pathresume-continue"] = {2, resume(Continue)};
    m["pathresume-back"] = {2, resume(Back)};
    m["pathresume-point"] = {2, resume(Point)};
    m["pathresume-returned"] = {2, resume(Returned)};
    m["pathresume-moved"] = {2, resume(Moved)};
}
static Register registered(add_paths_more);
