#include "harness.hpp"

#include <CompensationApi.h>
#include <SimuApi.h>

#include <cstdio>

// More homing and compensation: homing on a limit switch, two-stage homing, two axes homed together,
// compensation across a homing, and a 2D pitch error grid.
namespace {
using S = Session;
using HomeType = Config::HomeType;
using LimitSwitchType = Config::LimitSwitchType;

void apply() { std::this_thread::sleep_for(5ms); }
std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
std::string flag(const char* name, int value) { return std::string(name) + "=" + std::to_string(value); }

// Positions of the simulated switches, as distances from the place where the experiment starts.
struct Machine {
    double home_on = 1e9, home_off = 1e9;  // The home switch is on between these two.
    double limit = 1e9;                    // The positive limit switch is on from here.
    double near_limit = 1e9;               // Input bit 0.0 is on from here.
    int delay = 0;                         // Cycles by which the home switch reaches the controller late.
};

std::shared_ptr<simuApi::Simu> simulator(S& s) {
    auto simu = std::make_shared<simuApi::Simu>(&s.api);
    s.defer([simu] {
        for (int i : {0, 1}) {
            simu->SetHomeSwitch(i, 0);
            simu->SetLimitSwitchPositive(i, 0);
        }
        simu->SetInByte(0, 0);
        apply();
        for (int i : {0, 1}) {
            simu->ClearHomeSwitch(i);
            simu->ClearLimitSwitchPositive(i);
        }
        simu->ClearInByte(0);
        apply();
    });
    return simu;
}

Config::HomeParam home_param(S& s, HomeType::T type, double fast, double slow, int axis = 0) {
    Config::HomeParam p;
    check(s.core.config->GetHomeParam(axis, &p), "GetHomeParam");
    p.homeType = type;
    p.homeDirection = Config::HomeDirection::Positive;
    p.homingVelocityFast = fast;
    p.homingVelocitySlow = slow;
    p.homeShiftVelocity = 100;
    p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 10000;
    p.homeShiftAcc = p.homeShiftDec = 10000;
    p.homingReverseDistance = 20;
    p.homeShiftDistance = 0;
    return p;
}

// Drives the switches of one axis from its position. The application plays the part of the sensors.
class Sensors {
public:
    Sensors(S& s, std::shared_ptr<simuApi::Simu> simu, int axis, Machine machine)
        : s_(s), simu_(simu), axis_(axis), m_(machine), origin(s.axis(axis).encoderFeedback) {}
    void update(const CoreMotionStatus& x) {
        const auto& a = x.axesStatus[axis_];
        const int e = a.encoderFeedback - origin;
        const long long cycle = x.cycleCounter[0];
        if (int(a.homeState) != state_) {
            state_ = int(a.homeState);
            log(x, "homeState " + std::to_string(state_) + " at " + std::to_string(e));
        }
        const bool home = e >= m_.home_on && e < m_.home_off;
        if (home != seen_) {
            seen_ = home;
            due_ = cycle + m_.delay;
        }
        if (seen_ != home_ && cycle >= due_) {
            home_ = seen_;
            check(simu_->SetHomeSwitch(axis_, home_), "SetHomeSwitch");
            log(x, "home switch " + std::to_string(home_) + " at " + std::to_string(e));
        }
        if ((e >= m_.limit) != limit_) {
            limit_ = !limit_;
            check(simu_->SetLimitSwitchPositive(axis_, limit_), "SetLimitSwitchPositive");
            log(x, "limit switch " + std::to_string(limit_) + " at " + std::to_string(e));
        }
        if ((e >= m_.near_limit) != near_) {
            near_ = !near_;
            check(simu_->SetInBit(0, 0, near_), "SetInBit");
            log(x, "near limit " + std::to_string(near_) + " at " + std::to_string(e));
        }
    }
    int distance() const { return s_.axis(axis_).encoderCommand - origin; }

private:
    void log(const CoreMotionStatus& x, const std::string& text) {
        const auto line = (axis_ ? "axis " + std::to_string(axis_) + " " : "") + text;
        std::cout << "  " << line << '\n';
        s_.events.emplace(x.cycleCounter[0], line);
    }
    S& s_;
    std::shared_ptr<simuApi::Simu> simu_;
    int axis_;
    Machine m_;
    int state_ = -1;
    bool home_ = false, seen_ = false, limit_ = false, near_ = false;
    long long due_ = 0;

public:
    const int origin;
};

// Runs the switches until ready() or for the given number of cycles.
void run_machine(S& s, const std::vector<Sensors*>& sensors, const std::function<bool(const CoreMotionStatus&)>& ready, long long cycles = 5000) {
    const auto begin = s.status().cycleCounter[0];
    while (true) {
        const auto x = s.status();
        for (auto* i : sensors) i->update(x);
        if (ready(x)) return;
        if (x.cycleCounter[0] - begin > cycles) break;
        std::this_thread::yield();
    }
    s.note("not finished after " + std::to_string(cycles) + " cycles");
}
// HomeDone stays true for a moment after the call, so an axis counts only after it was seen homing.
std::function<bool(const CoreMotionStatus&)> homed(std::vector<int> axes) {
    auto began = std::make_shared<std::map<int, bool>>();
    return [=](const CoreMotionStatus& x) {
        bool all = true;
        for (int i : axes) {
            const auto& a = x.axesStatus[i];
            if (a.opState == OperationState::Home) (*began)[i] = true;
            all = all && (*began)[i] && a.opState != OperationState::Home;
        }
        return all;
    };
}
void idle(S& s, const std::vector<Sensors*>& sensors, int axis = 0) {
    apply();
    run_machine(s, sensors, [=](const auto& x) { return x.axesStatus[axis].opState == OperationState::Idle; });
}
void result(S& s, const Sensors& sensors, const std::string& when, int axis = 0) {
    const auto a = s.axis(axis);
    s.note(when + ": " + flag("homeDone", a.homeDone) + " " + flag("homeError", int(a.homeError)) + " position " + num(a.posCmd) + " place " +
           std::to_string(sensors.distance()));
}
}

static void add_homing_more(Catalog& m) {
    // --- Homing on a limit switch at 300 ---
    struct LimitCase {
        HomeType::T type = HomeType::LS;
        LimitSwitchType::T ls = LimitSwitchType::Dec, near_ls = LimitSwitchType::None;
        double shift = 0, start = 0;
    };
    const auto on_limit = [](LimitCase c) {
        return [=](S& s) {
            auto simu = simulator(s);
            Config::LimitParam l;
            check(s.core.config->GetLimitParam(0, &l), "GetLimitParam");
            l.lsType = c.ls;
            l.nearLSType = c.near_ls;
            l.nearPositiveLSByte = l.nearPositiveLSBit = 0;
            l.nearNegativeLSByte = 0;
            l.nearNegativeLSBit = 1;
            l.lsDec = l.lsSlowDec = accel;
            check(s.core.config->SetLimitParam(0, &l), "SetLimitParam");
            auto p = home_param(s, c.type, 200, 20);
            p.homeShiftDistance = c.shift;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            Machine machine;
            (c.type == HomeType::NearLS ? machine.near_limit : machine.limit) = 300;
            Sensors sensors(s, simu, 0, machine);
            if (c.start) {
                s.start(0, c.start, trapezoid(500));
                idle(s, {&sensors});
                result(s, sensors, "start");
            }
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            run_machine(s, {&sensors}, homed({0}), 2500);
            if (s.axis(0).opState == OperationState::Home) s.call("Stop", [&] { return s.core.motion->Stop(0); });
            idle(s, {&sensors});
            s.settle();
            result(s, sensors, "homed");
            s.call("StartPos(20)", [&] { return s.start(0, 20, trapezoid(500)); });
            idle(s, {&sensors});
            s.settle();
            result(s, sensors, "after StartPos(20)");
            s.call("StartPos(-100)", [&] { return s.start(0, -100, trapezoid(500)); });
            idle(s, {&sensors});
            s.settle();
            result(s, sensors, "after StartPos(-100)");
        };
    };
    LimitCase c;
    m["lshome-basic"] = {1, on_limit(c)};
    c.ls = LimitSwitchType::None;
    m["lshome-none"] = {1, on_limit(c)};
    c = {};
    c.shift = -50;
    m["lshome-shift"] = {1, on_limit(c)};
    c = {};
    c.start = 330;
    m["lshome-from-on"] = {1, on_limit(c)};
    c = {};
    c.type = HomeType::NearLS;
    m["lshome-near-none"] = {1, on_limit(c)};
    c.near_ls = LimitSwitchType::Dec;
    m["lshome-near-dec"] = {1, on_limit(c)};

    // --- Search speed and the home position, with a home switch at 400 that reports 10 cycles late ---
    const auto two_stage = [](HomeType::T type, double fast, double slow) {
        return [=](S& s) {
            auto simu = simulator(s);
            auto p = home_param(s, type, fast, slow);
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            Machine machine;
            machine.home_on = 400;
            machine.delay = 10;
            Sensors sensors(s, simu, 0, machine);
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            run_machine(s, {&sensors}, homed({0}), 6000);
            idle(s, {&sensors});
            s.settle();
            result(s, sensors, "homed");
        };
    };
    m["hshs-hs-1000"] = {1, two_stage(HomeType::HS, 1000, 50)};
    m["hshs-hs-100"] = {1, two_stage(HomeType::HS, 100, 50)};
    m["hshs-hshs-50"] = {1, two_stage(HomeType::HSHS, 1000, 50)};
    m["hshs-hshs-200"] = {1, two_stage(HomeType::HSHS, 1000, 200)};

    // --- Two axes homed with one call. The home switch of axis 1 is broken, so it turns back at its limit switch ---
    const auto two_axes = [](double broken_limit) {  // Negative: the home switch of axis 1 works
        return [=](S& s) {
            auto simu = simulator(s);
            for (int i : {0, 1}) {
                Config::LimitParam l;
                check(s.core.config->GetLimitParam(i, &l), "GetLimitParam");
                l.lsType = LimitSwitchType::Dec;
                l.lsDec = accel;
                check(s.core.config->SetLimitParam(i, &l), "SetLimitParam");
                auto p = home_param(s, HomeType::HS, 200, 50, i);
                p.maxLSReverseDistance = 50;
                check(s.core.config->SetHomeParam(i, &p), "SetHomeParam");
            }
            Machine good, other;
            good.home_on = other.home_on = 200;
            if (broken_limit > 0) {
                other.home_on = 1e9;
                other.limit = broken_limit;
            }
            Sensors first(s, simu, 0, good), second(s, simu, 1, other);
            const int both[] = {0, 1};
            AxisSelection axes(2, both);
            s.must("StartHome(0,1)", [&] { return s.core.home->StartHome(&axes); });
            run_machine(s, {&first, &second}, homed({0, 1}));
            apply();
            s.settle();
            result(s, first, "axis 0");
            result(s, second, "axis 1", 1);
            s.note(flag("Wait", s.core.motion->Wait(&axes)));
            Motion::LinearIntplCommand line;
            line.axisCount = 2;
            line.axis[0] = 0;
            line.axis[1] = 1;
            line.target[0] = line.target[1] = -100;
            line.profile = trapezoid(500);
            s.call("StartLinearIntplPos(-100,-100)", [&] { return s.core.motion->StartLinearIntplPos(&line); });
            idle(s, {&first, &second});
            idle(s, {&first, &second}, 1);
            s.settle();
            result(s, first, "after the move, axis 0");
            result(s, second, "after the move, axis 1", 1);
        };
    };
    m["twohome-both"] = {2, two_axes(-1)};
    m["twohome-late"] = {2, two_axes(300)};
    m["twohome-early"] = {2, two_axes(100)};

    // --- Compensation across a homing: pitch error of 5 at 500, or backlash of 5 ---
    enum Kind { Pitch, Backlash };
    const auto kept = [](Kind kind, bool again) {
        return [=](S& s) {
            auto compensation = std::make_shared<Compensation>(&s.api);
            s.defer([compensation, kind] {
                if (kind == Pitch) compensation->DisablePitchErrorCompensation(0);
                else compensation->DisableBacklashCompensation(0);
                apply();
            });
            const int origin = s.axis(0).encoderCommand;
            const auto say = [&](const std::string& when) {
                const auto a = s.axis(0);
                s.note(when + ": position " + num(a.posCmd) + " encoder " + std::to_string(a.encoderCommand - origin) + " " + flag("homeDone", a.homeDone));
            };
            if (kind == Pitch) {
                auto data = std::make_unique<PitchErrorCompensationData>();
                data->enable = 1;
                data->pitchInterval = 100;
                data->pitchCount = 11;
                for (int i = 0; i < data->pitchCount; ++i) data->pitchCompensationValue[i] = i;  // 0 at 0, 5 at 500
                data->options.catchUpVelocity = 100;
                data->options.catchUpAcc = 1000;
                s.must("SetPitchErrorCompensation", [&] { return compensation->SetPitchErrorCompensation(0, data.get()); });
            } else {
                BacklashCompensationData data;
                data.enable = 1;
                data.offsetDirection = 1;
                data.backlashLow = data.backlashHigh = 5;
                data.distanceLow = data.distanceHigh = 0;
                s.must("SetBacklashCompensation", [&] { return compensation->SetBacklashCompensation(0, &data); });
            }
            const auto move = [&](double to) {
                s.must("StartPos(" + num(to) + ")", [&] { return s.start(0, to); });
                apply();
                s.until_idle();
                s.settle();
                say("at " + num(to));
            };
            apply();
            say("start");
            move(500);
            move(0);
            auto p = home_param(s, HomeType::CurrentPos, 200, 50);
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            std::this_thread::sleep_for(50ms);
            s.until_idle();
            s.settle();
            say("homed");
            if (again) {
                s.must("EnablePitchErrorCompensation", [&] { return compensation->EnablePitchErrorCompensation(0); });
                std::this_thread::sleep_for(150ms);
                say("enabled again");
            }
            move(500);
            if (kind == Pitch) {
                PitchErrorCompensationData now;
                check(compensation->GetPitchErrorCompensation(0, &now), "GetPitchErrorCompensation");
                double at = -1;
                const int code = compensation->GetPitchErrorCompensationAtPosition(0, 500, &at);
                s.note(flag("enable", now.enable) + " AtPosition(500)=" + num(at) + " " + flag("code", code));
            } else {
                BacklashCompensationData now;
                check(compensation->GetBacklashCompensation(0, &now), "GetBacklashCompensation");
                s.note(flag("enable", now.enable));
            }
            move(0);
        };
    };
    m["comphome-pitch"] = {1, kept(Pitch, false)};
    m["comphome-pitch-again"] = {1, kept(Pitch, true)};
    m["comphome-backlash"] = {1, kept(Backlash, false)};

    // --- 2D pitch error compensation: 2 x 2 points at (0 or 100, 0 or 100) with 0, 0, 0, 40, applied to axis 2 ---
    const auto grid = [](double dropoff, bool home) {
        return [=](S& s) {
            auto compensation = std::make_shared<Compensation>(&s.api);
            auto data = std::make_unique<TwoDPitchErrorCompensationData>();
            data->enable = 1;
            data->axis = 2;
            for (int i : {0, 1}) {
                data->referenceAxis[i] = i;
                data->pitchOriginPosition[i] = 0;
                data->pitchOriginIndex[i] = 0;
                data->pitchInterval[i] = 100;
                data->pitchCount[i] = 2;
                data->edgeDropoffDistance[i] = dropoff;
            }
            data->pitchCompensationValue[0][0] = 0;
            data->pitchCompensationValue[0][1] = 0;
            data->pitchCompensationValue[1][0] = 0;
            data->pitchCompensationValue[1][1] = 40;
            s.defer([compensation] {
                compensation->Disable2DPitchErrorCompensation(0);
                apply();
            });
            s.must("Set2DPitchErrorCompensation", [&] { return compensation->Set2DPitchErrorCompensation(0, data.get()); });
            apply();
            const int origin = s.axis(2).encoderCommand;
            const auto say = [&](const std::string& when, double x, double y) {
                double at = -1;
                check(compensation->Get2DPitchErrorCompensationAtPosition(0, x, y, &at), "Get2DPitchErrorCompensationAtPosition");
                TwoDPitchErrorCompensationData now;
                check(compensation->Get2DPitchErrorCompensation(0, &now), "Get2DPitchErrorCompensation");
                const auto a = s.axis(2);
                s.note(when + ": value " + num(at) + ", axis 2 position " + num(a.posCmd) + " encoder " + std::to_string(a.encoderCommand - origin) + " " + flag("enable", now.enable));
            };
            const auto move = [&](double x, double y) {
                Motion::LinearIntplCommand line;
                line.axisCount = 2;
                line.axis[0] = 0;
                line.axis[1] = 1;
                line.profile = trapezoid(500);
                line.target[0] = x;
                line.target[1] = y;
                const auto to = "(" + num(x) + ", " + num(y) + ")";
                s.must("StartLinearIntplPos" + to, [&] { return s.core.motion->StartLinearIntplPos(&line); });
                apply();
                s.until_idle();
                s.settle();
                say("at " + to, x, y);
            };
            if (home) {
                move(100, 100);
                auto p = home_param(s, HomeType::CurrentPos, 200, 50);
                p.homePosition = 100;
                check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
                s.must("StartHome(0)", [&] { return s.core.home->StartHome(0); });
                std::this_thread::sleep_for(50ms);
                s.until_idle();
                s.settle();
                say("homed", 100, 100);
                move(0, 0);
                move(100, 100);
            } else {
                move(50, 50);
                move(100, 100);
                move(150, 100);
                move(150, 150);
                move(300, 300);
            }
        };
    };
    m["grid2d-drop0"] = {3, grid(0, false)};
    m["grid2d-drop100"] = {3, grid(100, false)};
    m["comphome-grid"] = {3, grid(0, true)};
}
static Register registered(add_homing_more);
