#include "harness.hpp"

#include <SimuApi.h>

#include <cstdio>

// Everyday questions: following a changing target, waiting for several axes, arcs, homing with a Z pulse,
// timed jogs, and switching from velocity to position mode.
namespace {
using S = Session;

void apply() { std::this_thread::sleep_for(5ms); }
std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
std::string flag(const char* name, int value) { return std::string(name) + "=" + std::to_string(value); }

template <class C>
void plane(C& c) {
    c.axis[0] = 0;
    c.axis[1] = 1;
    c.profile = trapezoid();
}
template <class C>
void arc(S& s, C& c) {
    s.call("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
    std::this_thread::sleep_for(50ms);
    s.until_idle();
    s.settle();
    const auto x = s.status();
    s.note("end (" + num(x.axesStatus[0].posCmd) + ", " + num(x.axesStatus[1].posCmd) + ")");
}
}

static void add_setup_follow(Catalog& m) {
    // --- Change the target of a move that is already recorded in the API buffer ---
    // The buffer waits for axis 0 to finish and then moves axis 1 to 500.
    const auto recorded = [](bool dynamic, double change_at) {  // change_at: position of axis 0, or of axis 1 when negative
        return [=](S& s) {
            check(s.buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
            check(s.buffer.StartRecordBufferChannel(channel), "Record");
            check(s.start(0, 500), "StartPos(0)");
            check(s.buffer.Wait(0), "Wait");
            if (dynamic) {
                Motion::DynamicPosCommand c;
                c.channel = 0;
                c.posCommand = Motion::PosCommand(1, 500, trapezoid());
                check(s.core.motion->StartDynamicPos(&c), "StartDynamicPos");
            } else {
                check(s.start(1, 500), "StartPos(1)");
            }
            check(s.buffer.EndRecordBufferChannel(), "End record");
            s.must("Execute", [&] { return s.buffer.Execute(channel); });
            if (change_at) {
                if (change_at > 0) s.until_pos(change_at);
                else s.until_pos(-change_at, 1);
                s.call("SetDynamicPos(0, 800)", [&] { return s.core.motion->SetDynamicPos(0, 800); });
            }
            s.until_pos(499.999, 1);
            std::this_thread::sleep_for(20ms);
            s.until_idle(1);
            s.note("end of axis 1: " + num(s.axis(1).posCmd));
        };
    };
    m["dynbuf-startpos"] = {2, recorded(false, 250)};
    m["dynbuf-none"] = {2, recorded(true, 0)};
    m["dynbuf-before"] = {2, recorded(true, 250)};
    m["dynbuf-after"] = {2, recorded(true, -100)};

    // --- Wait for two axes while one of them is ended partway ---
    const auto wait2 = [](int ending, int victim, bool reversed = false) {  // 0: none, 1: Stop, 2: servo off, 3: amplifier alarm
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([&s, simu, victim] {
                simu->SetAlarm(victim, 0);
                apply();
                simu->ClearAlarm(victim);
                apply();
                s.core.axisControl->ClearAmpAlarm(victim);
                std::this_thread::sleep_for(20ms);
            });
            const double to[] = {500, 1000};
            for (int i : {0, 1}) check(s.start(i, to[i]), "StartPos");
            int error = 0;
            std::thread other([&] {
                if (!ending) return;
                CoreMotionStatus x;
                do {
                    if ((error = s.core.GetStatus(&x))) return;
                    std::this_thread::yield();
                } while (x.axesStatus[victim].posCmd < 200);
                if (ending == 1) error = s.core.motion->Stop(victim);
                if (ending == 2) error = s.core.axisControl->SetServoOn(victim, false);
                if (ending == 3) error = simu->SetAlarm(victim, 1);
            });
            const int both[] = {reversed ? 1 : 0, reversed ? 0 : 1};
            AxisSelection axes(2, both);
            s.call("Wait(both)", [&] { return s.core.motion->Wait(&axes); });
            const auto x = s.status();
            other.join();
            check(error, "ending");
            s.note("Wait returned: " + num(x.axesStatus[0].posCmd) + ", " + num(x.axesStatus[1].posCmd) + ", opState " +
                   std::to_string(int(x.axesStatus[0].opState)) + ", " + std::to_string(int(x.axesStatus[1].opState)));
            s.settle();
            s.note("end " + num(s.axis(0).posCmd) + ", " + num(s.axis(1).posCmd));
        };
    };
    m["wait2-done"] = {2, wait2(0, 0)};
    m["wait2-stop"] = {2, wait2(1, 0)};
    m["wait2-servooff"] = {2, wait2(2, 0)};
    m["wait2-alarm"] = {2, wait2(3, 0)};
    m["wait2-servooff-axis1"] = {2, wait2(2, 1)};
    m["wait2-servooff-axis1-first"] = {2, wait2(2, 1, true)};

    // --- A line followed by a tangent arc ---
    const auto line_arc = [](int way, double velocity) {  // 0: Wait, 1: API buffer, 2: path interpolation
        return [=](S& s) {
            Motion::LinearIntplCommand l;
            l.axisCount = 2;
            l.axis[0] = 0;
            l.axis[1] = 1;
            l.target[0] = 300;
            l.target[1] = 0;
            l.profile = trapezoid(velocity);
            for (int i : {0, 1}) { l.maxVelocity[i] = 10000; l.maxAcc[i] = l.maxDec[i] = 1000000; }
            Motion::CenterAndLengthCircularIntplCommand c;
            plane(c);
            c.profile = trapezoid(velocity);
            c.centerPos[0] = 300;
            c.centerPos[1] = 100;
            c.arcLengthDegree = 180;
            c.clockwise = false;
            if (way == 0) {
                s.must("StartLinearIntplPos", [&] { return s.core.motion->StartLinearIntplPos(&l); });
                const int both[] = {0, 1};
                AxisSelection axes(2, both);
                check(s.core.motion->Wait(&axes), "Wait");
                s.must("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
            } else if (way == 1) {
                check(s.buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
                check(s.buffer.StartRecordBufferChannel(channel), "Record");
                check(s.core.motion->StartLinearIntplPos(&l), "line");
                const int both[] = {0, 1};
                AxisSelection axes(2, both);
                check(s.buffer.Wait(&axes), "Wait");
                check(s.core.motion->StartCircularIntplPos(&c), "arc");
                check(s.buffer.EndRecordBufferChannel(), "End record");
                s.must("Execute", [&] { return s.buffer.Execute(channel); });
            } else {
                auto* a = s.advanced.advMotion;
                check(a->CreatePathIntplBuffer(0, 100), "CreatePathIntplBuffer");
                s.defer([&s] { check(s.advanced.advMotion->FreePathIntplBuffer(0), "FreePathIntplBuffer"); });
                auto p = std::make_unique<AdvMotion::PathIntplCommand>();
                p->axis[0] = 0;
                p->axis[1] = 1;
                p->enableConstProfile = true;
                p->profile[0] = trapezoid(velocity);
                p->numPoints = 2;
                p->type[0] = AdvMotion::PathIntplSegmentType::Linear;
                p->target[0][0] = 300;
                p->target[1][0] = 0;
                p->type[1] = AdvMotion::PathIntplSegmentType::Circular;
                p->target[0][1] = 300;
                p->target[1][1] = 200;
                p->centerPos[0][1] = 300;
                p->centerPos[1][1] = 100;
                p->direction[1] = 1;
                s.must("StartPathIntplPos", [&] { return a->StartPathIntplPos(p.get()); });
            }
            std::this_thread::sleep_for(50ms);
            s.until("the end of the arc", [](const auto& x) { return x.axesStatus[1].posCmd > 199.999; });
            s.until_idle();
        };
    };
    m["linearc-wait"] = {2, line_arc(0, 1000)};
    m["linearc-buffer"] = {2, line_arc(1, 1000)};
    m["linearc-path"] = {2, line_arc(2, 1000)};
    m["linearc-path-v500"] = {2, line_arc(2, 500)};

    // --- Homing with the Z pulse: the switch turns on at a slightly different place each time ---
    const auto home_z = [](bool z, double at) {  // Z pulses every 50 from 30: 30, 80, ... 230, 280
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] {
                simu->SetHomeSwitch(0, 0);
                apply();
                simu->ClearHomeSwitch(0);
                simu->ClearZPulse0Detected(0);
                apply();
            });
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = z ? Config::HomeType::HSZPulse : Config::HomeType::HS;
            p.homeDirection = Config::HomeDirection::Positive;
            p.homingVelocityFast = 200;
            p.homingVelocitySlow = 20;
            p.homeShiftVelocity = 100;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 10000;
            p.homeShiftAcc = p.homeShiftDec = 10000;
            p.homeShiftDistance = 0;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            const int origin = s.axis(0).encoderFeedback;
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            bool on = false, began = false, pulsed = false;
            int state = -1, last = 0;
            s.until("home done or home error", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                if (int(a.homeState) != state) {
                    state = int(a.homeState);
                    s.events.emplace(x.cycleCounter[0], "homeState " + std::to_string(state) + " at " + std::to_string(a.encoderFeedback - origin));
                }
                began = began || !a.homeDone;
                if (began && (a.homeDone || a.homeError != HomeError::NoError)) return true;
                const int e = a.encoderFeedback - origin;
                if (!on && e >= at) {
                    on = true;
                    check(simu->SetHomeSwitch(0, 1), "SetHomeSwitch");
                    s.events.emplace(x.cycleCounter[0], "home switch on at " + std::to_string(e));
                }
                // The drive latches a Z pulse only while the homing asks for it.
                const bool searching = a.homeState == HomeState::ZPulseSearch || a.homeState == HomeState::HSAndZPulseSearch;
                if (z && on && searching && !pulsed) {
                    const int next = last - (last - 30 + 5000) % 50 + 50;
                    if (last && last < next && e >= next) {
                        pulsed = true;
                        check(simu->SetZPulse0Detected(0, origin + next), "SetZPulse0Detected");
                        s.events.emplace(x.cycleCounter[0], "Z pulse latched at " + std::to_string(next));
                    }
                }
                last = e;
                return false;
            });
            std::this_thread::sleep_for(20ms);
            s.settle();
            const auto a = s.axis(0);
            s.note(flag("homeDone", a.homeDone) + " " + flag("homeError", int(a.homeError)) + " encoder " + std::to_string(a.encoderCommand - origin) +
                   " position " + num(a.posCmd) + " origin " + num(a.encoderCommand - origin - a.posCmd));
        };
    };
    m["homez-hs-200"] = {1, home_z(false, 200)};
    m["homez-hs-206"] = {1, home_z(false, 206)};
    m["homez-z-200"] = {1, home_z(true, 200)};
    m["homez-z-206"] = {1, home_z(true, 206)};
    m["homez-z-228"] = {1, home_z(true, 228)};
    m["homez-z-232"] = {1, home_z(true, 232)};

    // --- Coordinates of the home position: shift distance and home position value ---
    const auto home_shift = [](double shift, double position) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] { simu->SetHomeSwitch(0, 0); apply(); simu->ClearHomeSwitch(0); apply(); });
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = Config::HomeType::HS;
            p.homeDirection = Config::HomeDirection::Positive;
            p.homingVelocityFast = p.homingVelocitySlow = p.homeShiftVelocity = 200;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 10000;
            p.homeShiftAcc = p.homeShiftDec = 10000;
            p.homeShiftDistance = shift;
            p.homePosition = position;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            const int origin = s.axis(0).encoderCommand;
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            bool on = false, began = false;
            s.until("home done", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                began = began || !a.homeDone;
                if (began && a.homeDone) return true;
                if (!on && a.encoderCommand - origin >= 200) {
                    on = true;
                    check(simu->SetHomeSwitch(0, 1), "SetHomeSwitch");
                    s.events.emplace(x.cycleCounter[0], "home switch on at " + std::to_string(a.encoderCommand - origin));
                }
                return false;
            });
            std::this_thread::sleep_for(20ms);
            s.settle();
            const auto say = [&](const std::string& when) {
                const auto a = s.axis(0);
                s.note(when + ": position " + num(a.posCmd) + " encoder " + std::to_string(a.encoderCommand - origin));
            };
            say("home done");
            s.must("StartPos(100)", [&] { return s.start(0, 100, trapezoid(500)); });
            std::this_thread::sleep_for(20ms);
            s.until_idle();
            s.settle();
            say("after StartPos(100)");
        };
    };
    m["homeshift-none"] = {1, home_shift(0, 0)};
    m["homeshift-shift50"] = {1, home_shift(50, 0)};
    m["homeshift-position50"] = {1, home_shift(0, 50)};
    m["homeshift-both"] = {1, home_shift(50, 50)};

    // --- Servo off after homing ---
    const auto keep = [](bool clear) {
        return [=](S& s) {
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            s.note("default " + flag("clearHomeDoneOnServoOff", p.clearHomeDoneOnServoOff) + " " + flag("clearHomeDoneOnCommStop", p.clearHomeDoneOnCommStop));
            p.homeType = Config::HomeType::CurrentPos;
            p.clearHomeDoneOnServoOff = clear;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            Config::LimitParam l;
            check(s.core.config->GetLimitParam(0, &l), "GetLimitParam");
            l.softLimitType = Config::LimitSwitchType::Dec;
            l.softLimitPositivePos = 400;
            l.softLimitNegativePos = -400;
            l.lsDec = accel;
            check(s.core.config->SetLimitParam(0, &l), "SetLimitParam");
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            std::this_thread::sleep_for(50ms);
            const auto say = [&](const std::string& when) {
                const auto a = s.axis(0);
                s.note(when + ": " + flag("homeDone", a.homeDone) + " position " + num(a.posCmd));
            };
            say("homed");
            s.start(0, 300);
            std::this_thread::sleep_for(20ms);
            s.until_idle();
            say("moved");
            s.must("SetServoOn(false)", [&] { return s.core.axisControl->SetServoOn(0, false, timeout_ms); });
            std::this_thread::sleep_for(50ms);
            say("servo off");
            s.must("SetServoOn(true)", [&] { return s.core.axisControl->SetServoOn(0, true, timeout_ms); });
            std::this_thread::sleep_for(50ms);
            say("servo on");
            s.call("StartPos(500)", [&] { return s.start(0, 500); });
            std::this_thread::sleep_for(20ms);
            s.settle();
            say("end");
        };
    };
    m["homekeep-keep"] = {1, keep(false)};
    m["homekeep-clear"] = {1, keep(true)};

    // --- From velocity mode to a position ---
    const auto to_position = [](int way, double target) {  // 0: StartVelToPos, 1: stop, change the mode, StartPos
        return [=](S& s) {
            s.must("SetAxisCommandMode(Velocity)", [&] { return s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Velocity); });
            std::this_thread::sleep_for(20ms);
            Velocity::VelCommand v(0, trapezoid());
            s.must("StartVel(1000)", [&] { return s.core.velocity->StartVel(&v); });
            s.until("feedback 300", [](const auto& x) { return x.axesStatus[0].actualPos >= 300; });
            if (way == 0) {
                Motion::PosCommand c(0, target, trapezoid());
                c.SetTrigger(Trigger(0, TriggerType::CompletedTime, 0));  // Required, even to switch at once.
                s.call("StartVelToPos(" + num(target) + ")", [&] { return s.core.motion->StartVelToPos(&c); });
            } else {
                s.must("Velocity::Stop", [&] { return s.core.velocity->Stop(0); });
                std::this_thread::sleep_for(10ms);
                s.until_idle();
                s.must("SetAxisCommandMode(Position)", [&] { return s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Position); });
                std::this_thread::sleep_for(20ms);
                s.must("StartPos", [&] { return s.start(0, target); });
            }
            std::this_thread::sleep_for(30ms);
            s.until_idle();
            s.settle();
            const auto a = s.axis(0);
            s.note("end " + num(a.posCmd) + " feedback " + num(a.actualPos) + " " + flag("mode", int(a.axisCommandMode)));
        };
    };
    m["veltopos-direct"] = {1, to_position(0, 800)};
    m["veltopos-stop"] = {1, to_position(1, 800)};
    m["veltopos-near"] = {1, to_position(0, 330)};

    // --- Arc by radius and end point ---
    const auto radius = [](double r, bool clockwise) {
        return [=](S& s) {
            Motion::RadiusAndEndCircularIntplCommand c;
            plane(c);
            c.radius = r;
            c.clockwise = clockwise;
            c.endPos[0] = 300;
            c.endPos[1] = 0;
            arc(s, c);
        };
    };
    m["arcradius-cw"] = {2, radius(200, true)};
    m["arcradius-ccw"] = {2, radius(200, false)};
    m["arcradius-cw-minus"] = {2, radius(-200, true)};
    m["arcradius-ccw-minus"] = {2, radius(-200, false)};

    // --- A full circle: the end is the start ---
    m["fullcircle-center-end"] = {2, [](S& s) {
        Motion::CenterAndEndCircularIntplCommand c;
        plane(c);
        c.centerPos[0] = 200;
        c.centerPos[1] = c.endPos[0] = c.endPos[1] = 0;
        c.clockwise = true;
        arc(s, c);
    }};
    m["fullcircle-center-near"] = {2, [](S& s) {
        Motion::CenterAndEndCircularIntplCommand c;
        plane(c);
        c.centerPos[0] = 200;
        c.centerPos[1] = c.endPos[0] = 0;
        c.endPos[1] = -0.01;
        c.clockwise = true;
        arc(s, c);
    }};
    m["fullcircle-center-over"] = {2, [](S& s) {
        Motion::CenterAndEndCircularIntplCommand c;
        plane(c);
        c.centerPos[0] = 200;
        c.centerPos[1] = c.endPos[0] = 0;
        c.endPos[1] = 0.01;
        c.clockwise = true;
        arc(s, c);
    }};
    m["fullcircle-length"] = {2, [](S& s) {
        Motion::CenterAndLengthCircularIntplCommand c;
        plane(c);
        c.centerPos[0] = 200;
        c.centerPos[1] = 0;
        c.arcLengthDegree = 360;
        c.clockwise = true;
        arc(s, c);
    }};
    m["fullcircle-through"] = {2, [](S& s) {
        Motion::ThroughAndEndCircularIntplCommand c;
        plane(c);
        c.throughPos[0] = 400;
        c.throughPos[1] = c.endPos[0] = c.endPos[1] = 0;
        arc(s, c);
    }};

    // --- Jog for a given time ---
    const auto jog_time = [](int way, double run_ms, double acc_ms) {  // 0: SetRunTime, 1: Stop after the same number of cycles, 2: SetRunTime with acceleration values
        return [=](S& s) {
            Motion::JogCommand c(0, way == 2 ? trapezoid() : Profile::SetupTimeAccTrapezoidal(speed, acc_ms, acc_ms));
            if (way != 1) c.SetRunTime(run_ms);
            s.call("StartJog", [&] { return s.core.motion->StartJog(&c); });
            if (way == 1) {
                // Count engine cycles: the clock of a virtual machine can differ from them.
                const auto from = s.status().cycleCounter[0];
                s.until("the run time", [&](const auto& x) { return (x.cycleCounter[0] - from) * s.cycle_ms >= run_ms; });
                s.must("Stop", [&] { return s.core.motion->Stop(0); });
            }
            std::this_thread::sleep_for(20ms);
            s.until_idle();
            s.note("end " + num(s.axis(0).posCmd));
        };
    };
    m["jogtime-300"] = {1, jog_time(0, 300, 100)};
    m["jogtime-300-acc200"] = {1, jog_time(0, 300, 200)};
    m["jogtime-50"] = {1, jog_time(0, 50, 100)};
    m["jogtime-stop"] = {1, jog_time(1, 300, 100)};
    m["jogtime-trapezoid"] = {1, jog_time(2, 300, 100)};
}
static Register registered(add_setup_follow);
