#include "harness.hpp"

namespace {
using S = Session;

// Wait until the axis has begun its move, then return the first moving status.
void moving(S& s) { s.until("motion", [](const auto& x) { return std::abs(x.axesStatus[0].velocityCmd) > 1; }); }
void cruise(S& s, double v = speed) { s.until("cruise", [=](const auto& x) { return x.axesStatus[0].velocityCmd >= v - 0.5; }); }

Motion::PosCommand profile_only(double v, double a, double d) {
    Motion::PosCommand c;
    c.axis = 0;
    c.profile.velocity = v;
    c.profile.acc = a;
    c.profile.dec = d;
    return c;
}
}

static void add_single_axis(Catalog& m) {
    // --- Overrides ---
    const auto slow_down = [](double a, double d) {
        return [=](S& s) {
            s.start(0, 1000, trapezoid(1000, a, d));
            s.until_pos(400);
            s.must("OverrideVel(400)", [&] { return s.override_vel(400); });
        };
    };
    m["vdown-acc20k-dec5k"] = {1, slow_down(20000, 5000)};
    m["vdown-acc5k-dec20k"] = {1, slow_down(5000, 20000)};

    m["acc-during-ramp"] = {1, [](S& s) {
        s.start(0, 1500, trapezoid(1000, 2000, 10000));
        s.until("half speed", [](const auto& x) { return x.axesStatus[0].velocityCmd >= 500; });
        s.must("OverrideAcc(10000)", [&] { auto c = profile_only(0, 10000, 0); return s.core.motion->OverrideAcc(&c); });
    }};
    m["acc-during-cruise"] = {1, [](S& s) {
        s.start(0, 1500, trapezoid(1000, 2000, 10000));
        cruise(s);
        s.must("OverrideAcc(10000)", [&] { auto c = profile_only(0, 10000, 0); return s.core.motion->OverrideAcc(&c); });
        s.until_pos(700);
        s.must("OverrideVel(1500)", [&] { return s.override_vel(1500); });
    }};

    const auto braking = [](double d) {
        return [=](S& s) {
            s.start(0, 1000, trapezoid(1000, 10000, 2500));
            s.until("braking", [](const auto& x) { return x.axesStatus[0].posCmd > 800 && x.axesStatus[0].velocityCmd < 800; });
            s.call("OverrideDec(" + std::to_string(int(d)) + ")", [&] { auto c = profile_only(0, 0, d); return s.core.motion->OverrideDec(&c); });
        };
    };
    m["dec-harder"] = {1, braking(10000)};
    m["dec-softer"] = {1, braking(1250)};

    const auto override_mov = [](int count) {
        return [=](S& s) {
            s.start(0, 1000);
            for (int i = 0; i < count; ++i) {
                s.until_pos(500 + 100 * i);
                s.must("OverrideMov(+200)", [&] { Motion::PosCommand c; c.axis = 0; c.target = 200; return s.core.motion->OverrideMov(&c); });
            }
        };
    };
    m["overridemov-once"] = {1, override_mov(1)};
    m["overridemov-twice"] = {1, override_mov(2)};
    m["startmov-moving"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(500);
        s.must("StartMov(+200)", [&] { Motion::PosCommand c(0, 200, trapezoid()); return s.core.motion->StartMov(&c); });
    }};

    m["override-idle"] = {1, [](S& s) {
        s.call("OverridePos(500)", [&] { return s.override_pos(500); });
        s.call("OverrideVel(500)", [&] { return s.override_vel(500); });
        s.call("Pause", [&] { return s.core.motion->Pause(0); });
        s.call("Resume", [&] { return s.core.motion->Resume(0); });
        s.call("Stop", [&] { return s.core.motion->Stop(0); });
        s.call("StartPos(200)", [&] { return s.start(0, 200); });
    }};

    const auto paused = [](int action) {
        return [=](S& s) {
            s.start(0, 1000);
            s.until_pos(400);
            s.must("Pause", [&] { return s.core.motion->Pause(0); });
            s.until("rest", [](const auto& x) { return x.axesStatus[0].motionPaused && x.axesStatus[0].velocityCmd == 0; });
            std::this_thread::sleep_for(50ms);
            if (action == 1) s.call("OverrideVel(300)", [&] { return s.override_vel(300); });
            if (action == 2) s.call("Stop", [&] { return s.core.motion->Stop(0); });
            if (action == 3) s.call("StartPos(200)", [&] { return s.start(0, 200); });
            std::this_thread::sleep_for(150ms);
            s.call("Resume", [&] { return s.core.motion->Resume(0); });
        };
    };
    m["paused-plain"] = {1, paused(0)};
    m["paused-vel"] = {1, paused(1)};
    m["paused-stop"] = {1, paused(2)};
    m["paused-startpos"] = {1, paused(3)};

    m["startpos-moving-far"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(400);
        s.call("StartPos(1500,v=2000)", [&] { return s.start(0, 1500, trapezoid(2000, 20000)); });
    }};
    m["startpos-moving-back"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(400);
        s.call("StartPos(200,v=500)", [&] { return s.start(0, 200, trapezoid(500, 5000)); });
    }};
    m["startpos-moving-startv"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(400);
        s.call("StartPos(1500,startV=500)", [&] { return s.start(0, 1500, Profile::SetupTrapezoidal(1000, 10000, 10000, 500)); });
    }};

    m["override-burst"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(300);
        int r[3] = {};
        s.call("OverridePos x3", [&] {
            r[0] = s.override_pos(800);
            r[1] = s.override_pos(900);
            r[2] = s.override_pos(1200);
            return r[0] ? r[0] : r[1] ? r[1] : r[2];
        });
        s.note("results " + std::to_string(r[0]) + "/" + std::to_string(r[1]) + "/" + std::to_string(r[2]));
    }};


    // --- Stops ---
    const auto stop_with = [](int kind, double v) {
        return [=](S& s) {
            Config::MotionParam p;
            check(s.core.config->GetMotionParam(0, &p), "GetMotionParam");
            p.quickStopDec = 40000;
            check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
            s.start(0, 1000, trapezoid(v, v * 5));
            s.until_pos(500);
            if (kind == 0) s.must("Stop", [&] { return s.core.motion->Stop(0); });
            if (kind == 1) s.must("ExecQuickStop", [&] { return s.core.motion->ExecQuickStop(0); });
            if (kind == 2) s.must("ExecTimedStop(100ms)", [&] { return s.core.motion->ExecTimedStop(0, 100); });
        };
    };
    m["stop-normal"] = {1, stop_with(0, 1000)};
    m["stop-quick"] = {1, stop_with(1, 1000)};
    m["stop-timed"] = {1, stop_with(2, 1000)};
    m["stop-timed-v500"] = {1, stop_with(2, 500)};
    m["stop-timed-v2000"] = {1, stop_with(2, 2000)};

    const auto stop_twice = [](double first, double second) {
        return [=](S& s) {
            s.start(0, 1500);
            s.until_pos(400);
            s.must("Stop(dec=" + std::to_string(int(first)) + ")", [&] { return s.core.motion->Stop(0, first); });
            s.until("800", [](const auto& x) { return x.axesStatus[0].velocityCmd < 800; });
            if (second > 0) s.call("Stop(dec=" + std::to_string(int(second)) + ")", [&] { return s.core.motion->Stop(0, second); });
            else s.call("ExecQuickStop", [&] { return s.core.motion->ExecQuickStop(0); });
        };
    };
    m["stop-again-harder"] = {1, stop_twice(2000, 20000)};
    m["stop-again-softer"] = {1, stop_twice(5000, 1000)};
    m["stop-again-quick"] = {1, stop_twice(2000, 0)};

    const auto during_stop = [](bool start) {
        return [=](S& s) {
            s.start(0, 1000);
            s.until_pos(400);
            s.must("Stop(dec=2500)", [&] { return s.core.motion->Stop(0, 2500); });
            s.until("600", [](const auto& x) { return x.axesStatus[0].velocityCmd < 600; });
            if (start) s.call("StartPos(1000)", [&] { return s.start(0, 1000); });
            else s.call("OverridePos(1000)", [&] { return s.override_pos(1000); });
            s.settle();
            s.note("rest");
        };
    };
    m["stopping-startpos"] = {1, during_stop(true)};
    m["stopping-overridepos"] = {1, during_stop(false)};

    const auto estop = [](EStopLevel::T level) {
        return [=](S& s) {
            s.start(0, 1000);
            s.until_pos(400);
            s.must("ExecEStop", [&] { return s.core.ExecEStop(level); });
            s.settle();
            s.note(std::string("servo ") + (s.axis(0).servoOn ? "on" : "off"));
            s.call("StartPos(1000)", [&] { return s.start(0, 1000); });
            std::this_thread::sleep_for(50ms);
            s.must("ReleaseEStop", [&] { return s.core.ReleaseEStop(); });
            std::this_thread::sleep_for(20ms);
            s.note(std::string("servo ") + (s.axis(0).servoOn ? "on" : "off"));
            s.call("StartPos(1000) again", [&] { return s.start(0, 1000); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["estop-final"] = {1, estop(EStopLevel::Final)};
    m["estop-level1"] = {1, estop(EStopLevel::Level1)};

    m["servo-off-moving"] = {1, [](S& s) {
        s.start(0, 1000);
        s.until_pos(400);
        s.must("SetServoOn(false)", [&] { return s.core.axisControl->SetServoOn(0, false); });
        s.settle();
        s.call("StartPos(1000) servo off", [&] { return s.start(0, 1000); });
        s.must("SetServoOn(true)", [&] { return s.core.axisControl->SetServoOn(0, true, timeout_ms); });
        std::this_thread::sleep_for(50ms);
        s.call("StartPos(1000)", [&] { return s.start(0, 1000); });
        std::this_thread::sleep_for(50ms);
    }};

    // --- Profiles ---
    m["zero-startpos"] = {1, [](S& s) {
        s.call("StartPos(0)", [&] { return s.start(0, 0); });
        std::this_thread::sleep_for(30ms);
        s.call("StartPos(0.001)", [&] { return s.start(0, 0.001); });
        std::this_thread::sleep_for(30ms);
        s.call("StartPos(1)", [&] { return s.start(0, 1); });
        std::this_thread::sleep_for(60ms);
    }};
    m["startv-0"] = {1, [](S& s) { s.start(0, 500, Profile::SetupTrapezoidal(1000, 5000, 5000, 0, 0)); }};
    m["startv-500"] = {1, [](S& s) { s.start(0, 500, Profile::SetupTrapezoidal(1000, 5000, 5000, 500, 0)); }};
    for (int t : {20, 100, 200}) {
        m["mat-" + std::to_string(t)] = {1, [t](S& s) { s.start(0, 1000, Profile::SetupTrapezoidalMAT(1000, 10000, 10000, t)); }};
    }

    // --- Jog and velocity ---
    const auto jog_startpos = [](double target) {
        return [=](S& s) {
            s.jog(1000);
            s.until_pos(400);
            s.call("StartPos(" + std::to_string(int(target)) + ")", [&] { return s.start(0, target); });
        };
    };
    m["jog-startpos-ahead"] = {1, jog_startpos(800)};
    m["jog-startpos-behind"] = {1, jog_startpos(300)};
    const auto jog_stop = [](double target) {
        return [=](S& s) {
            s.jog(1000);
            s.until_pos(400);
            const int r = s.call("StopJogAtPos(" + std::to_string(int(target)) + ")", [&] {
                Motion::PosCommand c(0, target, trapezoid());
                return s.core.motion->StopJogAtPos(&c);
            });
            if (r != 0) s.core.motion->Stop(0, accel);
        };
    };
    m["jogstop-far"] = {1, jog_stop(800)};
    m["jogstop-near"] = {1, jog_stop(420)};
    m["jogstop-behind"] = {1, jog_stop(300)};
    const auto pos_to_jog = [](double end) {
        return [=](S& s) {
            Motion::PosToJogCommand c(0, 500, false, Profile::SetupTrapezoidal(1000, 10000, 10000, 0, end),
                                      trapezoid(300), Trigger(0, TriggerType::RemainingTime, 0));
            s.call("StartPosToJog", [&] { return s.core.motion->StartPosToJog(&c); });
            s.until_pos(560);
            s.must("Stop(dec=10000)", [&] { return s.core.motion->Stop(0, 10000); });
        };
    };
    m["postojog-end0"] = {1, pos_to_jog(0)};
    m["postojog-end300"] = {1, pos_to_jog(300)};
    const auto start_vel = [](bool mode) {
        return [=](S& s) {
            if (mode) s.must("SetAxisCommandMode(Velocity)", [&] { return s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Velocity); });
            std::this_thread::sleep_for(20ms);
            Velocity::VelCommand c(0, trapezoid());
            const int r = s.call("StartVel(1000)", [&] { return s.core.velocity->StartVel(&c); });
            if (r != 0) return;
            std::this_thread::sleep_for(300ms);
            s.call("Motion::Stop", [&] { return s.core.motion->Stop(0); });
            std::this_thread::sleep_for(50ms);
            s.call("Velocity::Stop", [&] { return s.core.velocity->Stop(0); });
            s.settle();
            s.call("StartPos(0)", [&] { return s.start(0, 0); });
            s.must("SetAxisCommandMode(Position)", [&] { return s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Position); });
            std::this_thread::sleep_for(20ms);
            s.call("StartPos(0) position mode", [&] { return s.start(0, 0); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["vel-in-position-mode"] = {1, start_vel(false)};
    m["vel-in-velocity-mode"] = {1, start_vel(true)};

    // --- Same-axis triggers and superposition ---
    const auto chain = [](TriggerType::T type, double value) {
        return [=](S& s) {
            s.start(0, 500);
            moving(s);
            s.must("StartPos(1000,trigger)", [&] { return s.start_after(0, 1000, Trigger(0, type, value), trapezoid(500)); });
        };
    };
    m["chain-idle"] = {1, chain(TriggerType::AxisIdle, 0)};
    m["chain-remaining50"] = {1, chain(TriggerType::RemainingDistance, 50)};
    m["chain-remaining200"] = {1, chain(TriggerType::RemainingDistance, 200)};
    m["superimpose-idle"] = {1, [](S& s) {
        s.must("SuperimposeMov(+300)", [&] { Motion::PosCommand c(0, 300, trapezoid()); return s.core.motion->SuperimposeMov(&c); });
        s.until_pos(50);
        s.must("Wait", [&] { return s.core.motion->Wait(0, timeout_ms); });
        const auto a = s.axis(0);
        s.note("op_state " + std::to_string(a.opState) + " superimposed " + std::to_string(a.execSuperimposedMotion));
    }};
    m["superimpose-twice"] = {1, [](S& s) {
        const auto add = [&] { Motion::PosCommand c(0, 200, trapezoid(500)); return s.core.motion->SuperimposeMov(&c); };
        s.start(0, 1000);
        s.until_pos(200);
        s.must("SuperimposeMov(+200)", add);
        s.until_pos(400);
        s.call("SuperimposeMov(+200) again", add);
    }};

    // --- Prediction ---
    const auto simulate = [](const Profile& p) {
        return [=](S& s) {
            Motion::SimulatePosCommand c;
            c.posCommand = Motion::PosCommand(0, 1000, p);
            double peak, total, acc, cruise_time, dec;
            check(s.core.motion->SimulatePos(&c, &peak, &total, &acc, &cruise_time, &dec), "SimulatePos");
            s.note("SimulatePos peak " + std::to_string(peak) + " total " + std::to_string(total) + " acc " + std::to_string(acc) +
                   " cruise " + std::to_string(cruise_time) + " dec " + std::to_string(dec));
            s.start(0, 1000, p);
        };
    };
    m["simulate-trapezoidal"] = {1, simulate(trapezoid())};
    m["simulate-fraction"] = {1, simulate(trapezoid(1234.5, 9876.5))};
    m["simulate-scurve"] = {1, simulate(Profile::SetupSCurve(1000, 5000, 5000))};
    m["simulate-mat"] = {1, simulate(Profile::SetupTrapezoidalMAT(1000, 10000, 10000, 100))};
}
static Register registered(add_single_axis);
