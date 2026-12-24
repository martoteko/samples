#include "harness.hpp"

namespace {
using S = Session;
void wait_started(S& s, int i) { s.until("start", [=](const auto& x) { return std::abs(x.axesStatus[i].velocityCmd) > 1; }); }

int linear(S& s, double x, double y, double v = speed, double a = accel) {
    Motion::LinearIntplCommand c;
    c.axisCount = 2;
    c.axis[0] = 0;
    c.axis[1] = 1;
    c.target[0] = x;
    c.target[1] = y;
    c.profile = trapezoid(v, a);
    for (int i : {0, 1}) c.maxVelocity[i] = c.maxAcc[i] = c.maxDec[i] = 1e6;
    return s.core.motion->StartLinearIntplPos(&c);
}
}

static void add_multi_axis(Catalog& m) {
    // --- Triggers from another axis ---
    const auto armed = [](TriggerType::T type, double value, int action, double lead_speed = speed, double distance = 200) {
        return [=](S& s) {
            s.start(0, 1000, trapezoid(lead_speed));
            wait_started(s, 0);
            s.must("StartPos(axis1,trigger)", [&] { return s.start_after(1, distance, Trigger(0, type, value)); });
            if (action == 1) {
                s.until_pos(500);
                s.must("OverrideVel(axis0,400)", [&] { return s.override_vel(400); });
            }
            if (action == 2) {
                s.until_pos(100);
                s.must("Pause(axis0)", [&] { return s.core.motion->Pause(0); });
                std::this_thread::sleep_for(400ms);
                s.must("Resume(axis0)", [&] { return s.core.motion->Resume(0); });
            }
            if (action == 3) {
                s.until_pos(300);
                s.must("Stop(axis0)", [&] { return s.core.motion->Stop(0); });
            }
        };
    };
    m["trig-remdist"] = {2, armed(TriggerType::RemainingDistance, 200, 0)};
    m["trig-remtime"] = {2, armed(TriggerType::RemainingTime, 200, 0)};
    m["trig-remdist-slow"] = {2, armed(TriggerType::RemainingDistance, 200, 1)};
    m["trig-remtime-slow"] = {2, armed(TriggerType::RemainingTime, 200, 1)};
    m["trig-comptime-pause"] = {2, armed(TriggerType::CompletedTime, 400, 2)};
    m["trig-compdist-pause"] = {2, armed(TriggerType::CompletedDistance, 300, 2)};
    m["trig-lead-stopped-dist"] = {2, armed(TriggerType::RemainingDistance, 200, 3)};
    m["trig-lead-stopped-comp"] = {2, armed(TriggerType::CompletedDistance, 800, 3)};
    m["stagger-time-0"] = {2, armed(TriggerType::StaggeredTimeCompletion, 0, 0)};
    m["stagger-time-100"] = {2, armed(TriggerType::StaggeredTimeCompletion, 100, 0)};
    m["stagger-dist-100"] = {2, armed(TriggerType::StaggeredDistanceCompletion, 100, 0)};
    m["sametime-longer"] = {2, armed(TriggerType::SameTimeCompletion, 0, 0, speed, 1500)};
    m["sametime-paused"] = {2, armed(TriggerType::SameTimeCompletion, 0, 2)};
    const auto idle_lead = [](TriggerType::T type, double value) {
        return [=](S& s) { s.must("StartPos(axis1,trigger)", [&] { return s.start_after(1, 200, Trigger(0, type, value)); });
            std::this_thread::sleep_for(100ms); };
    };
    m["trig-idle-lead-dist"] = {2, idle_lead(TriggerType::RemainingDistance, 50)};
    m["trig-idle-lead-comp"] = {2, idle_lead(TriggerType::CompletedDistance, 500)};

    // --- Interpolation ---
    const auto circle = [](double r, double v) {
        return [=](S& s) {
            Motion::CenterAndLengthCircularIntplCommand c;
            c.axis[0] = 0;
            c.axis[1] = 1;
            c.centerPos[0] = r;
            c.centerPos[1] = 0;
            c.arcLengthDegree = 360;
            c.clockwise = true;
            c.profile = trapezoid(v);
            s.must("StartCircularIntplPos", [&] { return s.core.motion->StartCircularIntplPos(&c); });
            wait_started(s, 1);
        };
    };
    m["circle-r200"] = {2, circle(200, 1000)};
    m["circle-r50"] = {2, circle(50, 1000)};
    m["linear-pause-axis1"] = {2, [](S& s) {
        linear(s, 1000, 500);
        s.until_pos(400);
        s.call("Pause(axis1)", [&] { return s.core.motion->Pause(1); });
        std::this_thread::sleep_for(250ms);
        s.call("Resume(axis1)", [&] { return s.core.motion->Resume(1); });
    }};
    m["linear-pause-axis0"] = {2, [](S& s) {
        linear(s, 1000, 500);
        s.until_pos(400);
        s.call("Pause(axis0)", [&] { return s.core.motion->Pause(0); });
        std::this_thread::sleep_for(250ms);
        s.call("Resume(axis0)", [&] { return s.core.motion->Resume(0); });
    }};
    m["linear-startpos-axis1"] = {2, [](S& s) {
        linear(s, 1000, 500);
        s.until_pos(400);
        s.call("StartPos(axis1,0)", [&] { return s.start(1, 0); });
        s.call("OverridePos(axis1,0)", [&] { return s.override_pos(0, 1); });
        s.call("OverrideVel(axis1,100)", [&] { return s.override_vel(100, 1); });
        s.call("SuperimposeMov(axis1,+50)", [&] { Motion::PosCommand c(1, 50, trapezoid()); return s.core.motion->SuperimposeMov(&c); });
    }};
    const auto linear_override = [](Config::LinearIntplOverrideType::T type) {
        return [=](S& s) {
            for (int i : {0, 1}) {
                Config::MotionParam p;
                check(s.core.config->GetMotionParam(i, &p), "GetMotionParam");
                p.linearIntplOverrideType = type;
                check(s.core.config->SetMotionParam(i, &p), "SetMotionParam");
            }
            std::this_thread::sleep_for(20ms);
            linear(s, 1000, 0);
            s.until_pos(500);
            s.call("StartLinearIntplPos(1000,500)", [&] { return linear(s, 1000, 500); });
        };
    };
    m["linover-smoothing"] = {2, linear_override(Config::LinearIntplOverrideType::Smoothing)};
    m["linover-blending"] = {2, linear_override(Config::LinearIntplOverrideType::Blending)};
    m["linover-fastblending"] = {2, linear_override(Config::LinearIntplOverrideType::FastBlending)};
    m["linear-servo-off"] = {2, [](S& s) {
        linear(s, 1000, 500);
        s.until_pos(400);
        s.must("SetServoOn(axis1,false)", [&] { return s.core.axisControl->SetServoOn(1, false); });
    }};
    m["paired-servo-off"] = {2, [](S& s) {
        s.start(0, 1000);
        s.start(1, 500);
        s.until_pos(300);
        s.must("SetServoOn(axis1,false)", [&] { return s.core.axisControl->SetServoOn(1, false); });
    }};

    // --- Synchronization ---
    const auto gear_change = [](double a) {
        return [=](S& s) {
            check(s.core.sync->SetSyncMasterSlave(0, 1), "Sync");
            s.start(0, 1000);
            s.until_pos(300);
            auto p = trapezoid(3000, a);
            s.call("SetSyncGearRatio(2)", [&] { return s.core.sync->SetSyncGearRatio(1, 2.0, &p); });
        };
    };
    m["gearchange-a10000"] = {2, gear_change(10000)};
    m["gearchange-a2500"] = {2, gear_change(2500)};
    const auto phase = [](bool absolute) {
        return [=](S& s) {
            check(s.core.sync->SetSyncMasterSlave(0, 1), "Sync");
            s.start(0, 1000);
            auto p = trapezoid(500, 5000);
            for (double at : {150.0, 500.0}) {
                s.until_pos(at);
                if (absolute) s.must("SetAbsoluteSyncPhase(50)", [&] { return s.core.sync->SetAbsoluteSyncPhase(1, 50, &p); });
                else s.must("AddRelativeSyncPhase(50)", [&] { return s.core.sync->AddRelativeSyncPhase(1, 50, &p); });
            }
        };
    };
    m["phase-absolute"] = {2, phase(true)};
    m["phase-relative"] = {2, phase(false)};
    m["phase-overlap"] = {2, [](S& s) {
        check(s.core.sync->SetSyncMasterSlave(0, 1), "Sync");
        s.start(0, 1000);
        s.until_pos(150);
        auto p = trapezoid(500, 5000);
        s.must("AddRelativeSyncPhase(100)", [&] { return s.core.sync->AddRelativeSyncPhase(1, 100, &p); });
        s.until_pos(250);
        s.call("AddRelativeSyncPhase(100) again", [&] { return s.core.sync->AddRelativeSyncPhase(1, 100, &p); });
    }};
    const auto desync = [](Config::MasterDesyncType::T type, bool master_off) {
        return [=](S& s) {
            Config::SyncParam p;
            check(s.core.config->GetSyncParam(0, &p), "GetSyncParam");
            p.masterDesyncType = type;
            p.masterDesyncDec = 5000;
            check(s.core.config->SetSyncParam(0, &p), "SetSyncParam");
            std::this_thread::sleep_for(20ms);
            check(s.core.sync->SetSyncMasterSlave(0, 1), "Sync");
            s.start(0, 1000);
            s.until_pos(400);
            const int i = master_off ? 0 : 1;
            s.must("SetServoOn(axis" + std::to_string(i) + ",false)", [&] { return s.core.axisControl->SetServoOn(i, false); });
        };
    };
    m["desync-noaction"] = {2, desync(Config::MasterDesyncType::NoAction, false)};
    m["desync-dec"] = {2, desync(Config::MasterDesyncType::Dec, false)};
    m["desync-master-off"] = {2, desync(Config::MasterDesyncType::NoAction, true)};
    m["sync-chain"] = {3, [](S& s) {
        s.call("Sync 0->1", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
        std::this_thread::sleep_for(5ms);
        s.call("Sync 1->2", [&] { return s.core.sync->SetSyncMasterSlave(1, 2); });
        s.start(0, 500);
    }};
    m["sync-parallel"] = {3, [](S& s) {
        s.call("Sync 0->1", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
        std::this_thread::sleep_for(5ms);
        s.call("Sync 0->2", [&] { return s.core.sync->SetSyncMasterSlave(0, 2); });
        s.start(0, 500);
    }};
    const auto combine = [](double second) {
        return [=](S& s) {
            s.must("SetSyncCombine(0+1->2)", [&] { return s.core.sync->SetSyncCombine(0, 1, 2); });
            std::this_thread::sleep_for(5ms);
            s.start(0, 600);
            s.until_pos(200);
            s.start(1, second, trapezoid(1000));
        };
    };
    m["combine-same"] = {3, combine(300)};
    m["combine-opposite"] = {3, combine(-300)};

    // --- E-CAM: slave follows a three-point table over master 0..400 ---
    const auto ecam = [](AdvSync::ECAMClutchType::T clutch, AdvSync::ECAMType::T type, double first, double last, double target) {
        return [=](S& s) {
            auto master = std::make_unique<AdvSync::ECAMMasterData>();
            master->axis = 0;
            master->option.source.type = AdvSync::ECAMSourceType::MasterCommandPos;
            auto slave = std::make_unique<AdvSync::ECAMSlaveData>();
            slave->masterChannel = 0;
            slave->axisSelection.axisCount = 1;
            slave->axisSelection.axis[0] = 1;
            slave->option.type = type;
            slave->option.clutch.type = clutch;
            slave->option.clutch.simpleCatchUpVelocity = 500;
            slave->option.clutch.simpleCatchUpAcc = 5000;
            const double x[] = {0, 200, 400}, y[] = {first, first + 100, last};
            master->numPoints = slave->numPoints = 3;
            for (int i = 0; i < 3; ++i) {
                master->pos[i] = x[i];
                slave->pos[i] = y[i];
            }
            check(s.advanced.advSync->SetECAMMaster(0, master.get()), "SetECAMMaster");
            check(s.advanced.advSync->SetECAMSlave(0, slave.get()), "SetECAMSlave");
            s.must("StartECAM", [&] { return s.advanced.advSync->StartECAM(0); });
            std::this_thread::sleep_for(20ms);
            s.start(0, target, trapezoid(500, 5000));
            wait_started(s, 0);
            s.settle();
            s.call("StopECAM", [&] { return s.advanced.advSync->StopECAM(0); });
        };
    };
    using C = AdvSync::ECAMClutchType;
    using T = AdvSync::ECAMType;
    m["ecam-no-clutch"] = {2, ecam(C::None, T::Normal, 50, 50, 400)};
    m["ecam-catchup"] = {2, ecam(C::SimpleCatchUp, T::Normal, 50, 50, 400)};
    m["ecam-over-normal"] = {2, ecam(C::None, T::Normal, 0, 50, 900)};
    m["ecam-over-periodic"] = {2, ecam(C::None, T::Periodic, 0, 50, 900)};
    m["ecam-over-repeat"] = {2, ecam(C::None, T::Repeat, 0, 50, 900)};
}
static Register registered(add_multi_axis);
