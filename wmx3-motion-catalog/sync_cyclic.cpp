#include "harness.hpp"
#include <CyclicBufferApi.h>
#include "simulink/trajectory.hpp"

namespace {
using S = Session;

std::string flags(S& s) {
    Sync::SyncGroupStatus g;
    check(s.core.sync->GetSyncGroupStatus(0, &g), "GetSyncGroupStatus");
    return "group enabled=" + std::to_string(g.enabled) + " axisError=" + std::to_string(g.axisError) + " allServoOn=" + std::to_string(g.allServoOn);
}

// Give a new sync or cam relation a few cycles, then start the leading axis.
void lead(S& s, int i, double target, const Profile& p = trapezoid()) {
    std::this_thread::sleep_for(20ms);
    check(s.start(i, target, p), "StartPos");
}

// Axis 0 leads. The group is disabled again before the next experiment.
void group(S& s, int slaves, const std::function<void(Sync::SyncGroup&)>& change) {
    Sync::SyncGroup g;
    g.masterAxis = 0;
    g.slaveAxisCount = slaves;
    for (int i = 0; i < slaves; ++i) g.slaveAxis[i] = i + 1;
    change(g);
    check(s.core.sync->SetSyncGroup(0, g), "SetSyncGroup");
    s.defer([&s] {
        s.core.sync->ClearSyncGroupError(0);
        s.core.sync->EnableSyncGroup(0, false);
        s.core.sync->SetSyncGroupHomeDone(0, false);
    });
}

// Configure one cam channel. Every table here covers master positions 0 to 400.
void cam(S& s, int slave_channel, int master_axis, int slave_axis, const std::vector<double>& table, AdvSync::ECAMType::T type, bool catch_up = false) {
    auto master = std::make_unique<AdvSync::ECAMMasterData>();
    auto slave = std::make_unique<AdvSync::ECAMSlaveData>();
    master->axis = master_axis;
    master->option.source.type = AdvSync::ECAMSourceType::MasterCommandPos;
    slave->masterChannel = 0;
    slave->axisSelection.axisCount = 1;
    slave->axisSelection.axis[0] = slave_axis;
    slave->option.type = type;
    slave->option.clutch.type = catch_up ? AdvSync::ECAMClutchType::SimpleCatchUp : AdvSync::ECAMClutchType::None;
    slave->option.clutch.simpleCatchUpVelocity = 500;
    slave->option.clutch.simpleCatchUpAcc = 5000;
    master->numPoints = slave->numPoints = static_cast<unsigned>(table.size());
    for (std::size_t i = 0; i < table.size(); ++i) {
        master->pos[i] = 400.0 * i / (table.size() - 1);
        slave->pos[i] = table[i];
    }
    if (slave_channel == 0) check(s.advanced.advSync->SetECAMMaster(0, master.get()), "SetECAMMaster");
    check(s.advanced.advSync->SetECAMSlave(slave_channel, slave.get()), "SetECAMSlave");
}

const std::vector<double> peak = {0, 100, 50};

// Cyclic position buffer for axis 0, closed again before the next experiment.
struct Stream {
    CyclicBuffer buffer;
    explicit Stream(S& s) : buffer(&s.api) {
        check(buffer.OpenCyclicBuffer(0, 2000), "OpenCyclicBuffer");
        s.defer([&s] {
            CyclicBuffer b(&s.api);
            b.Abort(0);
            b.CloseCyclicBuffer(0);
        });
    }
    // One relative step per cycle, given as velocity.
    int add(double from, double to, int cycles) {
        std::vector<CyclicBufferSingleAxisCommand> c(cycles);
        for (int i = 0; i < cycles; ++i) {
            c[i].type = CyclicBufferCommandType::RelativePos;
            c[i].command = (from + (to - from) * (i + 1) / cycles) / 1000;
            c[i].intervalCycles = 1;
        }
        return buffer.AddCommand(0, c.data(), cycles);
    }
    CyclicBufferSingleAxisStatus status() {
        CyclicBufferSingleAxisStatus x;
        check(buffer.GetStatus(0, &x), "CyclicBuffer GetStatus");
        return x;
    }
    std::string text() {
        const auto x = status();
        return "buffer state " + std::to_string(x.state) + " remaining " + std::to_string(x.remainCount);
    }
};
}

static void add_sync_cyclic(Catalog& m) {
    // --- Sync group ---
    using Startup = Sync::SyncGroupStartupType;
    using Desync = Sync::SyncGroupDesyncType;
    const auto rejoin = [](Startup::T type, double limit) {
        return [=](S& s) {
            group(s, 1, [=](auto& g) {
                g.startupType = type;
                g.catchUpVelocity = 500;
                g.catchUpAcc = 5000;
                g.maxCatchUpDistance = limit;
            });
            for (int i : {0, 1}) check(s.core.home->SetHomeDone(i, true), "SetHomeDone");
            s.must("EnableSyncGroup", [&] { return s.core.sync->EnableSyncGroup(0, true); });
            std::this_thread::sleep_for(20ms);  // Set too early, the flag can be lost.
            s.must("SetSyncGroupHomeDone", [&] { return s.core.sync->SetSyncGroupHomeDone(0, true); });
            std::this_thread::sleep_for(20ms);
            Sync::SyncGroupStatus ready;
            check(s.core.sync->GetSyncGroupStatus(0, &ready), "GetSyncGroupStatus");
            s.note("homeDone=" + std::to_string(ready.homeDone));
            if (!ready.homeDone) throw std::runtime_error("The sync group is not home done");
            lead(s, 0, 1000);
            s.until_pos(300);
            s.must("SetServoOn(axis1,false)", [&] { return s.core.axisControl->SetServoOn(1, false); });
            s.until_pos(500);
            s.must("SetServoOn(axis1,true)", [&] { return s.core.axisControl->SetServoOn(1, true); });
            s.settle();
            Sync::SyncGroupStatus g;
            check(s.core.sync->GetSyncGroupStatus(0, &g), "GetSyncGroupStatus");
            s.note("catchUpError=" + std::to_string(g.catchUpError) + " servo0=" + std::to_string(s.axis(0).servoOn) + " servo1=" + std::to_string(s.axis(1).servoOn));
        };
    };
    m["rejoin-normal"] = {2, rejoin(Startup::Normal, 1000)};
    m["rejoin-catchup"] = {2, rejoin(Startup::CatchUp, 1000)};
    m["rejoin-toofar"] = {2, rejoin(Startup::CatchUp, 100)};

    const auto broken = [](Desync::T type, bool linked) {
        return [=](S& s) {
            group(s, 2, [=](auto& g) {
                g.desyncType = type;
                g.desyncDec = 5000;
                g.servoOnOffSynchronization = linked;
            });
            s.must("EnableSyncGroup", [&] { return s.core.sync->EnableSyncGroup(0, true); });
            lead(s, 0, 1000);
            s.until_pos(400);
            s.must("SetServoOn(axis1,false)", [&] { return s.core.axisControl->SetServoOn(1, false); });
            std::this_thread::sleep_for(20ms);
            s.note(flags(s));
            s.settle();
            const auto x = s.status();
            s.note("servo " + std::to_string(x.axesStatus[0].servoOn) + std::to_string(x.axesStatus[1].servoOn) + std::to_string(x.axesStatus[2].servoOn));
        };
    };
    m["group-off-noaction"] = {3, broken(Desync::NoAction, false)};
    m["group-off-dec"] = {3, broken(Desync::Dec, false)};
    m["group-off-linked"] = {3, broken(Desync::NoAction, true)};

    const auto gear = [](double ratio) {
        return [=](S& s) {
            check(s.core.sync->SetSyncMasterSlave(0, 1), "Sync");
            lead(s, 0, 1000);
            s.until_pos(300);
            auto p = trapezoid();
            std::string text = ratio == 0 ? "0" : ratio < 0 ? "-1" : "1e-6";
            s.call("SetSyncGearRatio(" + text + ")", [&] { return s.core.sync->SetSyncGearRatio(1, ratio, &p); });
            s.until_pos(600);
            s.call("SetSyncGearRatio(1)", [&] { return s.core.sync->SetSyncGearRatio(1, 1, &p); });
        };
    };
    m["gearlow-zero"] = {2, gear(0)};
    m["gearlow-tiny"] = {2, gear(1e-6)};
    m["gearlow-negative"] = {2, gear(-1)};

    // --- Electronic cam ---
    const auto reverse = [](AdvSync::ECAMType::T type) {
        return [=](S& s) {
            cam(s, 0, 0, 1, peak, type);
            s.must("StartECAM", [&] { return s.advanced.advSync->StartECAM(0); });
            std::this_thread::sleep_for(20ms);
            for (double target : {600.0, -200.0}) {
                s.must("StartPos(axis0," + std::to_string(int(target)) + ")", [&] { return s.start(0, target, trapezoid(500, 5000)); });
                std::this_thread::sleep_for(20ms);
                s.settle();
            }
            s.must("StopECAM", [&] { return s.advanced.advSync->StopECAM(0); });
        };
    };
    m["camreverse-normal"] = {2, reverse(AdvSync::ECAMType::Normal)};
    m["camreverse-periodic"] = {2, reverse(AdvSync::ECAMType::Periodic)};
    m["camreverse-repeat"] = {2, reverse(AdvSync::ECAMType::Repeat)};

    const auto leave = [](int how) {
        return [=](S& s) {
            Config::MotionParam p;
            check(s.core.config->GetMotionParam(1, &p), "GetMotionParam");
            p.quickStopDec = 20000;
            check(s.core.config->SetMotionParam(1, &p), "SetMotionParam");
            cam(s, 0, 0, 1, {0, 400}, AdvSync::ECAMType::Normal);
            s.must("StartECAM", [&] { return s.advanced.advSync->StartECAM(0); });
            lead(s, 0, 400);
            s.until_pos(200);
            if (how == 0) {
                s.call("StopECAM", [&] { return s.advanced.advSync->StopECAM(0); });
                s.settle();
                s.call("StopECAM at rest", [&] { return s.advanced.advSync->StopECAM(0); });
            }
            if (how == 1) s.call("Stop(axis1)", [&] { return s.core.motion->Stop(1); });
            if (how == 2) s.call("ExecQuickStop(axis1)", [&] { return s.core.motion->ExecQuickStop(1); });
        };
    };
    m["camleave-stopecam"] = {2, leave(0)};
    m["camleave-stop"] = {2, leave(1)};
    m["camleave-quickstop"] = {2, leave(2)};

    // Axis 2 leads so that axes 0 and 1 are the two cams being compared.
    const auto pair = [](double join_at, bool catch_up) {
        return [=](S& s) {
            cam(s, 0, 2, 0, peak, AdvSync::ECAMType::Normal);
            cam(s, 1, 2, 1, peak, AdvSync::ECAMType::Normal, catch_up);
            s.defer([&s] { s.advanced.advSync->StopECAM(1); s.advanced.advSync->ClearECAMSlave(1); });
            int channels[] = {0, 1};
            if (join_at == 0) s.must("StartECAM(0,1)", [&] { return s.advanced.advSync->StartECAM(2, channels); });
            else s.must("StartECAM(0)", [&] { return s.advanced.advSync->StartECAM(0); });
            std::this_thread::sleep_for(20ms);
            if (join_at > 0) {
                lead(s, 2, join_at, trapezoid(500, 5000));
                s.until_pos(join_at / 2, 2);
                s.call("StartECAM(1) while moving", [&] { return s.advanced.advSync->StartECAM(1); });
                s.settle();
                s.must("StartECAM(1) at rest", [&] { return s.advanced.advSync->StartECAM(1); });
                std::this_thread::sleep_for(20ms);
            }
            lead(s, 2, 400, trapezoid(500, 5000));
            std::this_thread::sleep_for(20ms);
            s.settle();
            check(s.advanced.advSync->StopECAM(1), "StopECAM(1)");
        };
    };
    m["campair-together"] = {3, pair(0, false)};
    m["campair-late"] = {3, pair(100, false)};
    m["campair-late-catchup"] = {3, pair(100, true)};

    // The same curve, 50 * (1 - cos), sampled with different numbers of points.
    const auto sampled = [](int points) {
        return [=](S& s) {
            std::vector<double> table(points);
            for (int i = 0; i < points; ++i) table[i] = 50 * (1 - std::cos(2 * 3.14159265358979 * i / (points - 1)));
            cam(s, 0, 0, 1, table, AdvSync::ECAMType::Normal);
            s.must("StartECAM", [&] { return s.advanced.advSync->StartECAM(0); });
            lead(s, 0, 400, trapezoid(500, 5000));
        };
    };
    m["campoints-9"] = {2, sampled(9)};
    m["campoints-41"] = {2, sampled(41)};
    m["campoints-401"] = {2, sampled(401)};

    // --- Cyclic position buffer ---
    auto points = std::make_shared<std::vector<double>>();
    m["simulink"] = {1, [points](S& s) {
        if (s.cycle_ms != 1.0) throw std::runtime_error("Expected a 1 ms cycle");
        Stream b(s);
        std::vector<CyclicBufferSingleAxisCommand> commands(points->size() - 1);
        for (size_t k = 1; k < points->size(); ++k) {
            auto& c = commands[k - 1];
            c.type = CyclicBufferCommandType::RelativePos;
            c.command = (*points)[k] - (*points)[k - 1];
            c.intervalCycles = 1;
        }
        check(b.buffer.AddCommand(0, commands.data(), static_cast<int>(commands.size())), "AddCommand");
        s.note(b.text());
        s.must("Execute", [&] { return b.buffer.Execute(0); });
        s.until("last point", [&](const auto& x) {
            return std::abs(x.axesStatus[0].posCmd - points->back()) < 1e-7
                && b.status().remainCount == 0;
        });
        s.settle();
        s.note(b.text());
    }, false, [points](const std::filesystem::path& dir) {
        if (std::filesystem::exists(dir / "simulink.csv"))
            throw std::runtime_error("Output already exists");
        *points = read_trajectory(dir / "points.csv");
    }};
    // Replay interval displacements of the continuous trapezoid, holding the target after it ends.
    const auto sampled_trapezoid = [](double end_velocity) {
        return [=](S& s) {
            if (s.cycle_ms != 1.0) throw std::runtime_error("Expected a 1 ms cycle");
            constexpr double target = 10, velocity = 777, acceleration = 100000, dt = 0.001;
            const double acceleration_time = velocity / acceleration;
            const double deceleration_time = (velocity - end_velocity) / acceleration;
            const double acceleration_distance = velocity * acceleration_time / 2;
            const double deceleration_distance = (velocity + end_velocity) * deceleration_time / 2;
            const double cruise_time = (target - acceleration_distance - deceleration_distance) / velocity;
            const double deceleration_start = acceleration_time + cruise_time;
            const double finish = deceleration_start + deceleration_time;

            const auto position = [&](double t) {
                if (t <= acceleration_time) return acceleration * t * t / 2;
                if (t <= deceleration_start) return acceleration_distance + velocity * (t - acceleration_time);
                if (t >= finish) return target;
                const double remaining = finish - t;
                return target - end_velocity * remaining - acceleration * remaining * remaining / 2;
            };
            const int cycles = static_cast<int>(std::ceil(finish / dt)) + 6;
            std::vector<CyclicBufferSingleAxisCommand> commands(cycles);
            for (int k = 0; k < cycles; ++k) {
                commands[k].type = CyclicBufferCommandType::RelativePos;
                commands[k].command = position((k + 1) * dt) - position(k * dt);
                commands[k].intervalCycles = 1;
            }

            Stream b(s);
            check(b.buffer.AddCommand(0, commands.data(), cycles), "AddCommand");
            s.must("Execute", [&] { return b.buffer.Execute(0); });
            s.until("last point", [&](const auto& x) {
                return std::abs(x.axesStatus[0].posCmd - target) < 1e-7
                    && b.status().remainCount == 0;
            });
        };
    };
    m["fraction-sampled"] = {1, sampled_trapezoid(0)};
    m["fraction-sampled-end300"] = {1, sampled_trapezoid(300)};

    const auto refill = [](bool late, double max_acc) {
        return [=](S& s) {
            Stream b(s);
            check(b.add(0, 1000, 100), "AddCommand");
            check(b.add(1000, 1000, 200), "AddCommand");
            if (!late) {
                check(b.add(1000, 1000, 200), "AddCommand");
                check(b.add(1000, 0, 100), "AddCommand");
            }
            CyclicBufferSingleAxisOption option;
            option.maxAcc = max_acc;
            s.must("Execute", [&] { return b.buffer.Execute(0, max_acc > 0 ? &option : nullptr); });
            if (late) {
                s.until("start", [](const auto& x) { return x.axesStatus[0].posCmd > 1; });
                s.until("empty buffer", [&](const auto&) { return b.status().remainCount == 0; });
                std::this_thread::sleep_for(50ms);
                s.note(b.text());
                s.call("AddCommand", [&] { return b.add(1000, 1000, 200); });
                s.call("AddCommand", [&] { return b.add(1000, 0, 100); });
            }
            std::this_thread::sleep_for(30ms);
            s.settle();
            s.note(b.text());
        };
    };
    m["refill-intime"] = {1, refill(false, 0)};
    m["refill-late"] = {1, refill(true, 0)};
    m["refill-late-maxacc"] = {1, refill(true, 20000)};

    const auto quit = [](int how) {
        return [=](S& s) {
            Config::MotionParam p;
            check(s.core.config->GetMotionParam(0, &p), "GetMotionParam");
            p.quickStopDec = 20000;
            check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
            Stream b(s);
            check(b.add(0, 1000, 100), "AddCommand");
            check(b.add(1000, 1000, 500), "AddCommand");
            s.must("Execute", [&] { return b.buffer.Execute(0); });
            s.until_pos(250);
            if (how == 0) s.call("Abort", [&] { return b.buffer.Abort(0); });
            if (how == 1) s.call("CyclicBuffer::ExecQuickStop", [&] { return b.buffer.ExecQuickStop(0); });
            if (how == 2) s.call("Motion::Stop", [&] { return s.core.motion->Stop(0); });
            std::this_thread::sleep_for(10ms);
            s.settle();
            s.note(b.text());
            s.call("AddCommand", [&] { return b.add(200, 200, 100); });
            s.call("Execute again", [&] { return b.buffer.Execute(0); });
            std::this_thread::sleep_for(20ms);
            s.settle();
            s.note(b.text());
        };
    };
    m["cyclicquit-abort"] = {1, quit(0)};
    m["cyclicquit-quickstop"] = {1, quit(1)};
    m["cyclicquit-stop"] = {1, quit(2)};
}
static Register registered(add_sync_cyclic);
