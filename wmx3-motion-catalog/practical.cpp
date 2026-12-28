#include "harness.hpp"

#include <SimuApi.h>

#include <array>
#include <cstdio>

// Questions that come up when a machine is tuned: acceleration shapes, path corners, planned velocity changes,
// long PVT data, homing near a limit, gantry homing and limit switches in two stages.
namespace {
using S = Session;
using LimitSwitchType = Config::LimitSwitchType;

void apply() { std::this_thread::sleep_for(5ms); }
void rest(S& s) {
    apply();
    s.until_idle(0);
    s.settle();
}
std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}

// Simulated inputs and switches, switched off again after the experiment.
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

// A path of straight lines on axes 0 and 1 with one trapezoid for the whole path.
struct Segment {
    double x, y;
    double radius = 0;  // Smoothing radius of the corner between this line and the next.
};
void start_path(S& s, const std::vector<Segment>& segments) {
    auto* a = s.advanced.advMotion;
    check(a->CreatePathIntplBuffer(0, 100), "CreatePathIntplBuffer");
    s.defer([&s] { check(s.advanced.advMotion->FreePathIntplBuffer(0), "FreePathIntplBuffer"); });
    auto c = std::make_unique<AdvMotion::PathIntplCommand>();
    c->axis[0] = 0;
    c->axis[1] = 1;
    c->enableConstProfile = true;
    c->profile[0] = trapezoid();
    c->numPoints = static_cast<unsigned>(segments.size());
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& g = segments[i];
        c->type[i] = AdvMotion::PathIntplSegmentType::Linear;
        c->target[0][i] = g.x;
        c->target[1][i] = g.y;
        c->autoSmoothRadius[i] = g.radius;
        if (g.radius > 0) c->enableAutoSmooth = true;
    }
    s.must("StartPathIntplPos", [&] { return a->StartPathIntplPos(c.get()); });
    std::this_thread::sleep_for(50ms);
    s.until_idle();
}
}

static void add_practical(Catalog& m) {
    // --- Acceleration shapes with the same acceleration time ---
    const auto move = [](double distance, Profile p) {
        return [=](S& s) { s.must("StartPos", [&] { return s.start(0, distance, p); }); apply(); };
    };
    m["acctime-trapezoid"] = {1, move(1000, Profile::SetupTimeAccTrapezoidal(1000, 100, 100))};
    m["acctime-parabolic"] = {1, move(1000, Profile::SetupTimeAccParabolic(1000, 100, 100))};
    m["acctime-sine"] = {1, move(1000, Profile::SetupTimeAccSin(1000, 100, 100))};
    m["acctime-scurve"] = {1, move(1000, Profile::SetupTimeAccSCurve(1000, 100, 100))};
    m["acctime-scurve-200"] = {1, move(1000, Profile::SetupTimeAccSCurve(1000, 200, 200))};

    // --- Two right-angle corners 100 apart ---
    const auto corners = [](double first, double second) {
        return [=](S& s) { start_path(s, {{500, 0, first}, {500, 100, second}, {1000, 100}}); };
    };
    m["twocorner-30-30"] = {2, corners(30, 30)};
    m["twocorner-50-50"] = {2, corners(50, 50)};
    m["twocorner-80-80"] = {2, corners(80, 80)};
    m["twocorner-20-80"] = {2, corners(20, 80)};
    m["twocorner-100-100"] = {2, corners(100, 100)};

    // --- Pause around a planned velocity change to 400 at position 300 ---
    const auto planned = [](double pause_at, bool restore) {  // pause_at 0 = no pause
        return [=](S& s) {
            EventControl::ComparatorSource source(EventControl::ComparatorSourceType::PosCommand, 0);
            check(s.events_api.SetPlannedVelOverrideConfig(0, EventControl::ComparisonType::PositiveDirection, &source, 0), "SetPlannedVelOverrideConfig");
            EventControl::PlannedVelocityData data[] = {{300, 400}};
            check(s.events_api.SetPlannedVelOverrideMultipleData(0, 1, data), "SetPlannedVelOverrideMultipleData");
            s.must("StartPlannedVelOverride", [&] { return s.events_api.StartPlannedVelOverride(0); });
            std::this_thread::sleep_for(10ms);
            s.start(0, 1000);
            if (pause_at > 0) {
                s.until_pos(pause_at);
                s.must("Pause", [&] { return s.core.motion->Pause(0); });
                std::this_thread::sleep_for(400ms);
                const double at = s.axis(0).posCmd;
                s.note("paused at " + num(at));
                s.must("Resume", [&] { return s.core.motion->Resume(0); });
                if (restore && at >= 300) s.must("OverrideVel(400)", [&] { return s.override_vel(400); });
            }
            apply();
        };
    };
    m["planpause-plain"] = {1, planned(0, false)};
    m["planpause-before"] = {1, planned(150, false)};
    m["planpause-across"] = {1, planned(270, false)};
    m["planpause-after"] = {1, planned(350, false)};
    m["planpause-restore"] = {1, planned(270, true)};

    // --- 5000 PVT points, 1 ms apart: more than one command can hold ---
    // The velocity rises to 200 in the first second, stays there, and falls in the last second.
    const auto pvt = [](int way) {  // 0: additional command, 1: a second StartPVT after Wait, 2: a buffer of 4096
        return [=](S& s) {
            constexpr int total = 5000, first = constants::maxPvtAppendPoints;
            const auto velocity = [](int i) { return i < 1000 ? 0.2 * i : i <= 3999 ? 200.0 : 0.2 * (4999 - i); };
            std::vector<double> position(total);
            for (int i = 1; i < total; ++i) position[i] = position[i - 1] + (velocity(i) + velocity(i - 1)) / 2000;
            s.core.motion->FreePVTBuffer(0);
            check(s.core.motion->CreatePVTBuffer(0, way == 2 ? first : 2 * first), "CreatePVTBuffer");
            auto c = std::make_unique<Motion::PVTCommand>();
            auto more = std::make_unique<Motion::PVTAdditionalCommand>();
            c->axis = 0;
            c->pointCount = first;
            more->pointCount = total - first;
            for (int i = 0; i < total; ++i) {
                auto& p = i < first ? c->points[i] : more->points[i - first];
                p.pos = position[i];
                p.velocity = velocity(i);
                p.timeMilliseconds = i;
            }
            if (way != 1) {
                const int error = s.call("StartPVT(additional)", [&] { return s.core.motion->StartPVT(c.get(), 1, more.get()); });
                if (error) {
                    char text[256] = "";
                    CoreMotion::ErrorToString(error, text, sizeof text);
                    s.note(text);
                }
                std::this_thread::sleep_for(50ms);
                return;
            }
            s.must("StartPVT(1)", [&] { return s.core.motion->StartPVT(c.get()); });
            check(s.core.motion->Wait(0), "Wait");
            // The second command starts at the last point of the first one, at time 0.
            c->pointCount = total - first + 1;
            for (int i = first - 1; i < total; ++i) {
                c->points[i - first + 1].pos = position[i];
                c->points[i - first + 1].velocity = velocity(i);
                c->points[i - first + 1].timeMilliseconds = i - first + 1;
            }
            s.call("StartPVT(2)", [&] { return s.core.motion->StartPVT(c.get()); });
            std::this_thread::sleep_for(50ms);
        };
    };
    m["pvtlong-additional"] = {1, pvt(0)};
    m["pvtlong-split"] = {1, pvt(1)};
    m["pvtlong-buffer4096"] = {1, pvt(2)};

    // --- Homing (HS) with a home switch on between 100 and 300 and a positive limit switch from 400 ---
    const auto home = [](double start, double max_reverse) {
        return [=](S& s) {
            auto simu = simulator(s);
            Config::LimitParam l;
            check(s.core.config->GetLimitParam(0, &l), "GetLimitParam");
            l.lsType = LimitSwitchType::Dec;
            l.lsDec = accel;
            check(s.core.config->SetLimitParam(0, &l), "SetLimitParam");
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = Config::HomeType::HS;
            p.homeDirection = Config::HomeDirection::Positive;
            p.homingVelocitySlow = p.homingVelocityFast = p.homeShiftVelocity = 200;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 5000;
            p.homeShiftAcc = p.homeShiftDec = 5000;
            p.homingReverseDistance = 20;
            p.maxLSReverseDistance = max_reverse;
            p.homeShiftDistance = 0;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            s.start(0, start);
            rest(s);
            const auto dog = [](double x) { return x >= 100 && x < 300; };
            const auto limit = [](double x) { return x >= 400; };
            check(simu->SetHomeSwitch(0, dog(start)), "SetHomeSwitch");
            check(simu->SetLimitSwitchPositive(0, limit(start)), "SetLimitSwitchPositive");
            std::this_thread::sleep_for(20ms);
            const int origin = s.axis(0).encoderCommand;
            s.note("start " + num(start) + " encoder " + std::to_string(origin));
            s.call("StartHome", [&] { return s.core.home->StartHome(0); });
            bool last_dog = dog(start), last_limit = limit(start), began = false;
            int state = -1;
            s.until("home done or home error", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                if (int(a.homeState) != state) {
                    state = int(a.homeState);
                    s.events.emplace(x.cycleCounter[0], "homeState " + std::to_string(state) + " at " + num(a.posCmd));
                }
                began = began || !a.homeDone;
                if (began && (a.homeDone || a.homeError != HomeError::NoError)) return true;
                if (dog(a.posCmd) != last_dog) {
                    last_dog = !last_dog;
                    check(simu->SetHomeSwitch(0, last_dog), "SetHomeSwitch");
                    s.events.emplace(x.cycleCounter[0], "home switch " + std::to_string(last_dog) + " at " + num(a.posCmd));
                }
                if (limit(a.posCmd) != last_limit) {
                    last_limit = !last_limit;
                    check(simu->SetLimitSwitchPositive(0, last_limit), "SetLimitSwitchPositive");
                    s.events.emplace(x.cycleCounter[0], "limit switch " + std::to_string(last_limit) + " at " + num(a.posCmd));
                }
                return false;
            });
            rest(s);
            const auto a = s.axis(0);
            s.note("homeDone=" + std::to_string(a.homeDone) + " homeError=" + std::to_string(int(a.homeError)) + " encoder " + std::to_string(a.encoderCommand - origin));
        };
    };
    m["homelimit-from-0"] = {1, home(0, 0)};
    m["homelimit-from-350"] = {1, home(350, 0)};
    m["homelimit-from-450"] = {1, home(450, 0)};
    m["homelimit-from-450-max100"] = {1, home(450, 100)};

    // --- Gantry homing: the home switch of the slave turns on 10 later than that of the master ---
    const auto gantry = [](double slave_switch, bool use_slave, bool retain) {
        return [=](S& s) {
            auto simu = simulator(s);
            for (int i : {0, 1}) {
                Config::HomeParam p;
                check(s.core.config->GetHomeParam(i, &p), "GetHomeParam");
                p.homeType = Config::HomeType::HS;
                p.homeDirection = Config::HomeDirection::Positive;
                p.homingVelocitySlow = p.homingVelocityFast = 200;
                p.homeShiftVelocity = 50;
                p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 5000;
                p.homeShiftAcc = p.homeShiftDec = 5000;
                p.homeShiftDistance = 0;
                p.gantryHomingUseSlaveHS = use_slave;
                p.gantryHomingRetainSyncOffset = retain;
                check(s.core.config->SetHomeParam(i, &p), "SetHomeParam");
            }
            s.must("SetSyncMasterSlave", [&] { return s.core.sync->SetSyncMasterSlave(0, 1); });
            std::this_thread::sleep_for(20ms);
            const int origin[2] = {s.axis(0).encoderCommand, s.axis(1).encoderCommand};
            s.must("StartHome(0)", [&] { return s.core.home->StartHome(0); });
            const double at[2] = {200, slave_switch};
            bool on[2] = {}, began = false;
            s.until("home done or home error", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                began = began || !a.homeDone;
                if (began && (a.homeDone || a.homeError != HomeError::NoError) && (x.axesStatus[1].homeDone || x.axesStatus[1].homeError != HomeError::NoError)) return true;
                for (int i : {0, 1}) {
                    const int e = x.axesStatus[i].encoderCommand - origin[i];
                    if (on[i] || e < at[i]) continue;
                    on[i] = true;
                    check(simu->SetHomeSwitch(i, 1), "SetHomeSwitch");
                    s.events.emplace(x.cycleCounter[0], "home switch of axis " + std::to_string(i) + " at " + std::to_string(e));
                }
                return false;
            });
            std::this_thread::sleep_for(50ms);
            s.settle();
            const auto report = [&] { for (int i : {0, 1}) {
                const auto a = s.axis(i);
                s.note("axis " + std::to_string(i) + ": position " + num(a.posCmd) + " encoder " + std::to_string(a.encoderCommand - origin[i]) +
                       " homeDone=" + std::to_string(a.homeDone) + " opState " + std::to_string(int(a.opState)));
            } };
            report();
            s.must("StartPos(0, 100)", [&] { return s.start(0, 100, trapezoid(500, 5000)); });
            apply();
            s.until_idle();
            s.settle();
            report();
        };
    };
    m["gantry-same"] = {2, gantry(200, true, false)};
    m["gantry-each"] = {2, gantry(210, true, false)};
    m["gantry-master-only"] = {2, gantry(210, false, false)};
    m["gantry-retain"] = {2, gantry(210, true, true)};

    // --- Sample distance of the lookahead path: one corner ---
    const auto sampled = [](double sample) {
        return [=](S& s) {
            auto* a = s.advanced.advMotion;
            check(a->CreatePathIntplLookaheadBuffer(0, 5000), "CreatePathIntplLookaheadBuffer");
            s.defer([&s] {
                s.advanced.advMotion->StopPathIntplLookahead(0);
                std::this_thread::sleep_for(20ms);
                s.advanced.advMotion->ClearPathIntplLookahead(0);
                check(s.advanced.advMotion->FreePathIntplLookaheadBuffer(0), "FreePathIntplLookaheadBuffer");
            });
            AdvMotion::PathIntplLookaheadConfiguration f;
            f.axisCount = 2;
            f.axis[0] = 0;
            f.axis[1] = 1;
            f.compositeVel = speed;
            f.compositeAcc = accel;
            f.sampleDistance = sample;
            f.stopOnEmptyBuffer = true;
            check(a->SetPathIntplLookaheadConfiguration(0, &f), "SetPathIntplLookaheadConfiguration");
            auto c = std::make_unique<AdvMotion::PathIntplLookaheadCommand>();
            const double x[] = {300, 300, 600}, y[] = {0, 300, 300};
            c->numPoints = 3;
            for (int i = 0; i < 3; ++i) {
                c->point[i].type = AdvMotion::PathIntplLookaheadSegmentType::Linear;
                auto& l = c->point[i].data.linear;
                l.axisCount = 2;
                l.axis[0] = 0;
                l.axis[1] = 1;
                l.target[0] = x[i];
                l.target[1] = y[i];
            }
            check(a->AddPathIntplLookaheadCommand(0, c.get()), "AddPathIntplLookaheadCommand");
            AdvMotion::PathIntplLookaheadStatus st;
            check(a->GetPathIntplLookaheadStatus(0, &st), "GetPathIntplLookaheadStatus");
            s.note("buffer " + std::to_string(st.remainBuffer) + " of " + std::to_string(st.maxBuffer));
            s.must("StartPathIntplLookahead", [&] { return a->StartPathIntplLookahead(0); });
            std::this_thread::sleep_for(50ms);
            s.until("the end of the path", [](const auto& v) { return v.axesStatus[0].posCmd > 599.999; });
        };
    };
    for (int d : {0, 100, 20, 5, 1}) m["sampledist-" + std::to_string(d)] = {2, sampled(d)};

    // --- E-CAM whose slave is a single-turn axis ---
    const auto turn = [](bool single, bool middle) {
        return [=](S& s) {
            if (single) check(s.core.config->SetSingleTurn(1, true, 360), "SetSingleTurn");
            apply();
            s.start(1, 300);
            std::this_thread::sleep_for(20ms);
            s.until_idle(1);
            s.settle();
            auto master = std::make_unique<AdvSync::ECAMMasterData>();
            auto slave = std::make_unique<AdvSync::ECAMSlaveData>();
            master->axis = 0;
            slave->masterChannel = 0;
            slave->axisSelection.axisCount = 1;
            slave->axisSelection.axis[0] = 1;
            slave->option.type = AdvSync::ECAMType::Normal;
            // From 300 to 60: 240 backward, or 120 forward across 360.
            const std::vector<std::array<double, 2>> table = middle ? std::vector<std::array<double, 2>>{{0, 300}, {200, 180}, {400, 60}}
                                                                    : std::vector<std::array<double, 2>>{{0, 300}, {400, 60}};
            master->numPoints = slave->numPoints = static_cast<unsigned>(table.size());
            for (std::size_t i = 0; i < table.size(); ++i) {
                master->pos[i] = table[i][0];
                slave->pos[i] = table[i][1];
            }
            check(s.advanced.advSync->SetECAMMaster(0, master.get()), "SetECAMMaster");
            check(s.advanced.advSync->SetECAMSlave(0, slave.get()), "SetECAMSlave");
            s.note("start: slave " + num(s.axis(1).posCmd));
            s.must("StartECAM", [&] { return s.advanced.advSync->StartECAM(0); });
            std::this_thread::sleep_for(20ms);
            s.start(0, 400, trapezoid(500, 5000));
            std::this_thread::sleep_for(20ms);
            s.settle();
            s.call("StopECAM", [&] { return s.advanced.advSync->StopECAM(0); });
        };
    };
    m["camturn-linear"] = {2, turn(false, false)};
    m["camturn-single"] = {2, turn(true, false)};
    m["camturn-single-middle"] = {2, turn(true, true)};

    // --- Near limit at 500 (slow deceleration) and external limit at 600 (fast deceleration), both input bits ---
    const auto limits = [](double velocity, bool near_on, bool external_on) {
        return [=](S& s) {
            auto simu = simulator(s);
            Config::LimitParam l;
            check(s.core.config->GetLimitParam(0, &l), "GetLimitParam");
            l.nearLSType = near_on ? LimitSwitchType::SlowDec : LimitSwitchType::None;
            l.externalLSType = external_on ? LimitSwitchType::Dec : LimitSwitchType::None;
            l.nearPositiveLSByte = l.externalPositiveLSByte = l.nearNegativeLSByte = l.externalNegativeLSByte = 0;
            l.nearPositiveLSBit = 0;
            l.externalPositiveLSBit = 1;
            l.nearNegativeLSBit = 2;
            l.externalNegativeLSBit = 3;
            l.lsSlowDec = 5000;
            l.lsDec = 50000;
            check(s.core.config->SetLimitParam(0, &l), "SetLimitParam");
            apply();
            s.start(0, 2000, trapezoid(velocity, 20000));
            bool on[2] = {};
            s.until("idle", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                for (int i : {0, 1}) {
                    if (on[i] || a.posCmd < 500 + 100 * i) continue;
                    on[i] = true;
                    check(simu->SetInBit(0, i, 1), "SetInBit");
                    s.events.emplace(x.cycleCounter[0], std::string(i ? "external" : "near") + " input on at " + num(a.posCmd));
                }
                return a.posCmd > 400 && a.opState == OperationState::Idle;
            });
            const auto a = s.axis(0);
            s.note("stopped at " + num(a.posCmd) + ", near " + std::to_string(a.nearPositiveLS) + ", external " + std::to_string(a.externalPositiveLS));
            s.call("StartPos(2000) at the limit", [&] { return s.start(0, 2000); });
            std::this_thread::sleep_for(50ms);
            s.settle();
            s.call("StartPos(0) at the limit", [&] { return s.start(0, 0); });
            std::this_thread::sleep_for(20ms);
        };
    };
    m["twolimit-v800"] = {1, limits(800, true, true)};
    m["twolimit-v1500"] = {1, limits(1500, true, true)};
    m["twolimit-v1500-near"] = {1, limits(1500, true, false)};
    m["twolimit-v1500-external"] = {1, limits(1500, false, true)};
}
static Register registered(add_practical);
