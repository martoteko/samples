#include "harness.hpp"

#include <CompensationApi.h>
#include <SimuApi.h>

#include <cstdio>

#pragma comment(lib, "SimuApi.lib")

// Experiments that change what a position value means: preset positions, gear ratio, polarity, homing, compensation.
namespace {
using S = Session;
using LimitSwitchType = Config::LimitSwitchType;
using HomeType = Config::HomeType;

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}

// Let a setting reach the engine before the next command.
void apply() { std::this_thread::sleep_for(5ms); }
void rest(S& s) {
    apply();
    s.until_idle(0);
    s.settle();
}

// Notes the position together with the encoder command, relative to the start of the experiment.
struct Encoder {
    S& s;
    int axis;
    int origin;
    explicit Encoder(S& session, int i = 0) : s(session), axis(i), origin(session.axis(i).encoderCommand) {}
    void note(const std::string& label) const {
        const auto a = s.axis(axis);
        s.note(label + ": position " + num(a.posCmd) + ", encoder " + std::to_string(a.encoderCommand - origin) +
               ", homeDone " + std::to_string(a.homeDone));
    }
};

void set_home_done(S& s) {
    const bool original = s.axis(0).homeDone;
    s.defer([&s, original] { s.core.home->SetHomeDone(0, original); });
    check(s.core.home->SetHomeDone(0, true), "SetHomeDone");
    apply();
}
void set_limits(S& s, const std::function<void(Config::LimitParam&)>& edit) {
    Config::LimitParam p;
    check(s.core.config->GetLimitParam(0, &p), "GetLimitParam");
    p.lsDec = accel;
    edit(p);
    check(s.core.config->SetLimitParam(0, &p), "SetLimitParam");
    apply();
}
void soft_limit(S& s, double negative, double positive) {
    set_limits(s, [=](auto& p) {
        p.softLimitType = LimitSwitchType::Dec;
        p.softLimitNegativePos = negative;
        p.softLimitPositivePos = positive;
    });
    set_home_done(s);
}

// Turn axis 0 into a 360-count rotary axis. reset() restores the parameters.
void single_turn(S& s, bool shortest = true) {
    Config::MotionParam p;
    check(s.core.config->GetMotionParam(0, &p), "GetMotionParam");
    p.singleTurnReduceToHalfTurn = shortest;
    check(s.core.config->SetMotionParam(0, &p), "SetMotionParam");
    check(s.core.config->SetSingleTurn(0, true, 360), "SetSingleTurn");
    apply();
}

// A second memory log for the position after compensation, which the CSV does not contain.
class CompensatedLog {
public:
    explicit CompensatedLog(S& s) : s_(s) {
        const int selected[] = {0};
        AxisSelection axes(1, selected);
        MemoryLogOptions options;
        s_.defer([&s] {
            s.log.StopMemoryLog(1);
            std::this_thread::sleep_for(20ms);
            s.log.CloseMemoryLogBuffer(1);
        });
        check(s_.log.OpenMemoryLogBuffer(1), "OpenMemoryLogBuffer(1)");
        check(s_.log.SetMemoryLog(1, &axes, &options), "SetMemoryLog(1)");
        check(s_.log.StartMemoryLog(1), "StartMemoryLog(1)");
        reader_ = std::thread([this] {
            auto data = std::make_unique<MemoryLogData>();
            for (bool last = false; !last;) {
                last = stop_;
                do {
                    error_ = s_.log.GetMemoryLogData(1, data.get());
                    if (error_) return;
                    overflow_ = overflow_ || data->overflowFlag;
                    frames_.insert(frames_.end(), data->logData, data->logData + data->count);
                } while (data->count == constants::maxMemLogDataSize);
                std::this_thread::sleep_for(10ms);
            }
        });
        std::this_thread::sleep_for(30ms);
    }
    ~CompensatedLog() { stop(); }

    // Report every cycle that the filter selects from (previous, current).
    using Filter = std::function<bool(const MemoryLogAxisData&, const MemoryLogAxisData&)>;
    void report(const Filter& select) {
        rest(s_);
        stop();
        check(error_, "GetMemoryLogData(1)");
        if (overflow_) throw std::runtime_error("Compensation log overflow");
        for (std::size_t i = 1; i < frames_.size(); ++i) {
            const auto& a = frames_[i - 1].logAxisData[0];
            const auto& b = frames_[i].logAxisData[0];
            if (!select(a, b)) continue;
            s_.events.emplace(frames_[i].cycleCounter, "read output " + num(b.compCommandPos) + ", offset " +
                num(b.compCommandPos - b.commandPos) + ", step " + num(b.compCommandPos - a.compCommandPos));
        }
    }

private:
    void stop() {
        stop_ = true;
        if (reader_.joinable()) reader_.join();
    }
    S& s_;
    std::vector<MemoryLogDatas> frames_;
    std::atomic<bool> stop_{false};
    std::thread reader_;
    int error_ = 0;
    bool overflow_ = false;
};

double offset(const MemoryLogAxisData& a) { return a.compCommandPos - a.commandPos; }

// Records each change of the homing state while the experiment runs.
class HomeWatch {
public:
    explicit HomeWatch(S& s) : s_(s) {
        thread_ = std::thread([this] {
            std::string last;
            while (!stop_) {
                CoreMotionStatus x;
                if (s_.core.GetStatus(&x)) return;
                const auto& a = x.axesStatus[0];
                const auto now = "homeState " + std::to_string(int(a.homeState)) + ", homeDone " + std::to_string(a.homeDone);
                if (now != last) events_.emplace(x.cycleCounter[0], "read " + now + ", position " + num(a.posCmd));
                last = now;
                std::this_thread::yield();
            }
        });
    }
    ~HomeWatch() { stop(); }
    void finish() {
        stop();
        for (const auto& [cycle, text] : events_) {
            std::cout << "  " << text << '\n';
            s_.events.emplace(cycle, text);
        }
    }

private:
    void stop() {
        stop_ = true;
        if (thread_.joinable()) thread_.join();
    }
    S& s_;
    std::atomic<bool> stop_{false};
    std::multimap<long long, std::string> events_;
    std::thread thread_;
};
}

static void add_coordinates(Catalog& m) {
    // --- SetCommandPos ---
    const auto set_position = [](S& s, int i, double p) {
        return s.call("SetCommandPos(axis" + std::to_string(i) + "," + num(p) + ")", [&] { return s.core.home->SetCommandPos(i, p); });
    };
    m["setpos-moving"] = {1, [=](S& s) {
        Encoder e(s);
        s.start(0, 1000);
        s.until_pos(400);
        set_position(s, 0, 0);
        rest(s);
        e.note("end");
    }};
    m["setpos-paused"] = {1, [=](S& s) {
        Encoder e(s);
        s.start(0, 1000);
        s.until_pos(400);
        s.must("Pause", [&] { return s.core.motion->Pause(0); });
        s.settle();
        set_position(s, 0, 0);
        s.must("Resume", [&] { return s.core.motion->Resume(0); });
        rest(s);
        e.note("end");
    }};
    m["setpos-idle"] = {1, [=](S& s) {
        Encoder e(s);
        s.start(0, 400);
        rest(s);
        e.note("before");
        set_position(s, 0, 0);
        apply();
        e.note("after");
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        rest(s);
        e.note("end");
    }};
    m["setpos-slave"] = {2, [=](S& s) {
        check(s.core.sync->SetSyncMasterSlave(0, 1), "SetSyncMasterSlave");
        apply();
        Encoder e(s, 1);
        s.start(0, 1000);
        s.until_pos(400);
        set_position(s, 1, 0);
        rest(s);
        e.note("end axis1");
    }};

    // --- Software limit at 500 and a preset position ---
    const auto limited = [=](double preset) {
        return [=](S& s) {
            soft_limit(s, -500, 500);
            Encoder e(s);
            if (preset) set_position(s, 0, preset);
            apply();
            e.note("start");
            s.call("StartPos(1000)", [&] { return s.start(0, 1000); });
            rest(s);
            e.note("rest");
            s.call("StartPos(0)", [&] { return s.start(0, 0); });
            rest(s);
            e.note("back");
        };
    };
    m["presetlimit-0"] = {1, limited(0)};
    m["presetlimit-300"] = {1, limited(300)};
    m["presetlimit-700"] = {1, limited(700)};

    // --- Single turn axis ---
    const auto rotary = trapezoid(200, 2000);
    const auto turn = [=](double from, double to, bool shortest) {
        return [=](S& s) {
            single_turn(s, shortest);
            if (from != 0) {
                Motion::PosCommand c(0, from, rotary);
                check(s.core.motion->StartMov(&c), "StartMov");
            }
            rest(s);
            Encoder e(s);
            e.note("start");
            s.must("StartPos(" + num(to) + ")", [&] { return s.start(0, to, rotary); });
            rest(s);
            e.note("end");
        };
    };
    m["turn-350to10"] = {1, turn(350, 10, true)};
    m["turn-350to10-linear"] = {1, turn(350, 10, false)};
    m["turn-0to179"] = {1, turn(0, 179, true)};
    m["turn-0to180"] = {1, turn(0, 180, true)};
    m["turn-0to181"] = {1, turn(0, 181, true)};
    m["turn-180to0"] = {1, turn(180, 0, true)};
    m["turn-10to370"] = {1, turn(10, 370, true)};
    const auto turn_jog = [=](double target) {
        return [=](S& s) {
            single_turn(s);
            Encoder e(s);
            s.jog(200, 2000);
            s.until("200", [](const auto& x) { return x.axesStatus[0].posCmd >= 200 && x.axesStatus[0].posCmd < 300; });
            s.must("StopJogAtPos(" + num(target) + ")", [&] {
                Motion::PosCommand c(0, target, rotary);
                return s.core.motion->StopJogAtPos(&c);
            });
            rest(s);
            e.note("end");
        };
    };
    m["turnjog-350"] = {1, turn_jog(350)};
    m["turnjog-205"] = {1, turn_jog(205)};
    m["turnjog-100"] = {1, turn_jog(100)};
    m["turnjog-810"] = {1, turn_jog(810)};

    // --- Gear ratio ---
    const auto gear = [](S& s, double n) {
        s.must("SetGearRatio(" + num(n) + "/1)", [&] { return s.core.config->SetGearRatio(0, n, 1); });
        apply();
    };
    m["gear-idle"] = {1, [=](S& s) {
        set_home_done(s);
        Encoder e(s);
        s.start(0, 500);
        rest(s);
        e.note("ratio 1");
        gear(s, 2);
        e.note("ratio 2");
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        rest(s);
        e.note("end");
    }};
    m["gear-moving"] = {1, [=](S& s) {
        set_home_done(s);
        Encoder e(s);
        s.start(0, 1000);
        s.until_pos(400);
        gear(s, 2);
        rest(s);
        e.note("end");
    }};

    // --- Axis polarity ---
    const auto reverse = [](S& s) {
        s.must("SetAxisPolarity(-1)", [&] { return s.core.config->SetAxisPolarity(0, -1); });
        apply();
    };
    m["polarity-soft"] = {1, [=](S& s) {
        soft_limit(s, -500, 500);
        Encoder e(s);
        e.note("before");
        reverse(s);
        e.note("after");
        s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
        rest(s);
        e.note("end");
    }};
    // The simulated limit switch turns on at position 400 of a move in the positive direction.
    const auto limit_switch = [=](bool positive, bool swap) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] {
                simu->SetLimitSwitchPositive(0, 0);
                simu->SetLimitSwitchNegative(0, 0);
                apply();
                simu->ClearLimitSwitchPositive(0);
                simu->ClearLimitSwitchNegative(0);
                apply();
            });
            set_limits(s, [=](auto& p) {
                p.lsType = LimitSwitchType::Dec;
                if (swap) p.lsDirection = Config::LimitSwitchDirection::Reverse;
            });
            Encoder e(s);
            reverse(s);
            s.must("StartPos(1000)", [&] { return s.start(0, 1000); });
            s.until_pos(400);
            if (positive) s.must("SetLimitSwitchPositive(1)", [&] { return simu->SetLimitSwitchPositive(0, 1); });
            else s.must("SetLimitSwitchNegative(1)", [&] { return simu->SetLimitSwitchNegative(0, 1); });
            rest(s);
            e.note("end");
        };
    };
    m["polarity-ls-positive"] = {1, limit_switch(true, false)};
    m["polarity-ls-negative"] = {1, limit_switch(false, false)};
    m["polarity-ls-swapped"] = {1, limit_switch(false, true)};

    // --- Homing with a simulated home switch ---
    // stop: 0 = let homing finish, 1 = stop while searching, 2 = stop while moving to the home position.
    const auto home = [](HomeType::T type, double shift, int stop) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] {
                simu->SetHomeSwitch(0, 0);
                apply();
                simu->ClearHomeSwitch(0);
                apply();
            });
            set_home_done(s);
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = type;
            p.homingVelocitySlow = p.homingVelocityFast = 500;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 5000;
            p.homeShiftVelocity = 200;
            p.homeShiftAcc = p.homeShiftDec = 2000;
            p.homeShiftDistance = shift;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            s.start(0, 200);
            rest(s);
            Encoder e(s);
            HomeWatch watch(s);
            std::this_thread::sleep_for(20ms);
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            const auto halt = [&] { s.must("Stop", [&] { return s.core.motion->Stop(0); }); };
            if (type == HomeType::HS) {
                s.until_pos(300);
                if (stop == 1) halt();
                else s.must("SetHomeSwitch(1)", [&] { return simu->SetHomeSwitch(0, 1); });
            }
            if (stop == 2) {
                s.until("home shift", [](const auto& x) {
                    const auto& a = x.axesStatus[0];
                    return a.homeState == HomeState::HomeShift && a.posCmd > 360;
                });
                halt();
            }
            rest(s);
            std::this_thread::sleep_for(20ms);
            watch.finish();
            e.note("end");
        };
    };
    m["homing-shift0"] = {1, home(HomeType::HS, 0, 0)};
    m["homing-shift100"] = {1, home(HomeType::HS, 100, 0)};
    m["homing-current"] = {1, home(HomeType::CurrentPos, 0, 0)};
    m["homing-stop-search"] = {1, home(HomeType::HS, 100, 1)};
    m["homing-stop-shift"] = {1, home(HomeType::HS, 100, 2)};

    // --- Homing with a home switch that is on between 100 and 300 ---
    const auto dog = [](HomeType::T type, double start, double max_reverse = 0) {
        return [=](S& s) {
            auto simu = std::make_shared<simuApi::Simu>(&s.api);
            s.defer([simu] {
                simu->SetHomeSwitch(0, 0);
                apply();
                simu->ClearHomeSwitch(0);
                apply();
            });
            set_home_done(s);
            Config::HomeParam p;
            check(s.core.config->GetHomeParam(0, &p), "GetHomeParam");
            p.homeType = type;
            p.homingVelocitySlow = p.homingVelocityFast = p.homeShiftVelocity = 200;
            p.homingVelocitySlowAcc = p.homingVelocitySlowDec = p.homingVelocityFastAcc = p.homingVelocityFastDec = 5000;
            p.homeShiftAcc = p.homeShiftDec = 5000;
            p.homingReverseDistance = 20;
            p.maxHSOnAtStartReverseDistance = max_reverse;  // 0 = no limit
            p.homeShiftDistance = 0;
            check(s.core.config->SetHomeParam(0, &p), "SetHomeParam");
            s.start(0, start);
            rest(s);
            const auto on = [](double x) { return x >= 100 && x < 300; };
            check(simu->SetHomeSwitch(0, on(start)), "SetHomeSwitch");
            std::this_thread::sleep_for(20ms);
            Encoder e(s);
            HomeWatch watch(s);
            std::this_thread::sleep_for(20ms);
            s.must("StartHome", [&] { return s.core.home->StartHome(0); });
            // The application plays the part of the sensor, so the switch follows the axis about a cycle late.
            bool last = on(start), began = false;
            s.until("home done or home error", [&](const auto& x) {
                const auto& a = x.axesStatus[0];
                began = began || !a.homeDone;  // HomeDone stays true for a moment after the call.
                if (began && (a.homeDone || a.homeError != HomeError::NoError)) return true;
                if (on(a.posCmd) != last) {
                    last = !last;
                    check(simu->SetHomeSwitch(0, last), "SetHomeSwitch");
                    s.events.emplace(x.cycleCounter[0], "home switch " + std::to_string(last) + " at " + num(a.posCmd));
                }
                return false;
            });
            rest(s);
            std::this_thread::sleep_for(20ms);
            watch.finish();
            e.note("end");
            s.note("homeError=" + std::to_string(int(s.axis(0).homeError)));
        };
    };
    m["homedog-hs-from-off"] = {1, dog(HomeType::HS, 0)};
    m["homedog-hs-from-on"] = {1, dog(HomeType::HS, 200)};
    m["homedog-hsoff-from-off"] = {1, dog(HomeType::HSOff, 0)};
    m["homedog-hsoff-from-on"] = {1, dog(HomeType::HSOff, 200)};
    m["homedog-hsoff-limited"] = {1, dog(HomeType::HSOff, 200, 50)};

    // --- Backlash compensation of 5 on a 0 -> 300 -> 0 move ---
    const auto backlash = [](double low, double high, double distance) {
        return [=](S& s) {
            auto compensation = std::make_shared<Compensation>(&s.api);
            BacklashCompensationData data;
            data.enable = 1;
            data.offsetDirection = 1;
            data.backlashLow = low;
            data.backlashHigh = high;
            data.distanceLow = 0;
            data.distanceHigh = distance;
            s.defer([compensation] {
                compensation->DisableBacklashCompensation(0);
                apply();
            });
            CompensatedLog log(s);
            s.must("SetBacklashCompensation", [&] { return compensation->SetBacklashCompensation(0, &data); });
            apply();
            s.start(0, 300);
            rest(s);
            s.start(0, 0);
            // The offset is reported when it starts to change, passes a whole unit, or stops changing.
            log.report([](const auto& a, const auto& b) {
                return std::floor(offset(a) + 1e-6) != std::floor(offset(b) + 1e-6);
            });
        };
    };
    m["backlash-step"] = {1, backlash(5, 5, 0)};
    m["backlash-slope"] = {1, backlash(0, 5, 50)};

    // --- Pitch error compensation: a constant offset of 10 enabled at 300 and disabled at 700 ---
    const auto pitch = [](double velocity, bool prevent, bool stopped) {
        return [=](S& s) {
            auto compensation = std::make_shared<Compensation>(&s.api);
            auto data = std::make_unique<PitchErrorCompensationData>();
            data->enable = 0;
            data->pitchInterval = 100;
            data->pitchCount = 11;
            for (int i = 0; i < data->pitchCount; ++i) data->pitchCompensationValue[i] = 10;
            data->options.catchUpVelocity = velocity;
            data->options.catchUpAcc = velocity * 10;
            data->options.preventCatchUpMotion = prevent;
            s.defer([compensation] {
                compensation->DisablePitchErrorCompensation(0);
                apply();
            });
            CompensatedLog log(s);
            check(compensation->SetPitchErrorCompensation(0, data.get()), "SetPitchErrorCompensation");
            apply();
            const auto enable = [&] { s.must("EnablePitchErrorCompensation", [&] { return compensation->EnablePitchErrorCompensation(0); }); };
            const auto disable = [&] { s.must("DisablePitchErrorCompensation", [&] { return compensation->DisablePitchErrorCompensation(0); }); };
            if (stopped) {
                s.start(0, 300);
                rest(s);
                enable();
                rest(s);
                s.must("StartPos(700)", [&] { return s.start(0, 700); });
                rest(s);
                disable();
            } else {
                s.start(0, 1000);
                s.until_pos(300);
                enable();
                s.until_pos(700);
                disable();
            }
            log.report([](const auto& a, const auto& b) {
                const double step = b.compCommandPos - a.compCommandPos;
                return std::abs(step) > 1.5 || step < -0.5 || std::abs(b.commandPos - a.commandPos) > 1.5 ||
                       (offset(a) < 9.9999 && offset(b) >= 9.9999) || (offset(a) < 1e-9 && offset(b) >= 1e-9);
            });
            s.note("end: position " + num(s.axis(0).posCmd));
        };
    };
    m["pitch-instant"] = {1, pitch(0, false, false)};
    m["pitch-catchup"] = {1, pitch(100, false, false)};
    m["pitch-prevent"] = {1, pitch(0, true, false)};
    m["pitch-prevent-stopped"] = {1, pitch(0, true, true)};
}
static Register registered(add_coordinates);
