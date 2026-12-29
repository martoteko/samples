// Shared recording harness: one Simulation session, many short experiments.
#pragma once
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif
#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <AdvancedMotionApi.h>
#include <ApiBufferApi.h>
#include <EventApi.h>
#include <IOApi.h>
#include <LogApi.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;

#ifndef _WIN32
inline void Sleep(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
#endif

constexpr int axis_count = 3;
constexpr unsigned channel = 0;
constexpr unsigned timeout_ms = 5000;
constexpr double speed = 1000;
constexpr double accel = 10000;

inline void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

inline Profile trapezoid(double v = speed, double a = accel, double d = 0) {
    return Profile::SetupTrapezoidal(v, a, d > 0 ? d : a);
}

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    AdvancedMotion advanced{&api};
    ApiBuffer buffer{&api};
    EventControl events_api{&api};
    IO io{&api};
    Log log{&api};

    // Results of the current experiment.
    std::vector<MemoryLogDatas> frames;
    std::multimap<long long, std::string> events;
    double cycle_ms = 0;
    std::filesystem::path engine_directory;  // As passed to CreateDevice, for experiments that need another connection.

    ~Session();
    void open(const std::filesystem::path& sdk);
    void reset();       // Restore every setting and return all axes to 0.
    void record(const std::function<void(Session&)>& experiment, bool log_input);
    void write(const std::filesystem::path& output, int axes, bool log_input, bool motor) const;

    CoreMotionStatus status() {
        CoreMotionStatus s;
        check(core.GetStatus(&s), "GetStatus");
        return s;
    }
    CoreMotionAxisStatus axis(int i) { return status().axesStatus[i]; }

    // Call an API and mark the cycles read just before and just after it.
    int call(const std::string& name, const std::function<int()>& api_call);
    void must(const std::string& name, const std::function<int()>& api_call) { check(call(name, api_call), name); }
    void note(const std::string& text);
    // Undo a setting that reset() does not know about. Runs once, last added first.
    void defer(std::function<void()> undo) { deferred_.push_back(std::move(undo)); }

    void until(const std::string& what, const std::function<bool(const CoreMotionStatus&)>& ready);
    void until_pos(double position, int i = 0) {
        until("position", [=](const auto& s) { return s.axesStatus[i].posCmd >= position; });
    }
    void until_idle(int i = 0) {
        until("idle", [=](const auto& s) { return s.axesStatus[i].opState == OperationState::Idle; });
    }
    void settle();

    int start(int i, double target, const Profile& p = trapezoid()) {
        Motion::PosCommand c(i, target, p);
        return core.motion->StartPos(&c);
    }
    int start_after(int i, double target, const Trigger& trigger, const Profile& p = trapezoid()) {
        Motion::PosCommand c(i, target, p);
        c.SetTrigger(trigger);
        return core.motion->StartPos(&c);
    }
    int jog(double v, double a = accel, double d = 0) {
        Motion::JogCommand c(0, trapezoid(v, a, d));
        return core.motion->StartJog(&c);
    }
    int override_vel(double v, int i = 0) {
        Motion::PosCommand c;
        c.axis = i;
        c.profile.velocity = v;
        return core.motion->OverrideVel(&c);
    }
    int override_pos(double target, int i = 0) {
        Motion::PosCommand c;
        c.axis = i;
        c.target = target;
        return core.motion->OverridePos(&c);
    }

private:
    bool opened_ = false, communicating_ = false, recording_ = false, log_open_ = false;
    bool original_home_[axis_count] = {};
    std::unique_ptr<Config::AxisParam> axis_param_;
    std::unique_ptr<Config::SystemParam> system_param_;
    unsigned char original_output_ = 0;
    bool saved_ = false;
    std::vector<std::function<void()>> deferred_;
    std::thread reader_;
    std::atomic<bool> reading_{false};
    std::exception_ptr reader_error_;

    void start_log(bool log_input);
    void stop_log();
};

struct Experiment {
    int axes;
    std::function<void(Session&)> run;
    bool log_input = false;
    // Validate external inputs before the session can start communication.
    std::function<void(const std::filesystem::path&)> prepare = {};
    bool motor = false;  // Also write the velocity and torque feedback of a motor model.
};
using Catalog = std::map<std::string, Experiment>;

// Each source file registers its experiments with one static Register object.
inline std::vector<void (*)(Catalog&)>& registry() {
    static std::vector<void (*)(Catalog&)> functions;
    return functions;
}
struct Register {
    explicit Register(void (*add)(Catalog&)) { registry().push_back(add); }
};
