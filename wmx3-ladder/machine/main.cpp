// The machine application: moves axis 0 when the ladder asks for it through user memory.
// The ladder owns the I/O and the sequence. This side owns communication, the servo and the axis.
//
// Handshake: MOVE_REQ on -> move -> MOVE_DONE on -> MOVE_REQ off -> MOVE_DONE off.
// MOVE_REQ going off before MOVE_DONE stops the axis, and so does a ladder that stops responding.
// If this application dies, an event in the engine stops the axis.
#include "tags.hpp"

#include <CoreMotionApi.h>
#include <EventApi.h>
#include <UserMemoryApi.h>
#include <WMX3Api.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr int axis = 0;
constexpr unsigned timeout_ms = 10000;
constexpr auto poll = 2ms, ladder_timeout = 200ms;
// Checked here whatever the ladder asks for.
constexpr int32_t min_target = 0, max_target = 1000, max_speed = 2000;
constexpr double acceleration = 5000;
// The engine notices a dead application after this time. 1000 ms is the shortest that WMX3 accepts.
constexpr unsigned watchdog_ms = 1000;
constexpr int lost_event = 500;  // Event IDs are 0 to 511.

enum AppError : int32_t { bad_target = -1, bad_speed = -2, ladder_lost = -3, servo_lost = -4, not_in_position = -5 };

std::atomic<bool> quit{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

void check_simulation(WMX3Api& api) {
    ModulesInfoA info;
    check(api.GetModulesInfo(&info), "GetModulesInfo");
    int platforms = 0;
    for (int i = 0; i < info.numOfModule; ++i) {
        if (info.modules[i].type != ModuleType::Platform) continue;
        if (info.modules[i].id != ModuleId::SimuPlatform) throw std::runtime_error("Only Simulation is supported");
        ++platforms;
    }
    if (platforms != 1) throw std::runtime_error("Simulation is not loaded");
}

// A copy of one block. The values are little-endian, like the PCs that WMX3 runs on.
template <unsigned size>
struct Image {
    unsigned char data[size] = {};
    bool get(tags::Bit b) const { return data[b.offset] >> b.bit & 1; }
    void set(tags::Bit b, bool on) {
        data[b.offset] = static_cast<unsigned char>((data[b.offset] & ~(1u << b.bit)) | (unsigned{on} << b.bit));
    }
    int32_t get(tags::Int i) const {
        int32_t value;
        std::memcpy(&value, data + i.offset, sizeof value);
        return value;
    }
    void set(tags::Int i, int32_t value) { std::memcpy(data + i.offset, &value, sizeof value); }
};
namespace to = tags::to_machine;
namespace from = tags::from_machine;
using Request = Image<to::block.size>;
using Status = Image<from::block.size>;

// The first 4 bytes of a block are an update number: odd while writing, even when complete.
// It changes with every update, so it also shows that the other side is running.
class Link {
public:
    explicit Link(UserMemory& memory) : memory(memory) { number = read_number(from::block.at); }

    // Keeps the previous request when the ladder is in the middle of an update.
    void read(Request& request) {
        for (int attempt = 0; attempt < 10; ++attempt) {
            Request copy;
            const uint32_t before = read_number(to::block.at);
            check(memory.GetMBytesEx(to::block.at, sizeof copy.data, copy.data), "GetMBytesEx");
            if (before % 2 != 0 || before != read_number(to::block.at)) continue;
            request = copy;
            // The first number may have been left by a ladder that is no longer running.
            if (seen && before != last) changed = Clock::now();
            seen = true;
            last = before;
            return;
        }
    }
    bool ladder_alive() const { return Clock::now() - changed < ladder_timeout; }

    void write(Status status) {
        write_number(number = (number + 1) | 1);
        check(memory.SetMBytesEx(from::block.at + 4, sizeof status.data - 4, status.data + 4), "SetMBytesEx");
        write_number(++number);
    }

private:
    uint32_t read_number(unsigned at) {
        uint32_t value = 0;
        check(memory.GetMBytesEx(at, 4, reinterpret_cast<unsigned char*>(&value)), "GetMBytesEx");
        return value;
    }
    void write_number(uint32_t value) {
        check(memory.SetMBytesEx(from::block.at, 4, reinterpret_cast<unsigned char*>(&value)), "SetMBytesEx");
    }
    UserMemory& memory;
    uint32_t number = 0, last = 0;
    bool seen = false;
    Clock::time_point changed = Clock::now() - 1h;
};

class Machine {
public:
    Machine(const std::string& sdk, bool take_over) {
        for (int attempt = 1;; ++attempt) {
            const int code = api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, timeout_ms);
            if (code == 0) break;
            if (attempt == 5) check(code, "CreateDevice");
            std::this_thread::sleep_for(1s);
        }
        try {
            check_simulation(api);
            check(core.GetStatus(&status), "GetStatus");
            if (status.engineState == EngineState::Communicating) {
                if (!take_over)
                    throw std::runtime_error("Communication is already running. If a previous run of this application "
                                             "was killed, use --take-over");
                const auto& left = status.axesStatus[axis];
                std::cout << "Taking over. The axis was left at " << left.posCmd
                          << (left.opState == OperationState::Idle ? ", idle" : ", moving") << std::endl;
                events.RemoveEvent(lost_event);
                check(core.motion->Stop(axis), "Stop");
                check(core.motion->Wait(axis, timeout_ms), "Wait");
                check(api.StopCommunication(timeout_ms), "StopCommunication");
            }
            check(api.StartCommunication(timeout_ms), "StartCommunication");
            communicating = true;
            stop_axis_when_this_process_dies();
            check(core.axisControl->SetServoOn(axis, true, timeout_ms), "Servo on");
            check(core.home->StartHome(axis), "StartHome");
            // Wait() can return before homing has begun, so wait for the result instead.
            const auto limit = Clock::now() + std::chrono::milliseconds(timeout_ms);
            do {
                if (Clock::now() > limit) throw std::runtime_error("Homing did not finish");
                std::this_thread::sleep_for(poll);
                check(core.GetStatus(&status), "GetStatus");
            } while (!status.axesStatus[axis].homeDone || status.axesStatus[axis].opState != OperationState::Idle);
        } catch (...) {
            close();
            throw;
        }
    }
    ~Machine() { close(); }

    void run() {
        UserMemory memory(&api);
        Link link(memory);
        Request request;
        while (!quit) {
            link.read(request);
            check(core.GetStatus(&status), "GetStatus");
            const auto& now = status.axesStatus[axis];
            step(request, link.ladder_alive(), now);

            Status reply;
            reply.set(from::READY, state != State::fault && link.ladder_alive() && now.servoOn && !now.ampAlarm);
            reply.set(from::BUSY, state == State::moving || state == State::stopping);
            reply.set(from::MOVE_DONE, state == State::done);
            reply.set(from::MACHINE_ERROR, state == State::fault);
            reply.set(from::ERROR_CODE, error);
            reply.set(from::POSITION, static_cast<int32_t>(std::lround(now.actualPos)));
            link.write(reply);
            std::this_thread::sleep_for(poll);
        }
        // Tell the ladder before leaving. Values in user memory outlive this process.
        link.write(Status{});
    }

private:
    // release: wait for MOVE_REQ to go off, so that an old request never starts a move.
    enum class State { release, ready, moving, stopping, done, fault };

    void stop_axis_when_this_process_dies() {
        int device = 0, id = 0;
        check(api.GetDeviceID(&device), "GetDeviceID");
        EventApiEventInput lost;
        lost.inputFunction = EventApiEventInput::DeviceTimeoutEvent;
        lost.input.deviceTimeoutEvent.deviceId = device;
        CoreMotionEventOutput stop;
        stop.outputFunction = CoreMotionEventOutput::StopSingleAxis;
        stop.output.stopSingleAxis.axis = axis;
        EventOption option;
        option.enable = true;
        check(events.SetEvent(&id, &lost, &stop, lost_event, &option), "SetEvent");
        check(api.SetWatchdog(watchdog_ms), "SetWatchdog");
    }

    void step(const Request& request, bool alive, const CoreMotionAxisStatus& now) {
        const bool asked = alive && request.get(to::MOVE_REQ);
        const bool idle = now.opState == OperationState::Idle;
        if (state != State::fault && (!now.servoOn || now.ampAlarm)) return fail(servo_lost);
        switch (state) {
        case State::release:
            if (alive && !request.get(to::MOVE_REQ)) go(State::ready, "ready");
            break;
        case State::ready:
            if (asked) start(request);
            break;
        case State::moving:
            if (!alive) return fail(ladder_lost);
            if (!asked) {
                check(core.motion->Stop(axis), "Stop");
                go(State::stopping, "request withdrawn, stopping");
            } else if (idle && Clock::now() - started > 20ms) {
                if (std::abs(now.posCmd - target) > 0.001 || !now.inPos) return fail(not_in_position);
                go(State::done, "done");
            }
            break;
        case State::stopping:
            if (idle) go(State::release, "stopped at " + std::to_string(now.posCmd));
            break;
        case State::done:
            if (!asked) go(State::ready, "ready");
            break;
        case State::fault:
            if (alive && request.get(to::MACHINE_RESET) && idle && now.servoOn && !now.ampAlarm) {
                error = 0;
                go(State::release, "reset");
            }
            break;
        }
    }

    void start(const Request& request) {
        target = request.get(to::TARGET);
        const int32_t speed = request.get(to::SPEED);
        if (target < min_target || target > max_target) return fail(bad_target);
        if (speed <= 0 || speed > max_speed) return fail(bad_speed);
        Motion::PosCommand command(axis, target, Profile::SetupTrapezoidal(speed, acceleration, acceleration));
        if (const int code = core.motion->StartPos(&command)) return fail(code);
        started = Clock::now();
        go(State::moving, "move to " + std::to_string(target) + " at " + std::to_string(speed));
    }

    void fail(int32_t code) {
        error = code;
        if (const int result = core.motion->Stop(axis)) std::cerr << "Stop: WMX3 error " << result << std::endl;
        go(State::fault, "fault " + std::to_string(code));
    }

    void go(State next, const std::string& text) {
        state = next;
        const std::chrono::duration<double> time = Clock::now() - begin;
        std::cout << time.count() << " s  " << text << std::endl;
    }

    void close() noexcept {
        try {
            if (communicating) {
                events.RemoveEvent(lost_event);
                core.motion->Stop(axis);
                core.motion->Wait(axis, timeout_ms);
                core.axisControl->SetServoOn(axis, false, timeout_ms);
                api.StopCommunication(timeout_ms);
            }
            // Do not shut down an engine that we did not start communication on.
            api.CloseDevice(communicating);
        } catch (...) {
        }
        communicating = false;
    }

    WMX3Api api;
    CoreMotion core{&api};
    EventControl events{&api};
    CoreMotionStatus status;
    bool communicating = false;
    State state = State::release;
    int32_t error = 0, target = 0;
    Clock::time_point begin = Clock::now(), started;
};

int main(int argc, char** argv) {
#ifdef _WIN32
    std::string sdk = "C:\\Program Files\\SoftServo\\WMX3_37u0";
#else
    std::string sdk = "/opt/wmx3";
#endif
    bool take_over = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--take-over") take_over = true;
        else if (argument.rfind("-", 0) == 0) return std::cerr << "Usage: machine [--take-over] [WMX3 directory]\n", 2;
        else sdk = argument;
    }
    std::signal(SIGINT, [](int) { quit = true; });
    std::signal(SIGTERM, [](int) { quit = true; });
#ifdef SIGBREAK
    std::signal(SIGBREAK, [](int) { quit = true; });  // Windows: Ctrl+Break, also used by check.py.
#endif
    try {
        Machine machine(sdk, take_over);
        std::cout << "Communicating. Waiting for the ladder." << std::endl;
        machine.run();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
