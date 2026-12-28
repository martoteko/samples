#include "wmx3lv.h"
#include "wmx3c.h"
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <thread>

static_assert(sizeof(int) == 4 && sizeof(double) == 8);
namespace {
constexpr int bad = -101, wrong_state = -102, busy = -103, internal = -104;
constexpr unsigned axis = 1;
enum class Op { connect, on, off, home, move, stop, sample, close };
enum State { Off, On, Homing, Ready, Moving, Stopping };

struct Request {
    Op op;
    const char *path = nullptr;
    double distance = 0, speed = 0;
    int state = Off;
    double position = 0, velocity = 0;
};

// Constructed and used exclusively by the SDK thread.
struct Device {
    wmx3c_device *d = nullptr;
    bool communication = false, owns_servo = false;
    State state = Off;
    double target = 0;

    int release() {
        int first = 0;
        auto keep = [&](int rc) { if (!first) first = rc; };
        if (owns_servo) {
            keep(wmx3c_stop(d, axis));
            keep(wmx3c_wait(d, axis, 5000));
            keep(wmx3c_set_servo(d, axis, 0, 5000));
        }
        if (communication) keep(wmx3c_stop_communication(d, 10000));
        if (d) keep(wmx3c_close(d));
        return first;
    }

    int execute(Request &r) {
        if (r.op == Op::close) return release();
        if (r.op == Op::connect) {
            if (wmx3c_abi_version() != 1) return internal;
            int rc = wmx3c_open(r.path, 0, 10000, &d);
            if (rc) return rc;
            wmx3c_status status{};
            rc = wmx3c_get_status(d, &status, nullptr, 0, nullptr);
            if (rc) return rc;
            if (status.engine_state == WMX3C_ENGINE_COMMUNICATING) return busy;
            communication = true;
            rc = wmx3c_start_communication(d, 10000);
            if (rc) return rc;
        }
        if (r.op == Op::stop) {
            if (!owns_servo) return wrong_state;
            const int rc = wmx3c_stop(d, axis);
            if (!rc) state = Stopping;
            return rc;
        }
        wmx3c_status status{};
        wmx3c_axis_status s{};
        int rc = wmx3c_get_status(d, &status, &axis, 1, &s);
        if (rc) return rc;
        if (status.engine_state != WMX3C_ENGINE_COMMUNICATING || status.emergency_stop ||
            s.amp_alarm || s.following_error_alarm || s.encoder_delta_overflow_alarm ||
            bool(s.servo_on) != owns_servo) return wrong_state;
        const bool idle = s.op_state == WMX3C_AXIS_IDLE;
        switch (r.op) {
        case Op::connect: return idle ? 0 : busy;
        case Op::on:
            if (!idle || state != Off) return wrong_state;
            owns_servo = true; // also clean up an ambiguous enable timeout
            rc = wmx3c_set_servo(d, axis, 1, 5000);
            if (!rc) state = On;
            return rc;
        case Op::off:
            if (!idle || (state != Ready && state != On)) return wrong_state;
            rc = wmx3c_set_servo(d, axis, 0, 5000);
            if (!rc) { state = Off; owns_servo = false; }
            return rc;
        case Op::home:
            if (!idle || state != On) return wrong_state;
            rc = wmx3c_home(d, axis);
            if (!rc) state = Homing;
            return rc;
        case Op::move: {
            if (!idle || state != Ready || !s.home_done || s.home_error) return wrong_state;
            target = s.command_position + r.distance;
            if (std::abs(target) > 200) return bad;
            const wmx3c_profile profile{r.speed, 10000, 10000};
            rc = wmx3c_move_relative(d, axis, r.distance, &profile);
            if (!rc) state = Moving;
            return rc;
        }
        case Op::sample:
            if (state == Homing && s.home_error) return wrong_state;
            if (state == Homing && idle && s.home_done) state = Ready;
            if (state == Moving && idle && std::abs(s.command_position - target) < 1e-6)
                state = Ready;
            if (state == Stopping && idle) state = On;
            r.state = state;
            r.position = s.actual_position;
            r.velocity = s.actual_velocity;
            return 0;
        default: return internal;
        }
    }
};

// Synchronous, single-slot dispatch. No LabVIEW pointer survives a call.
struct Worker {
    std::mutex mutex;
    std::condition_variable wake;
    Request *pending = nullptr;
    int result = 0;
    std::thread thread;

    void run() {
        Device device;
        for (;;) {
            std::unique_lock<std::mutex> lock(mutex);
            wake.wait(lock, [&] { return pending != nullptr; });
            result = device.execute(*pending);
            const bool done = pending->op == Op::close ||
                (pending->op == Op::connect && result);
            if (done && pending->op == Op::connect) device.release();
            pending = nullptr;
            wake.notify_all();
            if (done) return;
        }
    }
    int call(Request &r) {
        std::unique_lock<std::mutex> lock(mutex);
        pending = &r;
        wake.notify_all();
        wake.wait(lock, [&] { return !pending; });
        return result;
    }
};

std::mutex gate;
Worker *worker = nullptr;
int token = 0;
int dispatch(int session, Request r, int *state = nullptr, double *pos = nullptr,
             double *vel = nullptr) {
    std::lock_guard<std::mutex> lock(gate);
    if (!worker || session != token) return wrong_state;
    const int rc = worker->call(r);
    if (r.op == Op::close) {
        worker->thread.join();
        delete worker;
        worker = nullptr;
    } else if (!rc && r.op == Op::sample) {
        *state = r.state;
        *pos = r.position;
        *vel = r.velocity;
    }
    return rc;
}
}

int lv_connect(const char *path, int *out) {
    if (!path || !*path || !out) return bad;
    std::lock_guard<std::mutex> lock(gate);
    if (worker) return busy;
    try {
        worker = new Worker;
        worker->thread = std::thread(&Worker::run, worker);
    } catch (...) {
        delete worker;
        worker = nullptr;
        return internal;
    }
    Request r{Op::connect, path};
    const int rc = worker->call(r);
    if (rc) {
        worker->thread.join();
        delete worker;
        worker = nullptr;
        return rc;
    }
    token = token == std::numeric_limits<int>::max() ? 1 : token + 1;
    *out = token;
    return 0;
}
int lv_servo(int id, int on) {
    if (on != 0 && on != 1) return bad;
    return dispatch(id, {on ? Op::on : Op::off});
}
int lv_home(int id) { return dispatch(id, {Op::home}); }
int lv_move(int id, double distance, double speed) {
    if (!std::isfinite(distance) || !distance || std::abs(distance) > 200 ||
        !std::isfinite(speed) || speed <= 0 || speed > 1000) return bad;
    return dispatch(id, {Op::move, nullptr, distance, speed});
}
int lv_stop(int id) { return dispatch(id, {Op::stop}); }
int lv_sample(int id, int *state, double *pos, double *vel) {
    if (!state || !pos || !vel) return bad;
    return dispatch(id, {Op::sample}, state, pos, vel);
}
int lv_close(int id) { return dispatch(id, {Op::close}); }
