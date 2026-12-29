#include "harness.hpp"

#include <SimuApi.h>
#include <algorithm>
#include <cstring>
#ifndef _WIN32
#include <pthread.h>
#endif

// Experiments with a simple motor and drive connected to simulated axis 0. The Simulation platform copies the commands
// of axis 0 to output bytes 200-210 and takes its feedback from input bytes 200-211. This needs
// motor_model/simu_network.def in place of the file in platform/simu of the WMX3 directory.
namespace {
using S = Session;

struct Motor {
    double response = 60;    // Position loop of the drive, 1/s. The axis lags by about velocity / response.
    double friction = 1;     // Deceleration per velocity, 1/s
    double pulses = 1000;    // Encoder pulses per unit
    static constexpr double accel_per_percent = 200;  // Acceleration per 1 % of torque
    static constexpr double max_percent = 100;        // Torque limit of the drive in position and velocity mode
};

class Plant {
public:
    Plant(S& s, Motor motor) : s_(s), simu_(&s.api), motor_(motor) {
        check(s.core.config->SetGearRatio(0, motor.pulses, 1), "SetGearRatio");  // reset() restores it.
        std::this_thread::sleep_for(30ms);
        // Start where the drive is commanded to be, and call that place 0.
        const double begin = read().position / motor_.pulses;
        write(begin + 100, 0, 0);
        std::this_thread::sleep_for(30ms);
        const double moved = s.axis(0).actualPos;
        write(begin, 0, 0);
        std::this_thread::sleep_for(30ms);
        if (std::abs(moved - s.axis(0).actualPos - 100) > 0.01) {
            throw std::runtime_error("Axis 0 has no motor model: use motor_model/simu_network.def");
        }
        check(s.core.home->SetCommandPos(0, 0), "SetCommandPos");
        start_ = begin;
        thread_ = std::thread([this] { run(); });
#ifndef _WIN32
        // Ahead of the threads that only wait or read the log. Without the permission for it, more trials miss a cycle.
        sched_param priority{};
        priority.sched_priority = 10;
        pthread_setschedparam(thread_.native_handle(), SCHED_FIFO, &priority);
#endif
        std::this_thread::sleep_for(30ms);
    }
    ~Plant() {
        running_ = false;
        thread_.join();
        write(read().position / motor_.pulses, 0, 0);
    }
    // The feedback has to follow every cycle. One late cycle is made up in the next one; a longer gap spoils the trial.
    void verify() const {
        std::cout << "  late cycles: " << late_ << '\n';
        if (longest_ > 2) throw std::runtime_error("The motor model fell " + std::to_string(longest_ - 1) + " cycles behind");
    }

private:
    S& s_;
    simuApi::Simu simu_;
    const Motor motor_;
    std::atomic<bool> running_{true};
    std::atomic<long long> late_{0}, longest_{0};
    double start_ = 0;
    std::thread thread_;

    void write(double position, double velocity, double percent) {
        const int raw[3] = {int(std::lround(position * motor_.pulses)), int(std::lround(velocity * motor_.pulses)), int(std::lround(percent * 10))};
        unsigned char bytes[sizeof raw];
        std::memcpy(bytes, raw, sizeof raw);
        simu_.SetInBytes(200, sizeof bytes, bytes);
    }
    struct Command {
        int position, velocity;
        short torque;
        bool servo_on;
    };
    Command read() {
        unsigned char out[11];
        s_.io.GetOutBytes(200, sizeof out, out);
        Command c;
        std::memcpy(&c.position, out, 4);
        std::memcpy(&c.velocity, out + 4, 4);
        std::memcpy(&c.torque, out + 8, 2);
        c.servo_on = out[10] & 1;
        return c;
    }
    void run() {
        double position = start_, velocity = 0;
        long long last = 0;
        auto next_mode = AxisCommandMode::Position;
        CoreMotionStatus status;
        while (running_) {
            s_.core.GetStatus(&status);
            const long long cycle = status.cycleCounter[0];
            if (cycle == last) {
                std::this_thread::sleep_for(50us);
                continue;
            }
            const long long steps = last ? cycle - last : 1;
            if (steps > 1) ++late_;
            if (steps > longest_) longest_ = steps;
            last = cycle;

            const Command command = read();
            // The status shows a new command mode one cycle before the output bytes show its first command.
            const auto mode = next_mode;
            next_mode = status.axesStatus[0].axisCommandMode;
            double percent = 0;
            for (long long i = 0; i < steps; ++i) {
                // The drive turns the command into a torque in %, depending on the command mode of the axis.
                const auto limited = [](double x) { return std::clamp(x, -Motor::max_percent, Motor::max_percent); };
                percent = 0;
                if (command.servo_on) {
                    if (mode == AxisCommandMode::Torque) percent = command.torque / 10.0;
                    else if (mode == AxisCommandMode::Velocity) percent = limited(command.velocity / motor_.pulses - velocity);
                    else percent = limited((command.position / motor_.pulses - position) * motor_.response - velocity);
                }
                const double dt = 0.001;
                velocity += (percent * Motor::accel_per_percent - motor_.friction * velocity) * dt;
                position += velocity * dt;
            }
            write(position, velocity, percent);
        }
    }
};

// The motor stays connected until reset() has stopped the axis.
std::shared_ptr<Plant> connect(S& s, Motor motor = {}) {
    auto plant = std::make_shared<Plant>(s, motor);
    s.defer([plant]() mutable { plant.reset(); });
    return plant;
}
void cycles(S& s, long long n) {
    const auto end = s.status().cycleCounter[0] + n;
    while (s.status().cycleCounter[0] < end) std::this_thread::sleep_for(1ms);  // Leaves the processor to the motor model.
}
void torque_mode(S& s) {
    check(s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Torque), "SetAxisCommandMode");
    s.defer([&s] {
        s.core.torque->StopTrq(0);
        s.core.velocity->Stop(0);
        std::this_thread::sleep_for(20ms);
        s.core.axisControl->SetAxisCommandMode(0, AxisCommandMode::Position);
    });
    cycles(s, 20);
}
}

static void add_motor_model(Catalog& m) {
    // --- Stopping an axis in torque mode ---
    enum { stop_torque, wrong_stops, to_velocity };
    const auto stop = [](int way, double dec, double pulses = 1000) {
        return [=](S& s) {
            Motor motor;
            motor.pulses = pulses;
            const auto plant = connect(s, motor);
            torque_mode(s);
            Torque::TrqCommand torque(0, 10);
            s.must("StartTrq(10)", [&] { return s.core.torque->StartTrq(&torque); });
            cycles(s, 500);
            if (way == wrong_stops) {
                s.call("Motion::Stop", [&] { return s.core.motion->Stop(0); });
                s.call("ExecQuickStop", [&] { return s.core.motion->ExecQuickStop(0); });
                s.call("Velocity::Stop", [&] { return s.core.velocity->Stop(0); });
            }
            if (way == stop_torque) s.must("StopTrq", [&] { return s.core.torque->StopTrq(0); });
            if (way == to_velocity) {
                Velocity::VelCommand c(0, trapezoid(0, dec));
                c.SetTrigger(Trigger(1, TriggerType::AxisIdle, 0));  // Axis 1 is idle: start at once.
                s.must("StartTrqToVel", [&] { return s.core.velocity->StartTrqToVel(&c); });
            }
            cycles(s, 1000);
            if (way == wrong_stops) s.must("StopTrq", [&] { return s.core.torque->StopTrq(0); });
            plant->verify();
        };
    };
    const auto motor = [&m](const std::string& name, std::function<void(S&)> run) {
        m[name] = {1, std::move(run)};
        m[name].motor = true;
    };
    motor("trqstop-stoptrq", stop(stop_torque, 0));
    motor("trqstop-wrong", stop(wrong_stops, 0));
    motor("trqstop-vel0", stop(to_velocity, 10000));
    motor("trqstop-vel0-dec2500", stop(to_velocity, 2500));
    motor("trqstop-vel0-coarse", stop(to_velocity, 2500, 1));

    // --- Position synchronized outputs from the command (bit 0) and from the feedback (bit 1) ---
    const auto pso = [](double v, double response) {
        return [=](S& s) {
            using E = EventControl;
            Motor slow;
            slow.response = response;
            const auto plant = connect(s, slow);
            for (int channel = 0; channel < 2; ++channel) {
                E::ComparatorSource source(channel ? E::ComparatorSourceType::PosFeedback : E::ComparatorSourceType::PosCommand, 0);
                E::PSOOutput output(E::PSOOutputType::IOOutput, 0, static_cast<unsigned char>(channel), false);
                check(s.events_api.SetPSOConfig(channel, E::ComparisonType::PositiveDirection, &source, &output, 50), "SetPSOConfig");
                check(s.events_api.SetPSOSingleData(channel, 1000), "SetPSOSingleData");
                s.defer([&s, channel] { s.events_api.StopPSO(channel); });
                check(s.events_api.StartPSO(channel), "StartPSO");
            }
            cycles(s, 20);
            s.must("StartPos(2000)", [&] { return s.start(0, 2000, trapezoid(v)); });
            cycles(s, 50);
            while (s.axis(0).opState != OperationState::Idle) cycles(s, 5);
            cycles(s, 200);
            plant->verify();
        };
    };
    motor("psolag-1000", pso(1000, 60));
    motor("psolag-2000", pso(2000, 60));
    motor("psolag-3000", pso(3000, 60));
    motor("psolag-3000-fast", pso(3000, 120));

    // --- Closed loop: hold a velocity of 500 with the torque ---
    const auto loop = [](double kp, double ki, double offset, double friction) {
        return [=](S& s) {
            Motor loaded;
            loaded.friction = friction;
            const auto plant = connect(s, loaded);
            torque_mode(s);
            ClosedLoop::ClosedLoopOptions o;
            o.SetPIDGain(kp, ki, 0).SetControlOutputOffset(offset).SetLimitOutput(100);
            o.SetFeedbackAxisData(0, Config::AxisDataType::Velocity);
            o.SetFeedbackMinimum(-10000).SetFeedbackMaximum(10000);
            ClosedLoop::ClosedLoopCommand c(0, 500);
            c.SetOptions(o);
            s.defer([&s] { s.core.closedLoop->StopClosedLoop(0); });
            s.must("StartClosedLoop(500)", [&] { return s.core.closedLoop->StartClosedLoop(&c); });
            cycles(s, 2000);
            plant->verify();
        };
    };
    motor("cloop-p005", loop(0.05, 0, 0, 1));
    motor("cloop-p02", loop(0.2, 0, 0, 1));
    motor("cloop-p005-i02", loop(0.05, 0.2, 0, 1));
    motor("cloop-p005-offset", loop(0.05, 0, 2.5, 1));
    motor("cloop-load-offset", loop(0.05, 0, 2.5, 2));
    motor("cloop-load-i02", loop(0.05, 0.2, 0, 2));
}
static Register registered(add_motor_model);
