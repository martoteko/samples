// Runs one scenario of the pick-and-place device in Simulation and records it.
// Usage: pick_and_place <WMX3 directory> <scenario> <new CSV file>
#include "device.hpp"
#include "recorder.hpp"
#include "simulated_sensors.hpp"

#include <iostream>
#include <map>

using namespace wmx3Api;
using namespace std::chrono_literals;

namespace {
// One engine connection. It refuses to run on anything but Simulation.
struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    IO io{&api};
    bool communicating = false;
    double cycle_ms = 0;

    explicit Session(const std::string& sdk) {
        device::check(api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice");
        try {
            ModulesInfoA modules;
            device::check(api.GetModulesInfo(&modules), "GetModulesInfo");
            for (int i = 0; i < modules.numOfModule; ++i) {
                const auto& m = modules.modules[i];
                if (m.type == ModuleType::Platform && m.id != ModuleId::SimuPlatform) throw std::runtime_error("Only Simulation is supported");
            }
            EngineStatus engine;
            device::check(api.GetEngineStatus(&engine), "GetEngineStatus");
            if (engine.state == EngineState::Communicating) throw std::runtime_error("Another program is using WMX3. Stop its communication first");
            device::check(api.StartCommunication(5000), "StartCommunication");
            communicating = true;
            CoreMotionStatus status;
            device::check(core.GetStatus(&status), "GetStatus");
            cycle_ms = status.cycleTimeMilliseconds[0];
        } catch (...) { close(); throw; }
    }
    ~Session() { close(); }
    void close() {
        if (communicating) api.StopCommunication(5000);
        communicating = false;
        api.CloseDevice();
    }
};

struct Scenario {
    std::function<void(device::Device&)> run;
    Surroundings around;
    bool fails = false;     // The scenario ends with an error on purpose.
    bool homed = true;      // Home first and go above the right tray. Only then does the recording start.
    Place start{20, -10};   // Where the nozzle stood when the power was cut
    SwitchLayout switches;
};

std::map<std::string, Scenario> scenarios() {
    using device::Device;
    std::map<std::string, Scenario> all;

    // Part 1: homing. The nozzle starts low, inside the right tray, where it was placing a part.
    const auto homing = [&](const std::string& name, std::function<void(Device&)> run, bool switch_works = true) {
        Scenario s{run};
        s.around.part_x = device::place_x;
        s.fails = !switch_works;
        s.homed = false;
        s.start = {device::place_x, device::part_top};
        s.switches.z_home_works = switch_works;
        all[name] = s;
    };
    const auto home = [](Device& d) { d.home(); };
    homing("home-together", [](Device& d) { d.home_together(); });
    homing("home-z-first", home);
    homing("home-z-broken", home, false);
    homing("home-z-broken-no-limit", [](Device& d) {
        d.max_limit_reverse_mm = 0;
        d.configure();
        d.home();
    }, false);
    homing("home-again", [](Device& d) {
        d.home();
        std::this_thread::sleep_for(300ms);
        d.home();
    });

    // Part 2: one cycle. Suction takes 80 ms, or 150 ms with a clogged filter.
    for (const auto& [suffix, suction_ms] : {std::pair{"", 80}, {"-slow", 150}}) {
        Surroundings around;
        around.suction_ms = suction_ms;
        all[std::string("cycle-timer") + suffix] = {[](Device& d) {
            d.suction_timer_ms = 100;
            d.cycle();
        }, around};
        all[std::string("cycle-sensor") + suffix] = {[](Device& d) { d.cycle(); }, around};
    }

    // Part 3: X starts while Z is still on its way up. The number is the height in mm at which X starts.
    for (int height : {80, 70, 60, 50, 40, 20}) {
        all["overlap-" + std::to_string(height)] = {[height](Device& d) {
            d.overlap = true;
            d.clear_z = -height;
            d.cycle();
        }, {}};
    }
    // Another program stops Z at -65 while X waits for it. This program does nothing for a second, to show the reservation alone.
    const auto z_stops = [&](const std::string& name, std::function<void(Device&)> reserve_x) {
        Surroundings around;
        around.stop_z_at = -65;
        all[name] = {[reserve_x](Device& d) {
            d.travel(device::pick_x);
            d.grip();
            std::this_thread::sleep_for(200ms);
            d.start(device::Z, device::top);
            reserve_x(d);
            std::this_thread::sleep_for(1000ms);
            d.stop();
        }, around};
    };
    z_stops("z-stops-distance", [](Device& d) { d.start(device::X, device::place_x, Trigger(device::Z, TriggerType::RemainingDistance, -d.clear_z)); });
    z_stops("z-stops-position", [](Device& d) { d.start(device::X, device::place_x, Device::above(device::Z, d.clear_z)); });

    // Part 4: the part is lost on the way, or there is none to pick up.
    const auto trouble = [&](const std::string& name, bool watch, Surroundings around) {
        all[name] = {[watch](Device& d) {
            d.overlap = true;
            d.watch_part = watch;
            d.cycle_until_placed();
        }, around};
    };
    Surroundings drop, empty;
    drop.lose_part_x = 180;
    empty.part_x = nowhere;
    trouble("drop-unwatched", false, drop);
    trouble("drop-watched", true, drop);
    trouble("pick-empty", true, empty);
    return all;
}
}  // namespace

int main(int argc, char** argv) {
    const auto all = scenarios();
    if (argc != 4 || !all.count(argv[2])) {
        std::cerr << "Usage: pick_and_place <WMX3 directory> <scenario> <new CSV file>\nScenarios:";
        for (const auto& [name, scenario] : all) std::cerr << ' ' << name;
        std::cerr << '\n';
        return 2;
    }
    const auto& scenario = all.at(argv[2]);
    try {
        if (std::filesystem::exists(argv[3])) throw std::runtime_error("Choose a new CSV file");
        Session session(argv[1]);
        device::Device device(session.core, session.io);
        device.configure();
        device.servo_on();
        SimulatedSensors sensors(argv[1], scenario.start, scenario.switches, scenario.around);
        std::this_thread::sleep_for(50ms);
        if (scenario.homed) {
            device.home();
            device.move(device::X, device::place_x);
        }

        Recorder recorder(session.api);
        recorder.start();
        std::this_thread::sleep_for(100ms);
        bool failed = false;
        try {
            scenario.run(device);
            std::cout << "Finished without an error\n";
        } catch (const std::exception& e) {
            failed = true;
            std::cout << "Stopped: " << e.what() << '\n';
        }
        std::this_thread::sleep_for(500ms);
        recorder.stop();
        sensors.stop();
        recorder.write(argv[3], session.cycle_ms, [&](int axis, int encoder) { return sensors.place(axis, encoder); }, Part(scenario.around.part_x));
        if (failed != scenario.fails) throw std::runtime_error("The scenario did not end as expected");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
