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
    Place start;  // Where the nozzle stood when the power was cut
    SwitchLayout switches;
    std::function<void(device::Device&)> run;
    bool fails = false;  // The scenario ends with an error on purpose.
};

std::map<std::string, Scenario> scenarios() {
    const Place in_tray{300, -80};
    SwitchLayout broken;
    broken.z_home_works = false;
    const auto home = [](device::Device& d) { d.home(); };
    return {
        // Part 1: homing. The nozzle starts low, inside the tray on the right.
        {"home-together", {in_tray, {}, [](device::Device& d) { d.home_together(); }}},
        {"home-z-first", {in_tray, {}, home}},
        {"home-z-broken", {in_tray, broken, home, true}},
        {"home-z-broken-no-limit", {in_tray, broken, [](device::Device& d) {
            d.max_limit_reverse_mm = 0;
            d.configure();
            d.home();
        }, true}},
        {"home-again", {in_tray, {}, [](device::Device& d) {
            d.home();
            std::this_thread::sleep_for(300ms);
            d.home();
        }}},
    };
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
        device::Device device(session.core);
        device.configure();
        device.servo_on();
        SimulatedSensors sensors(argv[1], scenario.start, scenario.switches);
        std::this_thread::sleep_for(50ms);

        Recorder recorder(session.api);
        recorder.start();
        std::this_thread::sleep_for(100ms);
        bool failed = false;
        try {
            scenario.run(device);
            std::cout << "Homed\n";
        } catch (const std::exception& e) {
            failed = true;
            std::cout << "Stopped: " << e.what() << '\n';
        }
        std::this_thread::sleep_for(500ms);
        recorder.stop();
        sensors.stop();
        recorder.write(argv[3], session.cycle_ms, [&](int axis, int encoder) { return sensors.place(axis, encoder); });
        if (failed != scenario.fails) throw std::runtime_error("The scenario did not end as expected");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
