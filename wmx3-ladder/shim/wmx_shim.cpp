// A thin C interface to the parts of WMX3 that the ladder may use: I/O and user memory.
// Exceptions do not cross this boundary. Results are WMX3 error codes, or a negative value.
#include <WMX3Api.h>
#include <IOApi.h>
#include <SimuApi.h>
#include <UserMemoryApi.h>

#include <memory>
#include <string>

using namespace wmx3Api;

namespace {
constexpr int not_simulation = -1, unexpected = -2, closed = -3;

struct Device {
    WMX3Api api;
    IO io{&api};
    UserMemory memory{&api};
    simuApi::Simu simu{&api};
};

int check_simulation(WMX3Api& api) {
    ModulesInfoA info;
    if (const int code = api.GetModulesInfo(&info)) return code;
    int platforms = 0;
    for (int i = 0; i < info.numOfModule; ++i) {
        if (info.modules[i].type != ModuleType::Platform) continue;
        if (info.modules[i].id != ModuleId::SimuPlatform) return not_simulation;
        ++platforms;
    }
    return platforms == 1 ? 0 : not_simulation;
}

template <class F>
int guarded(F call) noexcept {
    try {
        return call();
    } catch (...) {
        return unexpected;
    }
}
}  // namespace

extern "C" {
int ladder_open(const char* sdk, Device** out) noexcept {
    return guarded([&] {
        auto device = std::make_unique<Device>();
        int code = device->api.CreateDevice((std::string(sdk) + "/").c_str(), DeviceType::DeviceTypeNormal, 5000);
        if (!code) code = check_simulation(device->api);
        if (code) {
            // Never shut down an engine that turned out to drive real hardware.
            if (device->api.IsDeviceValid()) device->api.CloseDevice(false);
            return code;
        }
        *out = device.release();
        return 0;
    });
}
void ladder_close(Device* d) noexcept {
    guarded([&] {
        std::unique_ptr<Device> owner(d);
        return static_cast<int>(d->api.CloseDevice());
    });
}
int ladder_read_inputs(Device* d, int at, int size, unsigned char* data) noexcept {
    return guarded([&] { return !d ? closed : d->io.GetInBytes(at, size, data); });
}
int ladder_write_outputs(Device* d, int at, int size, unsigned char* data) noexcept {
    return guarded([&] { return !d ? closed : d->io.SetOutBytes(at, size, data); });
}
int ladder_read_memory(Device* d, unsigned at, unsigned size, unsigned char* data) noexcept {
    return guarded([&] { return !d ? closed : d->memory.GetMBytesEx(at, size, data); });
}
int ladder_write_memory(Device* d, unsigned at, unsigned size, unsigned char* data) noexcept {
    return guarded([&] { return !d ? closed : d->memory.SetMBytesEx(at, size, data); });
}
int ladder_set_virtual_input(Device* d, int at, int bit, unsigned char on) noexcept {
    return guarded([&] { return !d ? closed : d->simu.SetInBit(at, bit, on); });
}
}
