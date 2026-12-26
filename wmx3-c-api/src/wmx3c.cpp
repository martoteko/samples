#include "wmx3c.h"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif
#include "memory_log.hpp"
#include <IOApi.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <new>

using namespace wmx3Api;

static_assert(CoreMotionErrorCode::WaitTimeout == WMX3C_WAIT_TIMEOUT);
static_assert(EngineState::Communicating == WMX3C_ENGINE_COMMUNICATING);
static_assert(OperationState::Idle == WMX3C_AXIS_IDLE);

struct wmx3c_device {
    WMX3Api api;
    CoreMotion core{&api};
    IO io{&api};
    MemoryLog log{&api};
    CoreMotionStatus status;
    bool exit_if_last = true;
};

namespace {
template<class F>
int32_t guarded(F call) noexcept {
    try {
        return call();
    } catch (const std::bad_alloc&) {
        return WMX3C_ERR_NO_MEMORY;
    } catch (...) {
        return WMX3C_ERR_INTERNAL;
    }
}

bool valid_timeout(uint32_t ms) {
    return ms != 0 && ms != UINT32_MAX;
}

int check_simulation(WMX3Api& api) {
    ModulesInfoA info;
    const int result = api.GetModulesInfo(&info);
    if (result) return result;
    if (info.numOfModule < 0 || info.numOfModule > constants::moduleLen)
        return WMX3C_ERR_INTERNAL;

    int platforms = 0;
    for (int i = 0; i < info.numOfModule; ++i) {
        const auto& module = info.modules[i];
        if (module.type != ModuleType::Platform) continue;
        if (module.id != ModuleId::SimuPlatform) return WMX3C_ERR_PLATFORM;
        ++platforms;
    }
    return platforms == 1 ? WMX3C_OK : WMX3C_ERR_PLATFORM;
}

const char* describe(int32_t code, char (&text)[WMX3C_ERROR_CAPACITY]) {
    switch (code) {
        case WMX3C_ERR_ARGUMENT: return "Invalid argument or out-of-range value.";
        case WMX3C_ERR_PLATFORM: return "Expected Simulation as the only WMX3 platform.";
        case WMX3C_ERR_STATE: return "Invalid memory log state.";
        case WMX3C_ERR_BUFFER: return "Output buffer is too small.";
        case WMX3C_ERR_INTERNAL: return "Unexpected exception or inconsistent SDK data.";
        case WMX3C_ERR_NO_MEMORY: return "Memory allocation failed.";
    }
    if (code < 0 || (CoreMotion::ErrorToString(code, text, sizeof text) &&
                     IO::ErrorToString(code, text, sizeof text) &&
                     Log::ErrorToString(code, text, sizeof text))) {
        std::snprintf(text, sizeof text, "Unknown error %d.", static_cast<int>(code));
    }
    return text;
}

wmx3c_axis_status convert(const CoreMotionAxisStatus& axis) {
    return {axis.posCmd, axis.actualPos, axis.velocityCmd, axis.actualVelocity,
            axis.opState, axis.detailOpState, axis.ampAlarmCode, axis.servoOn,
            axis.servoOffline, axis.ampAlarm, axis.followingErrorAlarm,
            axis.encoderDeltaOverflowAlarm, axis.homeState, axis.homeError, axis.homeDone,
            axis.inPos, axis.cmdDistributionEnd, axis.posSet, axis.motionComplete, axis.motionPaused};
}

template<class F>
int32_t axis_call(wmx3c_device* device, uint32_t axis, F call) {
    if (!device || axis >= constants::maxAxes) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return call(static_cast<int>(axis)); });
}

bool valid_profile(const wmx3c_profile* p, bool jog) {
    return p && std::isfinite(p->velocity) && (jog ? p->velocity != 0 : p->velocity > 0)
        && std::isfinite(p->acceleration) && p->acceleration > 0
        && std::isfinite(p->deceleration) && p->deceleration > 0;
}

Profile trapezoid(const wmx3c_profile& p) {
    return Profile::SetupTrapezoidal(p.velocity, p.acceleration, p.deceleration);
}

int32_t move_axis(wmx3c_device* device, uint32_t axis, double target,
                  const wmx3c_profile* profile, bool relative) {
    if (!std::isfinite(target) || !valid_profile(profile, false)) return WMX3C_ERR_ARGUMENT;
    return axis_call(device, axis, [&](int id) {
        Motion::PosCommand command(id, target, trapezoid(*profile));
        return relative ? device->core.motion->StartMov(&command)
                        : device->core.motion->StartPos(&command);
    });
}
} // namespace

extern "C" {
uint32_t WMX3C_CALL wmx3c_abi_version(void) {
    return WMX3C_ABI_VERSION;
}

int32_t WMX3C_CALL wmx3c_error_message(int32_t code, char* buffer, uint32_t capacity) {
    if (!buffer || !capacity) return WMX3C_ERR_ARGUMENT;
    return guarded([&] {
        char text[WMX3C_ERROR_CAPACITY] = {};
        const char* message = describe(code, text);
        const auto size = std::strlen(message) + 1;
        if (size > capacity) return WMX3C_ERR_BUFFER;
        std::memcpy(buffer, message, size);
        return WMX3C_OK;
    });
}

int32_t WMX3C_CALL wmx3c_open(const char* sdk_dir, uint32_t flags, uint32_t timeout_ms,
                             wmx3c_device** out) {
    if (!out) return WMX3C_ERR_ARGUMENT;
    *out = nullptr;
    if (!sdk_dir || !*sdk_dir || !valid_timeout(timeout_ms)
        || (flags & ~(WMX3C_OPEN_ALLOW_HARDWARE | WMX3C_OPEN_KEEP_ENGINE)))
        return WMX3C_ERR_ARGUMENT;

    return guarded([&] {
        auto path = std::filesystem::absolute(std::filesystem::u8path(sdk_dir));
        path.make_preferred();
        if (path.has_filename()) path /= ""; // WMX3 expects a trailing separator.

        auto device = std::make_unique<wmx3c_device>();
        device->exit_if_last = !(flags & WMX3C_OPEN_KEEP_ENGINE);
        auto& api = device->api;
        const int result = guarded([&] {
            const int created = api.CreateDevice(path.c_str(), DeviceType::DeviceTypeNormal, timeout_ms);
            if (created || (flags & WMX3C_OPEN_ALLOW_HARDWARE)) return created;
            return check_simulation(api);
        });
        if (result) {
            // An unverified platform may be an existing hardware engine.
            // Release our device without shutting that engine down.
            if (api.IsDeviceValid()) api.CloseDevice(false);
            return result;
        }
        *out = device.release();
        return WMX3C_OK;
    });
}

int32_t WMX3C_CALL wmx3c_close(wmx3c_device* device) {
    if (!device) return WMX3C_ERR_ARGUMENT;
    std::unique_ptr<wmx3c_device> owner(device);
    const int log_result = guarded([&] { return device->log.close(); });
    const int closed = guarded([&] { return device->api.CloseDevice(device->exit_if_last); });
    return log_result ? log_result : closed;
}

int32_t WMX3C_CALL wmx3c_start_communication(wmx3c_device* device, uint32_t timeout_ms) {
    if (!device || !valid_timeout(timeout_ms)) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->api.StartCommunication(timeout_ms); });
}

int32_t WMX3C_CALL wmx3c_stop_communication(wmx3c_device* device, uint32_t timeout_ms) {
    if (!device || !valid_timeout(timeout_ms)) return WMX3C_ERR_ARGUMENT;
    return guarded([&] {
        const int result = device->log.close();
        if (result) return result;
        return device->api.StopCommunication(timeout_ms);
    });
}

int32_t WMX3C_CALL wmx3c_get_status(wmx3c_device* device, wmx3c_status* out_status,
                                   const uint32_t* axes, uint32_t count,
                                   wmx3c_axis_status* out_axes) {
    if (!device || count > constants::maxAxes || (!count && !out_status)
        || (count && (!axes || !out_axes))) return WMX3C_ERR_ARGUMENT;
    for (uint32_t i = 0; i < count; ++i)
        if (axes[i] >= constants::maxAxes) return WMX3C_ERR_ARGUMENT;

    return guarded([&] {
        auto& status = device->status;
        const int result = device->core.GetStatus(&status);
        if (result) return result;
        if (out_status) {
            *out_status = {status.cycleCounter[0], status.cycleTimeMilliseconds[0],
                           status.engineState, status.emergencyStop};
        }
        for (uint32_t i = 0; i < count; ++i)
            out_axes[i] = convert(status.axesStatus[axes[i]]);
        return WMX3C_OK;
    });
}

int32_t WMX3C_CALL wmx3c_get_axis_status(wmx3c_device* device, uint32_t axis,
                                        wmx3c_axis_status* out) {
    return wmx3c_get_status(device, nullptr, &axis, 1, out);
}

int32_t WMX3C_CALL wmx3c_set_servo(wmx3c_device* device, uint32_t axis, uint32_t on,
                                  uint32_t timeout_ms) {
    if (on > 1 || !valid_timeout(timeout_ms)) return WMX3C_ERR_ARGUMENT;
    return axis_call(device, axis, [&](int id) {
        return device->core.axisControl->SetServoOn(id, on != 0, timeout_ms);
    });
}

int32_t WMX3C_CALL wmx3c_clear_axis_alarm(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.axisControl->ClearAxisAlarm(id); });
}

int32_t WMX3C_CALL wmx3c_clear_amp_alarm(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.axisControl->ClearAmpAlarm(id); });
}

int32_t WMX3C_CALL wmx3c_home(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.home->StartHome(id); });
}

int32_t WMX3C_CALL wmx3c_move_absolute(wmx3c_device* device, uint32_t axis, double target,
                                      const wmx3c_profile* profile) {
    return move_axis(device, axis, target, profile, false);
}

int32_t WMX3C_CALL wmx3c_move_relative(wmx3c_device* device, uint32_t axis, double distance,
                                      const wmx3c_profile* profile) {
    return move_axis(device, axis, distance, profile, true);
}

int32_t WMX3C_CALL wmx3c_jog(wmx3c_device* device, uint32_t axis, const wmx3c_profile* profile) {
    if (!valid_profile(profile, true)) return WMX3C_ERR_ARGUMENT;
    return axis_call(device, axis, [&](int id) {
        Motion::JogCommand command(id, trapezoid(*profile));
        return device->core.motion->StartJog(&command);
    });
}

int32_t WMX3C_CALL wmx3c_pause(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.motion->Pause(id); });
}

int32_t WMX3C_CALL wmx3c_resume(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.motion->Resume(id); });
}

int32_t WMX3C_CALL wmx3c_stop(wmx3c_device* device, uint32_t axis) {
    return axis_call(device, axis, [&](int id) { return device->core.motion->Stop(id); });
}

int32_t WMX3C_CALL wmx3c_wait(wmx3c_device* device, uint32_t axis, uint32_t timeout_ms) {
    if (!valid_timeout(timeout_ms)) return WMX3C_ERR_ARGUMENT;
    return axis_call(device, axis, [&](int id) { return device->core.motion->Wait(id, timeout_ms); });
}

int32_t WMX3C_CALL wmx3c_read_input_bit(wmx3c_device* device, uint32_t address,
                                       uint32_t bit, uint8_t* out) {
    if (!device || !out || address >= constants::maxIOInSize || bit >= 8)
        return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.GetInBit(address, bit, out); });
}

int32_t WMX3C_CALL wmx3c_read_output_bit(wmx3c_device* device, uint32_t address,
                                        uint32_t bit, uint8_t* out) {
    if (!device || !out || address >= constants::maxIOOutSize || bit >= 8)
        return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.GetOutBit(address, bit, out); });
}

int32_t WMX3C_CALL wmx3c_write_output_bit(wmx3c_device* device, uint32_t address,
                                         uint32_t bit, uint8_t value) {
    if (!device || address >= constants::maxIOOutSize || bit >= 8 || value > 1)
        return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.SetOutBit(address, bit, value); });
}

int32_t WMX3C_CALL wmx3c_read_input_byte(wmx3c_device* device, uint32_t address, uint8_t* out) {
    if (!device || !out || address >= constants::maxIOInSize) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.GetInByte(address, out); });
}

int32_t WMX3C_CALL wmx3c_read_output_byte(wmx3c_device* device, uint32_t address, uint8_t* out) {
    if (!device || !out || address >= constants::maxIOOutSize) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.GetOutByte(address, out); });
}

int32_t WMX3C_CALL wmx3c_write_output_byte(wmx3c_device* device, uint32_t address, uint8_t value) {
    if (!device || address >= constants::maxIOOutSize) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->io.SetOutByte(address, value); });
}

int32_t WMX3C_CALL wmx3c_log_start(wmx3c_device* device, uint32_t channel, uint32_t axis) {
    if (!device) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->log.start(channel, axis); });
}

int32_t WMX3C_CALL wmx3c_log_read(wmx3c_device* device, wmx3c_log_sample* samples,
                                 uint32_t capacity, uint32_t* count, uint32_t* overflow) {
    if (!device) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->log.read(samples, capacity, count, overflow); });
}

int32_t WMX3C_CALL wmx3c_log_stop(wmx3c_device* device) {
    if (!device) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->log.stop(); });
}

int32_t WMX3C_CALL wmx3c_log_close(wmx3c_device* device) {
    if (!device) return WMX3C_ERR_ARGUMENT;
    return guarded([&] { return device->log.close(); });
}
} // extern "C"
