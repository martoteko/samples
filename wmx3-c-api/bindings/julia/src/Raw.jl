module Raw

const lib = Sys.iswindows() ? "wmx3c.dll" : "libwmx3c.so.1"
const DevicePtr = Ptr{Cvoid}

struct Profile
    velocity::Float64
    acceleration::Float64
    deceleration::Float64
end

struct Status
    cycle::Int64
    cycle_time_ms::Float64
    engine_state::Int32
    emergency_stop::UInt32
end

struct AxisStatus
    command_position::Float64
    actual_position::Float64
    command_velocity::Float64
    actual_velocity::Float64
    op_state::Int32
    detail_op_state::Int32
    amp_alarm_code::Int32
    servo_on::UInt32
    servo_offline::UInt32
    amp_alarm::UInt32
    following_error_alarm::UInt32
    encoder_delta_overflow_alarm::UInt32
    home_state::Int32
    home_error::Int32
    home_done::UInt32
    in_position::UInt32
    command_distribution_end::UInt32
    position_set::UInt32
    motion_complete::UInt32
    motion_paused::UInt32
end

struct LogSample
    cycle::Int64
    command_position::Float64
    actual_position::Float64
    command_velocity::Float64
    actual_velocity::Float64
    op_state::Int32
    detail_op_state::Int32
end

abi_version() =
    @ccall lib.wmx3c_abi_version()::UInt32

error_message(code, buffer, capacity) =
    @ccall lib.wmx3c_error_message(code::Int32, buffer::Ptr{UInt8}, capacity::UInt32)::Int32

open_device(sdk_dir, flags, timeout_ms, out) =
    @ccall lib.wmx3c_open(sdk_dir::Cstring, flags::UInt32, timeout_ms::UInt32, out::Ptr{DevicePtr})::Int32

close_device(device) =
    @ccall lib.wmx3c_close(device::DevicePtr)::Int32

start_communication(device, timeout_ms) =
    @ccall lib.wmx3c_start_communication(device::DevicePtr, timeout_ms::UInt32)::Int32

stop_communication(device, timeout_ms) =
    @ccall lib.wmx3c_stop_communication(device::DevicePtr, timeout_ms::UInt32)::Int32

get_status(device, out_status, axes, count, out_axes) =
    @ccall lib.wmx3c_get_status(device::DevicePtr, out_status::Ptr{Status}, axes::Ptr{UInt32}, count::UInt32, out_axes::Ptr{AxisStatus})::Int32

get_axis_status(device, axis, out) =
    @ccall lib.wmx3c_get_axis_status(device::DevicePtr, axis::UInt32, out::Ptr{AxisStatus})::Int32

set_servo(device, axis, on, timeout_ms) =
    @ccall lib.wmx3c_set_servo(device::DevicePtr, axis::UInt32, on::UInt32, timeout_ms::UInt32)::Int32

clear_axis_alarm(device, axis) =
    @ccall lib.wmx3c_clear_axis_alarm(device::DevicePtr, axis::UInt32)::Int32

clear_amp_alarm(device, axis) =
    @ccall lib.wmx3c_clear_amp_alarm(device::DevicePtr, axis::UInt32)::Int32

home(device, axis) =
    @ccall lib.wmx3c_home(device::DevicePtr, axis::UInt32)::Int32

move_absolute(device, axis, target, profile) =
    @ccall lib.wmx3c_move_absolute(device::DevicePtr, axis::UInt32, target::Float64, profile::Ptr{Profile})::Int32

move_relative(device, axis, distance, profile) =
    @ccall lib.wmx3c_move_relative(device::DevicePtr, axis::UInt32, distance::Float64, profile::Ptr{Profile})::Int32

jog(device, axis, profile) =
    @ccall lib.wmx3c_jog(device::DevicePtr, axis::UInt32, profile::Ptr{Profile})::Int32

pause(device, axis) =
    @ccall lib.wmx3c_pause(device::DevicePtr, axis::UInt32)::Int32

resume(device, axis) =
    @ccall lib.wmx3c_resume(device::DevicePtr, axis::UInt32)::Int32

stop(device, axis) =
    @ccall lib.wmx3c_stop(device::DevicePtr, axis::UInt32)::Int32

wait(device, axis, timeout_ms) =
    @ccall lib.wmx3c_wait(device::DevicePtr, axis::UInt32, timeout_ms::UInt32)::Int32

read_input_bit(device, address, bit, out) =
    @ccall lib.wmx3c_read_input_bit(device::DevicePtr, address::UInt32, bit::UInt32, out::Ptr{UInt8})::Int32

read_output_bit(device, address, bit, out) =
    @ccall lib.wmx3c_read_output_bit(device::DevicePtr, address::UInt32, bit::UInt32, out::Ptr{UInt8})::Int32

write_output_bit(device, address, bit, value) =
    @ccall lib.wmx3c_write_output_bit(device::DevicePtr, address::UInt32, bit::UInt32, value::UInt8)::Int32

read_input_byte(device, address, out) =
    @ccall lib.wmx3c_read_input_byte(device::DevicePtr, address::UInt32, out::Ptr{UInt8})::Int32

read_output_byte(device, address, out) =
    @ccall lib.wmx3c_read_output_byte(device::DevicePtr, address::UInt32, out::Ptr{UInt8})::Int32

write_output_byte(device, address, value) =
    @ccall lib.wmx3c_write_output_byte(device::DevicePtr, address::UInt32, value::UInt8)::Int32

log_start(device, channel, axis) =
    @ccall lib.wmx3c_log_start(device::DevicePtr, channel::UInt32, axis::UInt32)::Int32

log_read(device, samples, capacity, count, overflow) =
    @ccall lib.wmx3c_log_read(device::DevicePtr, samples::Ptr{LogSample}, capacity::UInt32, count::Ptr{UInt32}, overflow::Ptr{UInt32})::Int32

log_stop(device) =
    @ccall lib.wmx3c_log_stop(device::DevicePtr)::Int32

log_close(device) =
    @ccall lib.wmx3c_log_close(device::DevicePtr)::Int32

end
