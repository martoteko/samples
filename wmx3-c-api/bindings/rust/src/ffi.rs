// Layouts and signatures follow include/wmx3c.h, ABI v1.
use std::ffi::{c_char, c_void};
#[repr(C)]
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct Profile {
    pub velocity: f64,
    pub acceleration: f64,
    pub deceleration: f64,
}
#[repr(C)]
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct Status {
    pub cycle: i64,
    pub cycle_time_ms: f64,
    pub engine_state: i32,
    pub emergency_stop: u32,
}
#[repr(C)]
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct AxisStatus {
    pub command_position: f64,
    pub actual_position: f64,
    pub command_velocity: f64,
    pub actual_velocity: f64,
    pub op_state: i32,
    pub detail_op_state: i32,
    pub amp_alarm_code: i32,
    pub servo_on: u32,
    pub servo_offline: u32,
    pub amp_alarm: u32,
    pub following_error_alarm: u32,
    pub encoder_delta_overflow_alarm: u32,
    pub home_state: i32,
    pub home_error: i32,
    pub home_done: u32,
    pub in_position: u32,
    pub command_distribution_end: u32,
    pub position_set: u32,
    pub motion_complete: u32,
    pub motion_paused: u32,
}
#[repr(C)]
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct LogSample {
    pub cycle: i64,
    pub command_position: f64,
    pub actual_position: f64,
    pub command_velocity: f64,
    pub actual_velocity: f64,
    pub op_state: i32,
    pub detail_op_state: i32,
}
unsafe extern "C" {
    pub fn wmx3c_abi_version() -> u32;
    pub fn wmx3c_error_message(code: i32, buffer: *mut c_char, capacity: u32) -> i32;
    pub fn wmx3c_open(
        sdk_dir: *const c_char,
        flags: u32,
        timeout_ms: u32,
        out: *mut *mut c_void,
    ) -> i32;
    pub fn wmx3c_close(device: *mut c_void) -> i32;
    pub fn wmx3c_start_communication(device: *mut c_void, timeout_ms: u32) -> i32;
    pub fn wmx3c_stop_communication(device: *mut c_void, timeout_ms: u32) -> i32;
    pub fn wmx3c_get_status(
        device: *mut c_void,
        out_status: *mut Status,
        axes: *const u32,
        count: u32,
        out_axes: *mut AxisStatus,
    ) -> i32;
    pub fn wmx3c_get_axis_status(device: *mut c_void, axis: u32, out: *mut AxisStatus) -> i32;
    pub fn wmx3c_set_servo(device: *mut c_void, axis: u32, on: u32, timeout_ms: u32) -> i32;
    pub fn wmx3c_clear_axis_alarm(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_clear_amp_alarm(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_home(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_move_absolute(
        device: *mut c_void,
        axis: u32,
        target: f64,
        profile: *const Profile,
    ) -> i32;
    pub fn wmx3c_move_relative(
        device: *mut c_void,
        axis: u32,
        distance: f64,
        profile: *const Profile,
    ) -> i32;
    pub fn wmx3c_jog(device: *mut c_void, axis: u32, profile: *const Profile) -> i32;
    pub fn wmx3c_pause(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_resume(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_stop(device: *mut c_void, axis: u32) -> i32;
    pub fn wmx3c_wait(device: *mut c_void, axis: u32, timeout_ms: u32) -> i32;
    pub fn wmx3c_read_input_bit(device: *mut c_void, address: u32, bit: u32, out: *mut u8) -> i32;
    pub fn wmx3c_read_output_bit(device: *mut c_void, address: u32, bit: u32, out: *mut u8) -> i32;
    pub fn wmx3c_write_output_bit(device: *mut c_void, address: u32, bit: u32, value: u8) -> i32;
    pub fn wmx3c_read_input_byte(device: *mut c_void, address: u32, out: *mut u8) -> i32;
    pub fn wmx3c_read_output_byte(device: *mut c_void, address: u32, out: *mut u8) -> i32;
    pub fn wmx3c_write_output_byte(device: *mut c_void, address: u32, value: u8) -> i32;
    pub fn wmx3c_log_start(device: *mut c_void, channel: u32, axis: u32) -> i32;
    pub fn wmx3c_log_read(
        device: *mut c_void,
        samples: *mut LogSample,
        capacity: u32,
        count: *mut u32,
        overflow: *mut u32,
    ) -> i32;
    pub fn wmx3c_log_stop(device: *mut c_void) -> i32;
    pub fn wmx3c_log_close(device: *mut c_void) -> i32;
}
