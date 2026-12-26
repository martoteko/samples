//! Read axis 0 on WMX3 Simulation without starting communication or motion.
use std::ffi::{c_char, c_void, CString};
use std::ptr;

#[repr(C)]
#[derive(Default)]
struct AxisStatus {
    command_position: f64,
    actual_position: f64,
    command_velocity: f64,
    actual_velocity: f64,
    op_state: i32,
    detail_op_state: i32,
    amp_alarm_code: i32,
    servo_on: u32,
    servo_offline: u32,
    amp_alarm: u32,
    following_error_alarm: u32,
    encoder_delta_overflow_alarm: u32,
    home_state: i32,
    home_error: i32,
    home_done: u32,
    in_position: u32,
    command_distribution_end: u32,
    position_set: u32,
    motion_complete: u32,
    motion_paused: u32,
}

const _: () = assert!(size_of::<AxisStatus>() == 96);

#[link(name = "wmx3c")]
unsafe extern "C" {
    fn wmx3c_abi_version() -> u32;
    fn wmx3c_open(
        sdk_dir: *const c_char,
        flags: u32,
        timeout_ms: u32,
        out: *mut *mut c_void,
    ) -> i32;
    fn wmx3c_get_axis_status(device: *mut c_void, axis: u32, out: *mut AxisStatus) -> i32;
    fn wmx3c_close(device: *mut c_void) -> i32;
}

fn main() -> Result<(), String> {
    let path = std::env::args_os().nth(1).ok_or("usage: status SDK_DIR")?;
    let sdk = CString::new(path.to_str().ok_or("SDK_DIR must be UTF-8")?)
        .map_err(|e| e.to_string())?;
    let mut device = ptr::null_mut();
    let mut axis = AxisStatus::default();

    // SAFETY: the SDK string and output storage live through each call. Consume
    // the handle on this thread before checking errors or printing anything.
    let (read, close) = unsafe {
        let version = wmx3c_abi_version();
        if version != 1 {
            return Err(format!("unsupported wmx3c ABI {version}"));
        }
        let open = wmx3c_open(sdk.as_ptr(), 0, 5_000, &mut device);
        if open != 0 {
            return Err(format!("wmx3c_open returned {open}"));
        }
        let read = wmx3c_get_axis_status(device, 0, &mut axis);
        (read, wmx3c_close(device))
    };
    if read != 0 || close != 0 {
        return Err(format!("wmx3c_get_axis_status={read}, wmx3c_close={close}"));
    }
    println!(
        "axis 0 command={} actual={}",
        axis.command_position, axis.actual_position
    );
    Ok(())
}
