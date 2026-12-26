//! Safe, thread-bound access to the WMX3 C ABI v1.
//! Timeouts are finite milliseconds. Motion commands return on acceptance.
mod ffi;
mod log;
pub use ffi::{AxisStatus, LogSample, Profile, Status};
pub use log::{Draining, Log, Recording, WaitOutcome};
use std::ffi::{c_void, CString};
use std::{fmt, ptr};

pub const ABI_VERSION: u32 = 1;
pub const WAIT_TIMEOUT: i32 = 65616;
pub const ENGINE_COMMUNICATING: i32 = 2;
pub const AXIS_IDLE: i32 = 0;

pub fn abi_version() -> u32 {
    unsafe { ffi::wmx3c_abi_version() }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    AbiMismatch(u32),
    InvalidPath,
    InvalidBuffer,
    Native(i32),
}

pub type Result<T> = std::result::Result<T, Error>;

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::AbiMismatch(v) => write!(f, "expected wmx3c ABI {ABI_VERSION}, loaded {v}"),
            Self::InvalidPath => f.write_str("SDK path contains NUL"),
            Self::InvalidBuffer => f.write_str("invalid buffer length"),
            Self::Native(code) => {
                write!(f, "wmx3c error {code}")?;
                let mut buf = [0u8; 256];
                if abi_version() == ABI_VERSION
                    && unsafe {
                        ffi::wmx3c_error_message(code, buf.as_mut_ptr().cast(), buf.len() as u32)
                    } == 0
                {
                    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
                    write!(f, " ({})", String::from_utf8_lossy(&buf[..end]))?;
                }
                Ok(())
            }
        }
    }
}
impl std::error::Error for Error {}

fn check(code: i32) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(Error::Native(code))
    }
}

#[derive(Default, Clone, Copy, Debug)]
pub struct OpenOptions {
    /// Skip the Simulation-only platform check.
    pub allow_hardware: bool,
    /// Leave the engine running after the last device closes.
    pub keep_engine: bool,
}

#[derive(Debug)]
pub struct LogBatch<'a> {
    pub samples: &'a [LogSample],
    pub overflow: bool,
}

/// Owns a device on the thread where it was opened.
///
/// ```compile_fail
/// fn require_send<T: Send>() {}
/// require_send::<wmx3c::Device>();
/// ```
/// ```compile_fail
/// fn require_sync<T: Sync>() {}
/// require_sync::<wmx3c::Device>();
/// ```
pub struct Device {
    // A raw pointer keeps Device !Send and !Sync. Only close takes ownership.
    handle: *mut c_void,
}

impl Drop for Device {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe {
                ffi::wmx3c_close(self.handle);
            }
        }
    }
}

// SAFETY: all calls use the live handle exclusively on its opening thread.
// The C API borrows pointers only during each call. Output storage uses the
// ABI v1 layouts, with array lengths checked before passing them to C.
impl Device {
    /// Open Simulation only. Communication and servo power are explicit.
    pub fn open(sdk_dir: &str, timeout_ms: u32) -> Result<Self> {
        Self::open_with(sdk_dir, timeout_ms, OpenOptions::default())
    }

    pub fn open_with(sdk_dir: &str, timeout_ms: u32, options: OpenOptions) -> Result<Self> {
        let version = abi_version();
        if version != ABI_VERSION {
            return Err(Error::AbiMismatch(version));
        }
        let path = CString::new(sdk_dir).map_err(|_| Error::InvalidPath)?;
        let flags = u32::from(options.allow_hardware) | (u32::from(options.keep_engine) << 1);
        let mut handle = ptr::null_mut();
        check(unsafe { ffi::wmx3c_open(path.as_ptr(), flags, timeout_ms, &mut handle) })?;
        Ok(Self { handle })
    }

    /// Consume the handle even on error. Stop motion and communication separately.
    pub fn close(mut self) -> Result<()> {
        let handle = std::mem::replace(&mut self.handle, ptr::null_mut());
        check(unsafe { ffi::wmx3c_close(handle) })
    }

    pub fn start_communication(&mut self, timeout_ms: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_start_communication(self.handle, timeout_ms) })
    }

    /// Closes this device's log and discards unread samples before stopping communication.
    pub fn stop_communication(&mut self, timeout_ms: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_stop_communication(self.handle, timeout_ms) })
    }

    pub fn status(&mut self) -> Result<Status> {
        self.snapshot(&[], &mut [])
    }

    /// Read engine and axes in one call. Output order matches the axis slice.
    pub fn snapshot(&mut self, axes: &[u32], out: &mut [AxisStatus]) -> Result<Status> {
        if axes.len() != out.len() {
            return Err(Error::InvalidBuffer);
        }
        let count = u32::try_from(axes.len()).map_err(|_| Error::InvalidBuffer)?;
        let mut status = Status::default();
        check(unsafe {
            ffi::wmx3c_get_status(
                self.handle,
                &mut status,
                axes.as_ptr(),
                count,
                out.as_mut_ptr(),
            )
        })?;
        Ok(status)
    }

    pub fn axis_status(&mut self, axis: u32) -> Result<AxisStatus> {
        let mut out = AxisStatus::default();
        check(unsafe { ffi::wmx3c_get_axis_status(self.handle, axis, &mut out) })?;
        Ok(out)
    }

    pub fn set_servo(&mut self, axis: u32, on: bool, timeout_ms: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_set_servo(self.handle, axis, on.into(), timeout_ms) })
    }

    pub fn move_absolute(&mut self, axis: u32, target: f64, profile: Profile) -> Result<()> {
        check(unsafe { ffi::wmx3c_move_absolute(self.handle, axis, target, &profile) })
    }

    pub fn move_relative(&mut self, axis: u32, distance: f64, profile: Profile) -> Result<()> {
        check(unsafe { ffi::wmx3c_move_relative(self.handle, axis, distance, &profile) })
    }

    pub fn jog(&mut self, axis: u32, profile: Profile) -> Result<()> {
        check(unsafe { ffi::wmx3c_jog(self.handle, axis, &profile) })
    }

    /// Wait for Idle. Error::Native(WAIT_TIMEOUT) leaves the motion active.
    pub fn wait(&mut self, axis: u32, timeout_ms: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_wait(self.handle, axis, timeout_ms) })
    }

    pub fn clear_axis_alarm(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_clear_axis_alarm(self.handle, axis) })
    }

    pub fn clear_amp_alarm(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_clear_amp_alarm(self.handle, axis) })
    }

    pub fn home(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_home(self.handle, axis) })
    }

    pub fn pause(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_pause(self.handle, axis) })
    }

    pub fn resume(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_resume(self.handle, axis) })
    }

    pub fn stop(&mut self, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_stop(self.handle, axis) })
    }

    pub fn read_input_bit(&mut self, address: u32, bit: u32) -> Result<bool> {
        let mut out = 0;
        check(unsafe { ffi::wmx3c_read_input_bit(self.handle, address, bit, &mut out) })?;
        Ok(out != 0)
    }

    pub fn read_output_bit(&mut self, address: u32, bit: u32) -> Result<bool> {
        let mut out = 0;
        check(unsafe { ffi::wmx3c_read_output_bit(self.handle, address, bit, &mut out) })?;
        Ok(out != 0)
    }

    pub fn write_output_bit(&mut self, address: u32, bit: u32, value: bool) -> Result<()> {
        check(unsafe { ffi::wmx3c_write_output_bit(self.handle, address, bit, value.into()) })
    }

    pub fn read_input_byte(&mut self, address: u32) -> Result<u8> {
        let mut out = 0;
        check(unsafe { ffi::wmx3c_read_input_byte(self.handle, address, &mut out) })?;
        Ok(out)
    }

    pub fn read_output_byte(&mut self, address: u32) -> Result<u8> {
        let mut out = 0;
        check(unsafe { ffi::wmx3c_read_output_byte(self.handle, address, &mut out) })?;
        Ok(out)
    }

    pub fn write_output_byte(&mut self, address: u32, value: u8) -> Result<()> {
        check(unsafe { ffi::wmx3c_write_output_byte(self.handle, address, value) })
    }

    pub fn log_start(&mut self, channel: u32, axis: u32) -> Result<()> {
        check(unsafe { ffi::wmx3c_log_start(self.handle, channel, axis) })
    }

    /// Reuse caller-owned storage. Only the returned slice contains fresh samples.
    pub fn log_read<'a>(&mut self, buffer: &'a mut [LogSample]) -> Result<LogBatch<'a>> {
        if buffer.is_empty() {
            return Err(Error::InvalidBuffer);
        }
        let capacity = u32::try_from(buffer.len()).map_err(|_| Error::InvalidBuffer)?;
        let (mut count, mut overflow) = (0, 0);
        check(unsafe {
            ffi::wmx3c_log_read(
                self.handle,
                buffer.as_mut_ptr(),
                capacity,
                &mut count,
                &mut overflow,
            )
        })?;
        Ok(LogBatch {
            samples: &buffer[..count as usize],
            overflow: overflow != 0,
        })
    }

    /// Stop recording. Drain remaining samples with log_read before log_close.
    pub fn log_stop(&mut self) -> Result<()> {
        check(unsafe { ffi::wmx3c_log_stop(self.handle) })
    }

    pub fn log_close(&mut self) -> Result<()> {
        check(unsafe { ffi::wmx3c_log_close(self.handle) })
    }
}
