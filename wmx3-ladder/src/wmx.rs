//! WMX3 through the C++ shim.
use crate::runtime::{Backend, Result};
use std::ffi::{c_char, c_int, c_uchar, c_uint, c_void, CString};

extern "C" {
    fn ladder_open(sdk: *const c_char, out: *mut *mut c_void) -> c_int;
    fn ladder_close(device: *mut c_void);
    fn ladder_read_inputs(device: *mut c_void, at: c_int, size: c_int, data: *mut c_uchar) -> c_int;
    fn ladder_write_outputs(device: *mut c_void, at: c_int, size: c_int, data: *mut c_uchar) -> c_int;
    fn ladder_read_memory(device: *mut c_void, at: c_uint, size: c_uint, data: *mut c_uchar) -> c_int;
    fn ladder_write_memory(device: *mut c_void, at: c_uint, size: c_uint, data: *mut c_uchar) -> c_int;
    fn ladder_set_virtual_input(device: *mut c_void, at: c_int, bit: c_int, on: c_uchar) -> c_int;
}

pub struct Wmx(*mut c_void);
// The runtime is behind a mutex, so one thread uses the device at a time.
unsafe impl Send for Wmx {}

fn check(code: c_int, what: &str) -> Result<()> {
    match code {
        0 => Ok(()),
        -1 => Err(format!("{what}: Simulation must be the only WMX3 platform")),
        _ => Err(format!("{what}: WMX3 error {code}")),
    }
}

impl Wmx {
    pub fn open(sdk: &str) -> Result<Wmx> {
        let path = CString::new(sdk).map_err(|e| e.to_string())?;
        let mut device = std::ptr::null_mut();
        // The engine may still be starting or ending for another application.
        for attempt in 1.. {
            let code = unsafe { ladder_open(path.as_ptr(), &mut device) };
            if code <= 0 || attempt == 5 {
                check(code, "CreateDevice")?;
                break;
            }
            std::thread::sleep(std::time::Duration::from_secs(1));
        }
        Ok(Wmx(device))
    }
}

impl Backend for Wmx {
    fn read_inputs(&mut self, at: usize, data: &mut [u8]) -> Result<()> {
        check(unsafe { ladder_read_inputs(self.0, at as _, data.len() as _, data.as_mut_ptr()) }, "read inputs")
    }
    fn write_outputs(&mut self, at: usize, data: &[u8]) -> Result<()> {
        let mut copy = data.to_vec();
        check(unsafe { ladder_write_outputs(self.0, at as _, copy.len() as _, copy.as_mut_ptr()) }, "write outputs")
    }
    fn read_memory(&mut self, at: usize, data: &mut [u8]) -> Result<()> {
        check(unsafe { ladder_read_memory(self.0, at as _, data.len() as _, data.as_mut_ptr()) }, "read user memory")
    }
    fn write_memory(&mut self, at: usize, data: &[u8]) -> Result<()> {
        let mut copy = data.to_vec();
        check(unsafe { ladder_write_memory(self.0, at as _, copy.len() as _, copy.as_mut_ptr()) }, "write user memory")
    }
    fn close(&mut self) {
        unsafe { ladder_close(std::mem::replace(&mut self.0, std::ptr::null_mut())) }
    }
    fn set_virtual_input(&mut self, at: usize, bit: u8, on: bool) -> Result<()> {
        check(unsafe { ladder_set_virtual_input(self.0, at as _, bit as _, on as _) }, "set virtual input")
    }
}
