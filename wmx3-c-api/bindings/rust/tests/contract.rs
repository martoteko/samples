use std::mem::{offset_of, size_of};
use wmx3c::*;

#[test]
fn abi_v1() {
    assert_eq!(abi_version(), ABI_VERSION);
    assert_eq!(size_of::<Status>(), 24);
    assert_eq!(size_of::<AxisStatus>(), 96);
    assert_eq!(size_of::<Profile>(), 24);
    assert_eq!(size_of::<LogSample>(), 48);
    assert_eq!(offset_of!(AxisStatus, servo_on), 44);
    assert_eq!(offset_of!(AxisStatus, motion_paused), 92);
    assert_eq!(offset_of!(LogSample, op_state), 40);
}

#[test]
fn invalid_inputs_before_connecting() {
    assert!(matches!(
        Device::open("a\0b", 5000),
        Err(Error::InvalidPath)
    ));
    assert!(matches!(Device::open("", 5000), Err(Error::Native(-1))));
    assert!(Error::Native(WAIT_TIMEOUT).to_string().contains("65616"));
}
