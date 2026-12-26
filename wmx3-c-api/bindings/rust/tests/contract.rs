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

#[test]
fn all_apis_example_covers_header() {
    let header = include_str!("../../../include/wmx3c.h");
    let example = include_str!("../examples/all_apis.rs");
    let mut count = 0;
    for declaration in header.split("WMX3C_CALL wmx3c_").skip(1) {
        let (name, _) = declaration.split_once('(').unwrap();
        let call = match name {
            "abi_version" => "abi_version(".to_owned(),
            "error_message" => "Error::Native(WAIT_TIMEOUT).to_string()".to_owned(), // Display
            "open" => "Device::open(".to_owned(),
            "get_status" => ".snapshot(".to_owned(),
            "get_axis_status" => ".axis_status(".to_owned(),
            "log_start" => "dev.record(".to_owned(),
            "log_read" => "log.read(".to_owned(),
            "log_stop" => "recording.stop(".to_owned(),
            "log_close" => "stopped.close(".to_owned(),
            method => format!(".{method}("),
        };
        assert!(
            example.contains(&call),
            "missing wmx3c_{name} in all_apis.rs"
        );
        count += 1;
    }
    assert!(count >= 29, "unexpected header format or removed API");
}
