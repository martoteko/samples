use wmx3c::Device;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let sdk = std::env::args().nth(1).ok_or("usage: status SDK_DIR")?;
    let mut device = Device::open(&sdk, 5000)?;
    let axis = device.axis_status(0)?;
    device.close()?;
    println!(
        "axis 0 command={} actual={}",
        axis.command_position, axis.actual_position
    );
    Ok(())
}
