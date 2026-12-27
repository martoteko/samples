use std::{
    error::Error as StdError,
    time::{Duration, Instant},
};
use wmx3c::*;

type TestResult = std::result::Result<(), Box<dyn StdError>>;
const MS: u32 = 5000;

// The status snapshot can lag the wait result by a communication cycle.
fn check_endpoint(device: &mut Device, target: f64) -> TestResult {
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline {
        let state = device.axis_status(1)?;
        if state.op_state == AXIS_IDLE && (state.command_position - target).abs() < 1e-6 {
            return Ok(());
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    Err(format!("axis 1 did not settle at {target}").into())
}

// Return through ? with the log live. The next start on the same channel
// will fail if the recording guard did not close the native memory log.
fn abort_recording(device: &mut Device) -> wmx3c::Result<()> {
    let mut recording = device.record(0, 1)?;
    recording.read(&mut [])?;
    Ok(())
}

fn check_guards(device: &mut Device) -> TestResult {
    assert_eq!(abort_recording(device), Err(Error::InvalidBuffer));
    let mut recording = device.record(0, 1)?;
    assert_eq!(
        recording.wait_for_idle(Duration::from_millis(100))?,
        WaitOutcome::Idle
    );
    let mut stopped = recording.stop()?;
    let mut buffer = [LogSample::default(); 8];
    let batch = stopped.read(&mut buffer)?;
    drop(stopped);
    assert!(!batch.overflow);
    device.record(0, 1)?.stop()?.close()?;
    Ok(())
}

fn exercise(device: &mut Device) -> TestResult {
    let mut states = [AxisStatus::default(); 2];
    let status = device.snapshot(&[1, 0], &mut states)?;
    if status.engine_state != ENGINE_COMMUNICATING
        || status.emergency_stop != 0
        || states[0].servo_on != 0
        || states[0].op_state != AXIS_IDLE
    {
        return Err("expected an idle simulation axis 1".into());
    }
    // Only the SDK wait timeout becomes a polling outcome.
    assert_eq!(
        device.wait_for_idle(u32::MAX, Duration::from_millis(20)),
        Err(Error::Native(-1))
    );
    let original = device.read_output_byte(0)?;
    let io = (|| -> TestResult {
        device.write_output_bit(0, 2, original & 4 == 0)?;
        std::thread::sleep(Duration::from_millis(20));
        if device.read_output_bit(0, 2)? != (original & 4 == 0) {
            return Err("output bit mismatch".into());
        }
        Ok(())
    })();
    device.write_output_byte(0, original)?;
    io?;

    let motion = (|| -> TestResult {
        device.set_servo(1, true, MS)?;
        check_guards(device)?;
        let start = device.axis_status(1)?.command_position;
        let profile = Profile {
            velocity: 1000.,
            acceleration: 10000.,
            deceleration: 10000.,
        };
        device.log_start(0, 1)?;
        device.move_relative(1, 200., profile)?;
        let mut samples = [LogSample::default(); 7];
        let mut last_cycle = None;
        let mut count = 0;
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut stopped = false;
        loop {
            if Instant::now() >= deadline {
                return Err("motion or drain timed out".into());
            }
            if !stopped {
                match device.wait(1, 20) {
                    Ok(()) => {
                        device.log_stop()?;
                        stopped = true;
                    }
                    Err(Error::Native(WAIT_TIMEOUT)) => (),
                    Err(e) => return Err(e.into()),
                }
            }
            loop {
                if Instant::now() >= deadline {
                    return Err("log drain timed out".into());
                }
                let batch = device.log_read(&mut samples)?;
                if batch.overflow {
                    return Err("log overflow".into());
                }
                for sample in batch.samples {
                    if last_cycle.is_some_and(|cycle| sample.cycle != cycle + 1) {
                        return Err("missing log cycle".into());
                    }
                    count += 1;
                    last_cycle = Some(sample.cycle);
                }
                if batch.samples.is_empty() {
                    break;
                }
            }
            if stopped {
                break;
            }
        }
        device.log_close()?;
        check_endpoint(device, start + 200.)?;
        if count < 8 {
            return Err("insufficient log samples".into());
        }
        device.move_absolute(1, start, profile)?;
        device.wait(1, MS)?;
        check_endpoint(device, start)?;
        println!("axis 1 returned to {start}, {count} consecutive samples");
        Ok(())
    })();
    if motion.is_err() {
        let _ = device.stop(1);
        let _ = device.wait(1, MS);
    }
    let servo = device.set_servo(1, false, MS);
    motion?;
    servo?;
    Ok(())
}

#[test]
#[ignore = "requires exclusive WMX3 Simulation with axes 0 and 1"]
fn simulation() -> TestResult {
    let mut device = Device::open(&std::env::var("WMX3_ROOT")?, MS)?;
    if device.status()?.engine_state == ENGINE_COMMUNICATING {
        return Err("simulation already in use".into());
    }
    assert_eq!(device.snapshot(&[1], &mut []), Err(Error::InvalidBuffer));
    assert_eq!(device.axis_status(u32::MAX), Err(Error::Native(-1)));
    assert!(matches!(
        device.log_read(&mut []),
        Err(Error::InvalidBuffer)
    ));
    let run = device
        .start_communication(MS)
        .map_err(Into::into)
        .and_then(|_| exercise(&mut device));
    let stop = device.stop_communication(MS);
    let close = device.close();
    run?;
    stop?;
    close?;
    Ok(())
}
