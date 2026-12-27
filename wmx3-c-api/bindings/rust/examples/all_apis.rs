//! Rust counterpart of examples/all_apis.c for a dedicated Simulation engine.
use std::{
    thread::sleep,
    time::{Duration, Instant},
};
use wmx3c::{
    abi_version, AxisStatus, Device, Error, Log, LogSample, Profile, WaitOutcome, ABI_VERSION,
    AXIS_IDLE, ENGINE_COMMUNICATING, WAIT_TIMEOUT,
};

type Result<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;
const AXIS: u32 = 1;
const TIMEOUT_MS: u32 = 5000;
const TICK: Duration = Duration::from_millis(5);

fn wait_for(
    dev: &mut Device,
    condition: &str,
    ready: impl Fn(&AxisStatus) -> bool,
) -> Result<AxisStatus> {
    // The latest status can lag the command result by a cycle.
    let deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < deadline {
        sleep(TICK);
        let state = dev.axis_status(AXIS)?;
        if ready(&state) {
            return Ok(state);
        }
    }
    Err(format!("timed out waiting for {condition}").into())
}

fn at_position(dev: &mut Device, target: f64) -> Result {
    wait_for(dev, "idle at target", |s| {
        s.op_state == AXIS_IDLE && (s.command_position - target).abs() < 1e-6
    })?;
    Ok(())
}

fn digital_io(dev: &mut Device) -> Result {
    let input = dev.read_input_byte(0)?;
    if dev.read_input_bit(0, 0)? != (input & 1 != 0) {
        return Err("input bit mismatch".into());
    }
    dev.write_output_byte(0, 0x40)?;
    dev.write_output_bit(0, 2, true)?;
    for _ in 0..200 {
        sleep(TICK);
        if dev.read_output_byte(0)? == 0x44 && dev.read_output_bit(0, 2)? {
            println!("I/O: output byte 0 = 0x44");
            return Ok(());
        }
    }
    Err("output mismatch".into())
}

#[derive(Default)]
struct Cycles {
    last: Option<i64>,
    total: usize,
}

impl Cycles {
    // Both states allow reads. Only an empty read after stop completes the log.
    fn drain<S>(&mut self, log: &mut Log<'_, S>, deadline: Instant) -> Result {
        let mut samples = [LogSample::default(); 100];
        loop {
            if Instant::now() >= deadline {
                return Err("move or log drain timed out".into());
            }
            let batch = log.read(&mut samples)?;
            if batch.overflow {
                return Err("log overflow".into());
            }
            if batch.samples.is_empty() {
                return Ok(());
            }
            for sample in batch.samples {
                if self.last.is_some_and(|cycle| sample.cycle != cycle + 1) {
                    return Err("missing log cycle".into());
                }
                self.last = Some(sample.cycle);
                self.total += 1;
            }
        }
    }
}

fn record_move(dev: &mut Device, profile: Profile, start: f64) -> Result {
    let mut cycles = Cycles::default();
    let mut recording = dev.record(0, AXIS)?;
    recording.move_relative(200., profile)?;
    let deadline = Instant::now() + Duration::from_millis(TIMEOUT_MS.into());
    while recording.wait_for_idle(Duration::from_millis(20))? == WaitOutcome::TimedOut {
        cycles.drain(&mut recording, deadline)?;
    }
    let mut stopped = recording.stop()?;
    cycles.drain(&mut stopped, deadline)?;
    stopped.close()?;
    if cycles.total == 0 {
        return Err("empty log".into());
    }
    at_position(dev, start + 200.)?;
    println!("Relative +200: {} consecutive samples", cycles.total);
    Ok(())
}

fn motion(dev: &mut Device) -> Result {
    let profile = Profile {
        velocity: 1000.,
        acceleration: 10000.,
        deceleration: 10000.,
    };
    dev.clear_axis_alarm(AXIS)?;
    dev.clear_amp_alarm(AXIS)?;
    dev.set_servo(AXIS, true, TIMEOUT_MS)?;
    wait_for(dev, "servo on", |s| s.servo_on != 0 && s.amp_alarm == 0)?;
    dev.home(AXIS)?;
    dev.wait(AXIS, TIMEOUT_MS)?;
    let home = wait_for(dev, "home", |s| s.home_done != 0 && s.op_state == AXIS_IDLE)?;
    if home.home_error != 0 {
        return Err(format!("home error {}", home.home_error).into());
    }
    let start = home.command_position;
    println!("Home: {start:.3}");
    record_move(dev, profile, start)?;

    dev.jog(
        AXIS,
        Profile {
            velocity: -200.,
            ..profile
        },
    )?;
    wait_for(dev, "negative jog", |s| s.command_velocity < 0.)?;
    dev.stop(AXIS)?;
    dev.wait(AXIS, TIMEOUT_MS)?;
    dev.move_absolute(AXIS, start, profile)?;
    sleep(TICK);
    dev.pause(AXIS)?;
    wait_for(dev, "pause", |s| {
        s.motion_paused != 0 && s.command_velocity == 0.
    })?;
    dev.resume(AXIS)?;
    dev.wait(AXIS, TIMEOUT_MS)?;
    at_position(dev, start)?;
    println!("Jog, stop, pause, resume and return: OK");
    Ok(())
}

// Run every cleanup step, preserving the first failure.
fn cleanup(result: &mut Result, operation: &str, outcome: wmx3c::Result<()>) {
    if let Err(e) = outcome {
        eprintln!("{operation}: {e}");
        if result.is_ok() {
            *result = Err(e.into());
        }
    }
}

fn exercise(dev: &mut Device) -> Result {
    let mut axes = [AxisStatus::default(); 2];
    let status = dev.snapshot(&[AXIS, 0], &mut axes)?;
    if status.engine_state != ENGINE_COMMUNICATING
        || status.emergency_stop != 0
        || axes[0].servo_on != 0
        || axes[0].op_state != AXIS_IDLE
    {
        return Err("expected communication and idle axis 1 with servo off".into());
    }
    let saved = dev.read_output_byte(0)?;
    let mut io = digital_io(dev);
    cleanup(&mut io, "restore output", dev.write_output_byte(0, saved));
    io?;

    let mut result = motion(dev);
    if result.is_err() {
        cleanup(&mut result, "stop", dev.stop(AXIS));
        cleanup(&mut result, "wait", dev.wait(AXIS, TIMEOUT_MS));
    }
    cleanup(
        &mut result,
        "servo off",
        dev.set_servo(AXIS, false, TIMEOUT_MS),
    );
    result
}

fn run() -> Result {
    let path = std::env::args().nth(1).ok_or("usage: all_apis SDK_DIR")?;
    let version = abi_version();
    if version != ABI_VERSION {
        return Err(Error::AbiMismatch(version).into());
    }
    let message = Error::Native(WAIT_TIMEOUT).to_string();
    println!("ABI {version}, wait timeout: {message}");
    let mut dev = Device::open(&path, TIMEOUT_MS)?;
    if dev.status()?.engine_state == ENGINE_COMMUNICATING {
        return Err("Simulation already communicating".into());
    }
    let mut result = match dev.start_communication(TIMEOUT_MS) {
        Ok(()) => exercise(&mut dev),
        Err(e) => Err(e.into()),
    };
    cleanup(
        &mut result,
        "stop communication",
        dev.stop_communication(TIMEOUT_MS),
    );
    cleanup(&mut result, "close device", dev.close());
    result
}

fn main() -> std::process::ExitCode {
    match run() {
        Ok(()) => {
            println!("PASS");
            std::process::ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e}");
            std::process::ExitCode::FAILURE
        }
    }
}
