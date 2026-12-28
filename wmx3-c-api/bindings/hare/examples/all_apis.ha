use fmt;
use os;
use time;
use wmx;
use wmx::{check, failure};

let cleanup_error: i32 = 0;

fn cleanup(code: i32) void = {
	if (cleanup_error == 0) cleanup_error = code;
};

type phase = enum { SERVO, HOME, POSITION, JOG, PAUSE };

fn observe(d: *opaque, want: phase, target: f64 = 0.0) (f64 | failure) = {
	let s = wmx::AxisStatus { ... };
	for (let i = 0; i < 200; i += 1) {
		time::sleep(5 * time::MILLISECOND);
		check(wmx::get_axis_status(d, 1, &s))?;
		const ready = switch (want) {
		case phase::SERVO => yield s.servo_on != 0 && s.amp_alarm == 0;
		case phase::HOME => yield s.op_state == 0 && s.home_done != 0 && s.home_error == 0;
		case phase::POSITION =>
			const delta = s.command_position - target;
			yield s.op_state == 0 && delta > -0.000001 && delta < 0.000001;
		case phase::JOG => yield s.command_velocity < 0.0;
		case phase::PAUSE => yield s.motion_paused != 0 && s.command_velocity == 0.0;
		};
		if (ready) return s.command_position;
	};
	return -1000: failure;
};

fn io(d: *opaque) (void | failure) = {
	let bit = 0u8, val = 0u8, saved = 0u8;
	check(wmx::read_input_bit(d, 0, 0, &bit))?;
	check(wmx::read_input_byte(d, 0, &val))?;
	if (bit != (val & 1)) return -1000: failure;
	check(wmx::read_output_byte(d, 0, &saved))?;
	defer cleanup(wmx::write_output_byte(d, 0, saved));
	check(wmx::write_output_byte(d, 0, 0x40))?;
	check(wmx::write_output_bit(d, 0, 2, 1))?;
	for (let i = 0; i < 200; i += 1) {
		time::sleep(5 * time::MILLISECOND);
		check(wmx::read_output_byte(d, 0, &val))?;
		check(wmx::read_output_bit(d, 0, 2, &bit))?;
		if (val == 0x44 && bit == 1) return;
	};
	return -1000: failure;
};

fn record_move(d: *opaque, speed: *wmx::Profile) (void | failure) = {
	let buf: [512]wmx::LogSample = [wmx::LogSample { ... }...];
	let previous = 0i64, count = 0z, stopped = false;
	const start = time::now(time::clock::MONOTONIC);
	check(wmx::log_start(d, 0, 1))?;
	defer cleanup(wmx::log_close(d));
	defer if (!stopped) cleanup(wmx::log_stop(d));
	check(wmx::move_relative(d, 1, 200.0, speed))?;
	for (!stopped) {
		match (wmx::wait_for(d, 1, 20)?) {
		case wmx::idle =>
			check(wmx::log_stop(d))?;
			stopped = true;
		case wmx::timedout => void;
		};
		for (true) {
			const now = time::now(time::clock::MONOTONIC);
			if (time::diff(start, now) > 10 * time::SECOND) return -1000: failure;
			const batch = wmx::read_batch(d, buf[..])?;
			if (len(batch) == 0) break;
			for (let sample .. batch) {
				if (count > 0 && sample.cycle != previous + 1) return -1000: failure;
				previous = sample.cycle;
				count += 1;
			};
		};
	};
	if (count == 0) return -1000: failure;
	fmt::println(count, "consecutive samples")!;
};

fn run(path: str) (void | failure) = {
	let msg: [256]u8 = [0...];
	check(wmx::error_message(65616, &msg[0], 256))?;
	const d = wmx::simulation(path)?;
	defer cleanup(wmx::close(d));
	let s = wmx::Status { ... };
	check(wmx::get_status(d, &s, null, 0, null))?;
	if (s.engine_state == 2) return -1000: failure;
	defer cleanup(wmx::stop_communication(d, 10000));
	check(wmx::start_communication(d, 10000))?;
	let ids = [1u32, 0u32];
	let axes: [2]wmx::AxisStatus = [wmx::AxisStatus { ... }...];
	check(wmx::get_status(d, &s, &ids[0], 2, &axes[0]))?;
	if (s.engine_state != 2 || s.emergency_stop != 0 ||
		axes[0].servo_on != 0 || axes[0].op_state != 0) return -1000: failure;
	io(d)?;
	check(cleanup_error)?;
	check(wmx::clear_axis_alarm(d, 1))?;
	check(wmx::clear_amp_alarm(d, 1))?;
	defer cleanup(wmx::set_servo(d, 1, 0, 5000));
	let finished = false;
	defer if (!finished) {
		cleanup(wmx::stop(d, 1));
		cleanup(wmx::wait(d, 1, 5000));
	};
	check(wmx::set_servo(d, 1, 1, 5000))?;
	observe(d, phase::SERVO)?;
	check(wmx::home(d, 1))?;
	check(wmx::wait(d, 1, 10000))?;
	const origin = observe(d, phase::HOME)?;
	let speed = wmx::Profile { velocity = 1000.0, acceleration = 10000.0, deceleration = 10000.0 };
	record_move(d, &speed)?;
	check(cleanup_error)?;
	observe(d, phase::POSITION, origin + 200.0)?;
	let jog = speed;
	jog.velocity = -200.0;
	check(wmx::jog(d, 1, &jog))?;
	observe(d, phase::JOG)?;
	check(wmx::stop(d, 1))?;
	check(wmx::wait(d, 1, 10000))?;
	check(wmx::move_absolute(d, 1, origin, &speed))?;
	time::sleep(5 * time::MILLISECOND);
	check(wmx::pause(d, 1))?;
	observe(d, phase::PAUSE)?;
	check(wmx::resume(d, 1))?;
	check(wmx::wait(d, 1, 10000))?;
	observe(d, phase::POSITION, origin)?;
	finished = true;
};

export fn main() void = {
	if (len(os::args) != 2) os::exit(2);
	match (run(os::args[1])) {
	case let e: failure =>
		fmt::errorln("Failure", e: i32)!;
		os::exit(1);
	case void => void;
	};
	if (cleanup_error != 0) os::exit(1);
	fmt::println("PASS")!;
};
