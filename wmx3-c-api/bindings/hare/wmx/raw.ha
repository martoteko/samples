// wmx3c.h ABI v1. Borrowed pointers are valid only for the call.

export type Profile = struct {
	velocity: f64,
	acceleration: f64,
	deceleration: f64,
};

export type Status = struct {
	cycle: i64,
	cycle_time_ms: f64,
	engine_state: i32,
	emergency_stop: u32,
};

export type AxisStatus = struct {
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
};

export type LogSample = struct {
	cycle: i64,
	command_position: f64,
	actual_position: f64,
	command_velocity: f64,
	actual_velocity: f64,
	op_state: i32,
	detail_op_state: i32,
};

export @symbol("wmx3c_abi_version") fn abi_version() u32;
export @symbol("wmx3c_error_message") fn error_message(code: i32, buffer: *u8, capacity: u32) i32;
export @symbol("wmx3c_open") fn open(sdk_dir: *u8, flags: u32, timeout_ms: u32, dest: *nullable *opaque) i32;
export @symbol("wmx3c_close") fn close(device: *opaque) i32;
export @symbol("wmx3c_start_communication") fn start_communication(device: *opaque, timeout_ms: u32) i32;
export @symbol("wmx3c_stop_communication") fn stop_communication(device: *opaque, timeout_ms: u32) i32;
export @symbol("wmx3c_get_status") fn get_status(device: *opaque, out_status: *Status, axes: nullable *u32, count: u32, out_axes: nullable *AxisStatus) i32;
export @symbol("wmx3c_get_axis_status") fn get_axis_status(device: *opaque, id: u32, dest: *AxisStatus) i32;
export @symbol("wmx3c_set_servo") fn set_servo(device: *opaque, id: u32, on: u32, timeout_ms: u32) i32;
export @symbol("wmx3c_clear_axis_alarm") fn clear_axis_alarm(device: *opaque, id: u32) i32;
export @symbol("wmx3c_clear_amp_alarm") fn clear_amp_alarm(device: *opaque, id: u32) i32;
export @symbol("wmx3c_home") fn home(device: *opaque, id: u32) i32;
export @symbol("wmx3c_move_absolute") fn move_absolute(device: *opaque, id: u32, target: f64, speed: *Profile) i32;
export @symbol("wmx3c_move_relative") fn move_relative(device: *opaque, id: u32, distance: f64, speed: *Profile) i32;
export @symbol("wmx3c_jog") fn jog(device: *opaque, id: u32, speed: *Profile) i32;
export @symbol("wmx3c_pause") fn pause(device: *opaque, id: u32) i32;
export @symbol("wmx3c_resume") fn resume(device: *opaque, id: u32) i32;
export @symbol("wmx3c_stop") fn stop(device: *opaque, id: u32) i32;
export @symbol("wmx3c_wait") fn wait(device: *opaque, id: u32, timeout_ms: u32) i32;
export @symbol("wmx3c_read_input_bit") fn read_input_bit(device: *opaque, address: u32, bit: u32, dest: *u8) i32;
export @symbol("wmx3c_read_output_bit") fn read_output_bit(device: *opaque, address: u32, bit: u32, dest: *u8) i32;
export @symbol("wmx3c_write_output_bit") fn write_output_bit(device: *opaque, address: u32, bit: u32, value: u8) i32;
export @symbol("wmx3c_read_input_byte") fn read_input_byte(device: *opaque, address: u32, dest: *u8) i32;
export @symbol("wmx3c_read_output_byte") fn read_output_byte(device: *opaque, address: u32, dest: *u8) i32;
export @symbol("wmx3c_write_output_byte") fn write_output_byte(device: *opaque, address: u32, value: u8) i32;
export @symbol("wmx3c_log_start") fn log_start(device: *opaque, channel: u32, id: u32) i32;
export @symbol("wmx3c_log_read") fn log_read(device: *opaque, samples: *LogSample, capacity: u32, count: *u32, overflow: *u32) i32;
export @symbol("wmx3c_log_stop") fn log_stop(device: *opaque) i32;
export @symbol("wmx3c_log_close") fn log_close(device: *opaque) i32;
