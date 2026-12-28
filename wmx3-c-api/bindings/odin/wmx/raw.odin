package wmx

foreign import lib "system:wmx3c"
Device :: struct {}
Error :: enum i32 { None = 0, Argument = -1, Buffer = -4, Timeout = 65616, Verification = -1000 }

Profile :: struct {
	velocity: f64,
	acceleration: f64,
	deceleration: f64,
}

Status :: struct {
	cycle: i64,
	cycle_time_ms: f64,
	engine_state: i32,
	emergency_stop: u32,
}

AxisStatus :: struct {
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

LogSample :: struct {
	cycle: i64,
	command_position: f64,
	actual_position: f64,
	command_velocity: f64,
	actual_velocity: f64,
	op_state: i32,
	detail_op_state: i32,
}

foreign lib {
	@(link_name="wmx3c_abi_version") abi_version :: proc "c"() -> u32 ---
	@(link_name="wmx3c_error_message") error_message :: proc "c"(code: i32, buffer: ^u8, capacity: u32) -> Error ---
	@(link_name="wmx3c_open") open :: proc "c"(sdk_dir: cstring, flags: u32, timeout_ms: u32, dest: ^^Device) -> Error ---
	@(link_name="wmx3c_close") close :: proc "c"(device: ^Device) -> Error ---
	@(link_name="wmx3c_start_communication") start_communication :: proc "c"(device: ^Device, timeout_ms: u32) -> Error ---
	@(link_name="wmx3c_stop_communication") stop_communication :: proc "c"(device: ^Device, timeout_ms: u32) -> Error ---
	@(link_name="wmx3c_get_status") get_status :: proc "c"(device: ^Device, out_status: ^Status, axes: ^u32, count: u32, out_axes: ^AxisStatus) -> Error ---
	@(link_name="wmx3c_get_axis_status") get_axis_status :: proc "c"(device: ^Device, id: u32, dest: ^AxisStatus) -> Error ---
	@(link_name="wmx3c_set_servo") set_servo :: proc "c"(device: ^Device, id: u32, on: u32, timeout_ms: u32) -> Error ---
	@(link_name="wmx3c_clear_axis_alarm") clear_axis_alarm :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_clear_amp_alarm") clear_amp_alarm :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_home") home :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_move_absolute") move_absolute :: proc "c"(device: ^Device, id: u32, target: f64, speed: ^Profile) -> Error ---
	@(link_name="wmx3c_move_relative") move_relative :: proc "c"(device: ^Device, id: u32, distance: f64, speed: ^Profile) -> Error ---
	@(link_name="wmx3c_jog") jog :: proc "c"(device: ^Device, id: u32, speed: ^Profile) -> Error ---
	@(link_name="wmx3c_pause") pause :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_resume") resume :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_stop") stop :: proc "c"(device: ^Device, id: u32) -> Error ---
	@(link_name="wmx3c_wait") wait :: proc "c"(device: ^Device, id: u32, timeout_ms: u32) -> Error ---
	@(link_name="wmx3c_read_input_bit") read_input_bit :: proc "c"(device: ^Device, address: u32, bit: u32, dest: ^u8) -> Error ---
	@(link_name="wmx3c_read_output_bit") read_output_bit :: proc "c"(device: ^Device, address: u32, bit: u32, dest: ^u8) -> Error ---
	@(link_name="wmx3c_write_output_bit") write_output_bit :: proc "c"(device: ^Device, address: u32, bit: u32, value: u8) -> Error ---
	@(link_name="wmx3c_read_input_byte") read_input_byte :: proc "c"(device: ^Device, address: u32, dest: ^u8) -> Error ---
	@(link_name="wmx3c_read_output_byte") read_output_byte :: proc "c"(device: ^Device, address: u32, dest: ^u8) -> Error ---
	@(link_name="wmx3c_write_output_byte") write_output_byte :: proc "c"(device: ^Device, address: u32, value: u8) -> Error ---
	@(link_name="wmx3c_log_start") log_start :: proc "c"(device: ^Device, channel: u32, id: u32) -> Error ---
	@(link_name="wmx3c_log_read") log_read :: proc "c"(device: ^Device, samples: ^LogSample, capacity: u32, count: ^u32, overflow: ^u32) -> Error ---
	@(link_name="wmx3c_log_stop") log_stop :: proc "c"(device: ^Device) -> Error ---
	@(link_name="wmx3c_log_close") log_close :: proc "c"(device: ^Device) -> Error ---
}
