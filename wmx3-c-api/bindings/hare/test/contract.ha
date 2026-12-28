use wmx;

export fn main() void = {
	assert(size(wmx::Profile) == 24 && size(wmx::Status) == 24);
	assert(size(wmx::AxisStatus) == 96 && size(wmx::LogSample) == 48);
	assert(wmx::abi_version() == 1);
	assert(wmx::check(0) is void);
	assert(wmx::check(-1) is wmx::failure);
	let msg = 0u8;
	assert(wmx::error_message(65616, &msg, 1) != 0);
};
