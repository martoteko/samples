const std = @import("std");
pub const c = @cImport({
    @cInclude("wmx3c.h");
});
pub const Profile = c.wmx3c_profile;
pub const Status = c.wmx3c_status;
pub const AxisStatus = c.wmx3c_axis_status;
pub const LogSample = c.wmx3c_log_sample;
pub const LogBatch = struct { samples: []const LogSample, overflow: bool };
pub const Error = error{ Native, WaitTimeout, Closed, WrongThread, InvalidArgument, AbiMismatch };
threadlocal var code: i32 = 0;
/// Last failed native call on this thread.
pub fn lastCode() i32 {
    return code;
}
fn check(rc: i32) Error!void {
    if (rc == 0) return;
    code = rc;
    if (rc == c.WMX3C_WAIT_TIMEOUT) return error.WaitTimeout;
    return error.Native;
}
pub fn abiVersion() u32 {
    return c.wmx3c_abi_version();
}
pub fn errorMessage(rc: i32, buf: *[c.WMX3C_ERROR_CAPACITY]u8) Error![]const u8 {
    try check(c.wmx3c_error_message(rc, buf, buf.len));
    return std.mem.sliceTo(buf, 0);
}
pub const Options = struct { timeout_ms: u32 = 5000, allow_hardware: bool = false, keep_engine: bool = false };

/// Single owner. Never copy an open Device.
pub const Device = struct {
    handle: ?*c.wmx3c_device,
    owner: std.Thread.Id,
    pub fn open(dir: [:0]const u8, options: Options) Error!Device {
        if (abiVersion() != c.WMX3C_ABI_VERSION) return error.AbiMismatch;
        if (std.mem.indexOfScalar(u8, dir, 0) != null) return error.InvalidArgument;
        var flags: u32 = 0;
        if (options.allow_hardware) flags |= c.WMX3C_OPEN_ALLOW_HARDWARE;
        if (options.keep_engine) flags |= c.WMX3C_OPEN_KEEP_ENGINE;
        var handle: ?*c.wmx3c_device = null;
        try check(c.wmx3c_open(dir.ptr, flags, options.timeout_ms, &handle));
        return .{ .handle = handle, .owner = std.Thread.getCurrentId() };
    }
    fn get(self: *const Device) Error!*c.wmx3c_device {
        if (self.owner != std.Thread.getCurrentId()) return error.WrongThread;
        return self.handle orelse error.Closed;
    }
    pub fn close(self: *Device) Error!void {
        const handle = try self.get();
        self.handle = null;
        try check(c.wmx3c_close(handle));
    }
    pub fn getStatus(self: *const Device, axes: []const u32, out: []AxisStatus) Error!Status {
        if (axes.len != out.len or axes.len > std.math.maxInt(u32)) return error.InvalidArgument;
        var status: Status = undefined;
        try check(c.wmx3c_get_status(try self.get(), &status, if (axes.len == 0) null else axes.ptr, @intCast(axes.len), if (out.len == 0) null else out.ptr));
        return status;
    }
    pub fn getAxisStatus(self: *const Device, axis: u32) Error!AxisStatus {
        var out: AxisStatus = undefined;
        try check(c.wmx3c_get_axis_status(try self.get(), axis, &out));
        return out;
    }
    pub fn logRead(self: *const Device, buf: []LogSample) Error!LogBatch {
        if (buf.len == 0 or buf.len > std.math.maxInt(u32)) return error.InvalidArgument;
        var count: u32 = undefined;
        var overflow: u32 = undefined;
        try check(c.wmx3c_log_read(try self.get(), buf.ptr, @intCast(buf.len), &count, &overflow));
        return .{ .samples = buf[0..count], .overflow = overflow != 0 };
    }
    pub fn startCommunication(self: *const Device, timeout: u32) Error!void {
        try check(c.wmx3c_start_communication(try self.get(), timeout));
    }

    pub fn stopCommunication(self: *const Device, timeout: u32) Error!void {
        try check(c.wmx3c_stop_communication(try self.get(), timeout));
    }

    pub fn setServo(self: *const Device, axis: u32, on: bool, timeout: u32) Error!void {
        try check(c.wmx3c_set_servo(try self.get(), axis, @intFromBool(on), timeout));
    }

    pub fn clearAxisAlarm(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_clear_axis_alarm(try self.get(), axis));
    }

    pub fn clearAmpAlarm(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_clear_amp_alarm(try self.get(), axis));
    }

    pub fn home(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_home(try self.get(), axis));
    }

    pub fn moveAbsolute(self: *const Device, axis: u32, target: f64, profile: Profile) Error!void {
        try check(c.wmx3c_move_absolute(try self.get(), axis, target, &profile));
    }

    pub fn moveRelative(self: *const Device, axis: u32, distance: f64, profile: Profile) Error!void {
        try check(c.wmx3c_move_relative(try self.get(), axis, distance, &profile));
    }

    pub fn jog(self: *const Device, axis: u32, profile: Profile) Error!void {
        try check(c.wmx3c_jog(try self.get(), axis, &profile));
    }

    pub fn pause(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_pause(try self.get(), axis));
    }

    pub fn resumeMotion(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_resume(try self.get(), axis));
    }

    pub fn stop(self: *const Device, axis: u32) Error!void {
        try check(c.wmx3c_stop(try self.get(), axis));
    }

    pub fn wait(self: *const Device, axis: u32, timeout: u32) Error!void {
        try check(c.wmx3c_wait(try self.get(), axis, timeout));
    }

    pub fn readInputBit(self: *const Device, address: u32, bit: u32) Error!bool {
        var out: u8 = undefined;
        try check(c.wmx3c_read_input_bit(try self.get(), address, bit, &out));
        return out != 0;
    }

    pub fn readOutputBit(self: *const Device, address: u32, bit: u32) Error!bool {
        var out: u8 = undefined;
        try check(c.wmx3c_read_output_bit(try self.get(), address, bit, &out));
        return out != 0;
    }

    pub fn writeOutputBit(self: *const Device, address: u32, bit: u32, on: bool) Error!void {
        try check(c.wmx3c_write_output_bit(try self.get(), address, bit, @intFromBool(on)));
    }

    pub fn readInputByte(self: *const Device, address: u32) Error!u8 {
        var out: u8 = undefined;
        try check(c.wmx3c_read_input_byte(try self.get(), address, &out));
        return out;
    }

    pub fn readOutputByte(self: *const Device, address: u32) Error!u8 {
        var out: u8 = undefined;
        try check(c.wmx3c_read_output_byte(try self.get(), address, &out));
        return out;
    }

    pub fn writeOutputByte(self: *const Device, address: u32, value: u8) Error!void {
        try check(c.wmx3c_write_output_byte(try self.get(), address, value));
    }

    pub fn logStart(self: *const Device, channel: u32, axis: u32) Error!void {
        try check(c.wmx3c_log_start(try self.get(), channel, axis));
    }

    pub fn logStop(self: *const Device) Error!void {
        try check(c.wmx3c_log_stop(try self.get()));
    }

    pub fn logClose(self: *const Device) Error!void {
        try check(c.wmx3c_log_close(try self.get()));
    }
};
test "ABI and native errors" {
    try std.testing.expectEqual(@as(u32, 1), abiVersion());
    var buf: [c.WMX3C_ERROR_CAPACITY]u8 = undefined;
    try std.testing.expect((try errorMessage(c.WMX3C_WAIT_TIMEOUT, &buf)).len > 0);
    try std.testing.expectError(error.WaitTimeout, check(c.WMX3C_WAIT_TIMEOUT));
    try std.testing.expectEqual(@as(i32, 65616), lastCode());
}
test "invalid buffers and closed handle" {
    var dev = Device{ .owner = std.Thread.getCurrentId(), .handle = null };
    try std.testing.expectError(error.InvalidArgument, dev.getStatus(&.{0}, &.{}));
    try std.testing.expectError(error.InvalidArgument, dev.logRead(&.{}));
    try std.testing.expectError(error.Closed, dev.close());
}

test "x64 ABI layout" {
    try std.testing.expectEqual(24, @sizeOf(Profile));
    try std.testing.expectEqual(24, @sizeOf(Status));
    try std.testing.expectEqual(96, @sizeOf(AxisStatus));
    try std.testing.expectEqual(48, @sizeOf(LogSample));
}

test "owner check before native call" {
    var dev = Device{ .owner = std.Thread.getCurrentId() +% 1, .handle = null };
    try std.testing.expectError(error.WrongThread, dev.close());
}
