const std = @import("std");
pub const c = @cImport({
    @cInclude("wmx3c.h");
});
pub const Profile = c.wmx3c_profile;
pub const Status = c.wmx3c_status;
pub const AxisStatus = c.wmx3c_axis_status;
pub const LogSample = c.wmx3c_log_sample;
pub const LogBatch = struct { samples: []const LogSample, overflow: bool };
pub const Error = error{ Native, WaitTimeout, Closed, WrongThread, OutOfMemory, LogOverflow, InvalidArgument, AbiMismatch };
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

// A Zig value can be copied. Keep native pointers in one thread-local table
// and distinguish successive opens even when the SDK reuses an address.
const Entry = struct {
    handle: *c.wmx3c_device,
    log_id: ?u64 = null,
};
threadlocal var live: std.AutoHashMapUnmanaged(u64, Entry) = .empty;
var sequence = std.atomic.Value(u64).init(1);

fn nextId() u64 {
    return sequence.fetchAdd(1, .monotonic);
}

fn forget(id: u64) void {
    _ = live.remove(id);
    if (live.count() == 0) {
        live.deinit(std.heap.c_allocator);
        live = .empty;
    }
}

pub const WaitOutcome = enum { idle, timed_out };

/// Copies share one open lifetime. Closing any copy invalidates every alias.
pub const Device = struct {
    id: u64,
    owner: std.Thread.Id,
    pub fn open(dir: [:0]const u8, options: Options) Error!Device {
        if (abiVersion() != c.WMX3C_ABI_VERSION) return error.AbiMismatch;
        if (std.mem.indexOfScalar(u8, dir, 0) != null) return error.InvalidArgument;
        var flags: u32 = 0;
        if (options.allow_hardware) flags |= c.WMX3C_OPEN_ALLOW_HARDWARE;
        if (options.keep_engine) flags |= c.WMX3C_OPEN_KEEP_ENGINE;
        var handle: ?*c.wmx3c_device = null;
        try check(c.wmx3c_open(dir.ptr, flags, options.timeout_ms, &handle));
        errdefer _ = c.wmx3c_close(handle);
        const id = nextId();
        try live.put(std.heap.c_allocator, id, .{ .handle = handle.? });
        return .{ .id = id, .owner = std.Thread.getCurrentId() };
    }
    fn entry(self: *const Device) Error!*Entry {
        if (self.owner != std.Thread.getCurrentId()) return error.WrongThread;
        return live.getPtr(self.id) orelse error.Closed;
    }
    fn get(self: *const Device) Error!*c.wmx3c_device {
        return (try self.entry()).handle;
    }
    pub fn close(self: *Device) Error!void {
        const handle = try self.get();
        forget(self.id); // C consumes the handle even on error.
        try check(c.wmx3c_close(handle));
    }
    /// Best effort for defer/errdefer. Use close to report failures.
    pub fn deinit(self: *Device) void {
        const saved = code;
        defer code = saved;
        self.close() catch {};
    }
    pub fn record(self: *const Device, channel: u32, axis: u32) Error!Recording {
        try self.logStart(channel, axis);
        return .{ .device = self.*, .id = (try self.entry()).log_id.? };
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
        const state = try self.entry();
        try check(c.wmx3c_stop_communication(state.handle, timeout));
        state.log_id = null;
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

    pub fn waitForIdle(self: *const Device, axis: u32, timeout: u32) Error!WaitOutcome {
        self.wait(axis, timeout) catch |err| switch (err) {
            error.WaitTimeout => return .timed_out,
            else => return err,
        };
        return .idle;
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
        const state = try self.entry();
        try check(c.wmx3c_log_start(state.handle, channel, axis));
        state.log_id = nextId();
    }

    pub fn logStop(self: *const Device) Error!void {
        try check(c.wmx3c_log_stop(try self.get()));
    }

    pub fn logClose(self: *const Device) Error!void {
        const state = try self.entry();
        try check(c.wmx3c_log_close(state.handle));
        state.log_id = null;
    }
};

/// A scoped view of one log. Does not own the axis or its motion.
pub const Recording = struct {
    device: Device,
    id: u64,

    fn active(self: *const Recording) Error!void {
        if ((try self.device.entry()).log_id != self.id) return error.Closed;
    }

    pub fn stop(self: *const Recording) Error!void {
        try self.active();
        try self.device.logStop();
    }

    /// The returned slice borrows buf until the next write. Null means empty now.
    pub fn next(self: *const Recording, buf: []LogSample) Error!?[]const LogSample {
        try self.active();
        const batch = try self.device.logRead(buf);
        if (batch.overflow) return error.LogOverflow;
        return if (batch.samples.len == 0) null else batch.samples;
    }

    pub fn close(self: *const Recording) Error!void {
        try self.active();
        try self.device.logClose();
    }

    /// Discard unread data on early exit without masking the original failure.
    pub fn deinit(self: *const Recording) void {
        const saved = code;
        defer code = saved;
        self.close() catch {};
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
    var dev = Device{ .owner = std.Thread.getCurrentId(), .id = 0 };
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
    var dev = Device{ .owner = std.Thread.getCurrentId() +% 1, .id = 0 };
    try std.testing.expectError(error.WrongThread, dev.close());
}

test "closing one alias invalidates copies even if the pointer is reused" {
    const ptr: *c.wmx3c_device = @ptrFromInt(1);
    const original = Device{ .id = nextId(), .owner = std.Thread.getCurrentId() };
    try live.put(std.heap.c_allocator, original.id, .{ .handle = ptr });
    var alias = original;
    forget(original.id);
    const newer = nextId();
    try live.put(std.heap.c_allocator, newer, .{ .handle = ptr });
    defer forget(newer);
    try std.testing.expectError(error.Closed, alias.get());
    try std.testing.expectError(error.Closed, alias.close());
}

test "stale recording cannot close a subsequent log" {
    const dev = Device{ .id = nextId(), .owner = std.Thread.getCurrentId() };
    const old = Recording{ .device = dev, .id = nextId() };
    try live.put(std.heap.c_allocator, dev.id, .{ .handle = @ptrFromInt(1), .log_id = nextId() });
    defer forget(dev.id);
    try std.testing.expectError(error.Closed, old.stop());
    try std.testing.expectError(error.Closed, old.close());
    code = -3;
    old.deinit();
    try std.testing.expectEqual(@as(i32, -3), lastCode());
}
