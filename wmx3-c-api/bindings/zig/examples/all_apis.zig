// Run only on an idle, dedicated Simulation engine.
const std = @import("std");
const w = @import("wmx3c");
const axis = 1;
const ms = std.time.ns_per_ms;
const profile = w.Profile{ .velocity = 1000, .acceleration = 10000, .deceleration = 10000 };

const Goal = union(enum) { servo, home, jog, paused, position: f64 };
fn until(d: *w.Device, goal: Goal) !w.AxisStatus {
    for (0..200) |_| {
        std.Thread.sleep(5 * ms);
        const s = try d.getAxisStatus(axis);
        const idle = s.op_state == w.c.WMX3C_AXIS_IDLE;
        if (switch (goal) {
            .servo => s.servo_on != 0 and s.amp_alarm == 0,
            .home => idle and s.home_done != 0 and s.home_error == 0,
            .jog => s.command_velocity < 0,
            .paused => s.motion_paused != 0 and s.command_velocity == 0,
            .position => |p| idle and @abs(s.command_position - p) < 1e-6,
        }) return s;
    }
    return error.StatusTimeout;
}
fn digitalIo(d: *w.Device) !void {
    if (try d.readInputBit(0, 0) != ((try d.readInputByte(0)) & 1 != 0)) return error.InputMismatch;
    const saved = try d.readOutputByte(0);
    errdefer d.writeOutputByte(0, saved) catch {};
    try d.writeOutputByte(0, 0x40);
    try d.writeOutputBit(0, 2, true);
    for (0..200) |_| {
        std.Thread.sleep(5 * ms);
        if (try d.readOutputByte(0) == 0x44 and try d.readOutputBit(0, 2)) break;
    } else return error.OutputMismatch;
    try d.writeOutputByte(0, saved);
    for (0..200) |_| {
        std.Thread.sleep(5 * ms);
        if (try d.readOutputByte(0) == saved) return;
    }
    return error.RestoreFailed;
}
fn recordMove(d: *w.Device, start: f64) !void {
    var buf: [100]w.LogSample = undefined;
    var previous: ?i64 = null;
    var total: usize = 0;
    var timer = try std.time.Timer.start();
    try d.logStart(0, axis);
    var stopped = false;
    errdefer {
        if (!stopped) d.logStop() catch {};
        d.logClose() catch {};
    }
    try d.moveRelative(axis, 200, profile);
    while (!stopped) {
        // A short wait timeout leaves motion active. Drain before waiting again.
        if (d.wait(axis, 20)) {
            try d.logStop();
            stopped = true;
        } else |err| if (err != error.WaitTimeout) return err;
        while (true) {
            if (timer.read() > 5 * std.time.ns_per_s) return error.LogTimeout;
            const batch = try d.logRead(&buf);
            if (batch.overflow) return error.LogOverflow;
            if (batch.samples.len == 0) break;
            for (batch.samples) |sample| {
                if (previous) |p| {
                    if (sample.cycle != p + 1) return error.MissingCycle;
                }
                previous = sample.cycle;
                total += 1;
            }
        }
    }
    if (total == 0) return error.EmptyLog;
    _ = try until(d, .{ .position = start + 200 });
    std.debug.print("{d} consecutive samples\n", .{total});
    try d.logClose();
}
fn motion(d: *w.Device) !void {
    errdefer {
        d.stop(axis) catch {};
        d.wait(axis, 5000) catch {};
        d.setServo(axis, false, 5000) catch {};
    }
    try d.clearAxisAlarm(axis);
    try d.clearAmpAlarm(axis);
    try d.setServo(axis, true, 5000);
    _ = try until(d, .servo);
    try d.home(axis);
    try d.wait(axis, 5000);
    const start = (try until(d, .home)).command_position;
    try recordMove(d, start);
    var reverse = profile;
    reverse.velocity = -200;
    try d.jog(axis, reverse);
    _ = try until(d, .jog);
    try d.stop(axis);
    try d.wait(axis, 5000);
    try d.moveAbsolute(axis, start, profile);
    std.Thread.sleep(5 * ms);
    try d.pause(axis);
    _ = try until(d, .paused);
    try d.resumeMotion(axis);
    try d.wait(axis, 5000);
    _ = try until(d, .{ .position = start });
    try d.setServo(axis, false, 5000);
}
fn run(dir: [:0]const u8) !void {
    var buf: [w.c.WMX3C_ERROR_CAPACITY]u8 = undefined;
    std.debug.print("ABI {d}, timeout: {s}\n", .{ w.abiVersion(), try w.errorMessage(w.c.WMX3C_WAIT_TIMEOUT, &buf) });
    var d = try w.Device.open(dir, .{});
    errdefer d.close() catch {};
    if ((try d.getStatus(&.{}, &.{})).engine_state == w.c.WMX3C_ENGINE_COMMUNICATING) return error.AlreadyCommunicating;
    {
        errdefer d.stopCommunication(5000) catch {};
        try d.startCommunication(5000);
        var axes: [2]w.AxisStatus = undefined;
        const s = try d.getStatus(&.{ axis, 0 }, &axes);
        if (s.engine_state != w.c.WMX3C_ENGINE_COMMUNICATING or s.emergency_stop != 0 or axes[0].servo_on != 0 or axes[0].op_state != w.c.WMX3C_AXIS_IDLE) return error.UnexpectedState;
        try digitalIo(&d);
        try motion(&d);
        try d.stopCommunication(5000);
    }
    try d.close();
}
pub fn main() !void {
    const args = try std.process.argsAlloc(std.heap.page_allocator);
    defer std.process.argsFree(std.heap.page_allocator, args);
    if (args.len != 2) return error.ExpectedSdkDirectory;
    run(args[1]) catch |err| {
        if (err == error.Native or err == error.WaitTimeout) std.debug.print("WMX3 error {d}\n", .{w.lastCode()});
        return err;
    };
    std.debug.print("PASS\n", .{});
}
