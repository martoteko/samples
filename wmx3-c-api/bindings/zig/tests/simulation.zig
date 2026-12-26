const std = @import("std");
const w = @import("wmx3c");
fn releasedLog(d: w.Device) !w.Recording {
    const log = try d.record(0, 1);
    defer log.deinit();
    return log;
}
pub fn main() !void {
    const args = try std.process.argsAlloc(std.heap.page_allocator);
    if (args.len != 2) return error.ExpectedSdkDirectory;
    defer std.process.argsFree(std.heap.page_allocator, args);
    var d = try w.Device.open(args[1], .{});
    defer d.deinit();
    var alias = d;
    if ((try d.getStatus(&.{}, &.{})).engine_state == w.c.WMX3C_ENGINE_COMMUNICATING) return error.InUse;
    {
        errdefer d.stopCommunication(5000) catch {};
        try d.startCommunication(5000);
        const old = try releasedLog(d);
        const current = try alias.record(0, 1);
        defer current.deinit();
        try std.testing.expectError(error.Closed, old.close());
        try current.stop();
        try current.close();
        try d.stopCommunication(5000);
    }
    try d.close();
    try std.testing.expectError(error.Closed, alias.close());
    try std.testing.expectError(error.Closed, alias.getAxisStatus(0));
    std.debug.print("Zig alias and log PASS\n", .{});
}
