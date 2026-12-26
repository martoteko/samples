const std = @import("std");
const w = @import("wmx3c");
pub fn main() !void {
    const args = try std.process.argsAlloc(std.heap.page_allocator);
    defer std.process.argsFree(std.heap.page_allocator, args);
    if (args.len != 2) return error.ExpectedSdkDirectory;
    var dev = try w.Device.open(args[1], .{});
    errdefer dev.close() catch {};
    const a = try dev.getAxisStatus(0);
    std.debug.print("axis 0 command={d} actual={d}\n", .{ a.command_position, a.actual_position });
    try dev.close();
}
