const std = @import("std");
pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const lib = b.option([]const u8, "lib-dir", "WMX3 C ABI library directory") orelse
        std.process.getEnvVarOwned(b.allocator, "WMX3C_LIB_DIR") catch
        if (target.result.os.tag == .windows) "../../build/Release" else "../../build";
    const mod = b.addModule("wmx3c", .{ .root_source_file = b.path("wmx3c.zig"), .target = target, .optimize = optimize, .link_libc = true });
    mod.addIncludePath(b.path("../../include"));
    const path: std.Build.LazyPath = if (std.fs.path.isAbsolute(lib)) .{ .cwd_relative = lib } else b.path(lib);
    mod.addLibraryPath(path);
    if (target.result.os.tag != .windows) mod.addRPath(path);
    mod.linkSystemLibrary("wmx3c", .{ .use_pkg_config = .no });
    const test_step = b.step("test", "Build examples and check ABI without starting WMX3");
    inline for (.{ "status", "all_apis" }) |name| {
        const root = b.createModule(.{ .root_source_file = b.path("examples/" ++ name ++ ".zig"), .target = target, .optimize = optimize });
        root.addImport("wmx3c", mod);
        const exe = b.addExecutable(.{ .name = name, .root_module = root });
        b.installArtifact(exe);
        test_step.dependOn(&exe.step);
    }
    const tests = b.addTest(.{ .root_module = mod });
    test_step.dependOn(&b.addRunArtifact(tests).step);
}
