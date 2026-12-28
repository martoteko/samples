package wmx

#assert(size_of(Profile) == 24 && size_of(Status) == 24)
#assert(size_of(AxisStatus) == 96 && size_of(LogSample) == 48)

Axis :: distinct u32
Channel :: distinct u32
Wait :: enum { Idle, Timed_Out }

wait_for :: proc(d: ^Device, axis: Axis, ms: u32) -> (Wait, Error) {
    code := wait(d, u32(axis), ms)
    if code == .Timeout { return .Timed_Out, .None }
    return .Idle, code
}

record :: proc(d: ^Device, channel: Channel, axis: Axis) -> Error {
    return log_start(d, u32(channel), u32(axis))
}

relative :: proc(d: ^Device, axis: Axis, distance: f64, profile: Profile) -> Error {
    p := profile
    return move_relative(d, u32(axis), distance, &p)
}

// The result aliases storage. Consume it before reusing the same buffer.
read_batch :: proc(d: ^Device, storage: []LogSample) -> ([]LogSample, Error) {
    if len(storage) == 0 || len(storage) > 0xffff_ffff { return nil, .Argument }
    n, overflow: u32
    code := log_read(d, &storage[0], u32(len(storage)), &n, &overflow)
    if code != .None { return nil, code }
    if overflow != 0 || int(n) > len(storage) { return nil, .Buffer }
    return storage[:n], .None
}
