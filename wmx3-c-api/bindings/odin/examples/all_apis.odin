package main

import "../wmx"
import "core:fmt"
import "core:os"
import "core:time"

AXIS :: wmx.Axis(1)
CHANNEL :: wmx.Channel(0)
VERIFY :: wmx.Error.Verification

keep :: proc(result: ^wmx.Error, code: wmx.Error) {
    if result^ == .None { result^ = code }
}

io :: proc(d: ^wmx.Device) -> (err: wmx.Error) {
    bit, value, saved: u8
    wmx.read_input_bit(d, 0, 0, &bit) or_return
    wmx.read_input_byte(d, 0, &value) or_return
    if bit != value & 1 { return VERIFY }
    wmx.read_output_byte(d, 0, &saved) or_return
    defer keep(&err, wmx.write_output_byte(d, 0, saved))
    wmx.write_output_byte(d, 0, 0x40) or_return
    wmx.write_output_bit(d, 0, 2, 1) or_return
    for _ in 0..<200 {
        time.sleep(5*time.Millisecond)
        wmx.read_output_byte(d, 0, &value) or_return
        wmx.read_output_bit(d, 0, 2, &bit) or_return
        if value == 0x44 && bit == 1 { return .None }
    }
    return VERIFY
}

Phase :: enum { Servo, Home, Position, Jog, Pause }

observe :: proc(d: ^wmx.Device, phase: Phase, target: f64 = 0) -> (wmx.AxisStatus, wmx.Error) {
    s: wmx.AxisStatus
    for _ in 0..<200 {
        time.sleep(5*time.Millisecond)
        code := wmx.get_axis_status(d, 1, &s)
        if code != .None { return {}, code }
        ready: bool
        switch phase {
        case .Servo: ready = s.servo_on != 0 && s.amp_alarm == 0
        case .Home: ready = s.home_done != 0 && s.home_error == 0 && s.op_state == 0
        case .Position: ready = s.op_state == 0 && abs(s.command_position-target) < 1e-6
        case .Jog: ready = s.command_velocity < 0
        case .Pause: ready = s.motion_paused != 0 && s.command_velocity == 0
        }
        if ready { return s, .None }
    }
    return {}, VERIFY
}

record_move :: proc(d: ^wmx.Device, speed: wmx.Profile) -> (err: wmx.Error) {
    storage: [512]wmx.LogSample
    count, previous: i64
    start := time.tick_now()
    wmx.record(d, CHANNEL, AXIS) or_return
    defer keep(&err, wmx.log_close(d))
    stopped := false
    defer if !stopped { keep(&err, wmx.log_stop(d)) }
    wmx.relative(d, AXIS, 200, speed) or_return
    for !stopped {
        outcome := wmx.wait_for(d, AXIS, 20) or_return
        if outcome == .Idle {
            wmx.log_stop(d) or_return
            stopped = true
        }
        for {
            if time.tick_since(start) > 10*time.Second { return VERIFY }
            batch := wmx.read_batch(d, storage[:]) or_return
            if len(batch) == 0 { break }
            for s in batch {
                if count > 0 && s.cycle != previous+1 { return VERIFY }
                previous = s.cycle
                count += 1
            }
        }
    }
    if count == 0 { return VERIFY }
    fmt.println(count, "consecutive samples")
    return .None
}

run :: proc(sdk: cstring) -> (err: wmx.Error) {
    if wmx.abi_version() != 1 { return VERIFY }
    message: [256]u8
    wmx.error_message(65616, &message[0], 256) or_return
    d: ^wmx.Device
    wmx.open(sdk, 0, 10000, &d) or_return
    defer keep(&err, wmx.close(d))
    state: wmx.Status
    wmx.get_status(d, &state, nil, 0, nil) or_return
    if state.engine_state == 2 { return VERIFY }
    defer keep(&err, wmx.stop_communication(d, 10000))
    wmx.start_communication(d, 10000) or_return
    ids := [2]u32{1, 0}
    axes: [2]wmx.AxisStatus
    wmx.get_status(d, &state, &ids[0], 2, &axes[0]) or_return
    if state.engine_state != 2 || state.emergency_stop != 0 ||
       axes[0].servo_on != 0 || axes[0].op_state != 0 { return VERIFY }
    io(d) or_return
    wmx.clear_axis_alarm(d, 1) or_return
    wmx.clear_amp_alarm(d, 1) or_return
    defer keep(&err, wmx.set_servo(d, 1, 0, 5000))
    defer if err != .None {
        wmx.stop(d, 1)
        wmx.wait(d, 1, 5000)
    }
    wmx.set_servo(d, 1, 1, 5000) or_return
    _ = observe(d, .Servo) or_return
    wmx.home(d, 1) or_return
    wmx.wait(d, 1, 10000) or_return
    home := observe(d, .Home) or_return
    speed := wmx.Profile{1000, 10000, 10000}
    record_move(d, speed) or_return
    _ = observe(d, .Position, home.command_position+200) or_return
    jog := wmx.Profile{-200, 10000, 10000}
    wmx.jog(d, 1, &jog) or_return
    _ = observe(d, .Jog) or_return
    wmx.stop(d, 1) or_return
    wmx.wait(d, 1, 10000) or_return
    wmx.move_absolute(d, 1, home.command_position, &speed) or_return
    time.sleep(5*time.Millisecond)
    wmx.pause(d, 1) or_return
    _ = observe(d, .Pause) or_return
    wmx.resume(d, 1) or_return
    wmx.wait(d, 1, 10000) or_return
    _ = observe(d, .Position, home.command_position) or_return
    return .None
}

main :: proc() {
    if len(os.args) != 2 { os.exit(2) }
    code := run(cstring(raw_data(os.args[1])))
    if code != .None { fmt.eprintln("Failure", i32(code)); os.exit(1) }
    fmt.println("PASS")
}
