import library "wmx";
import Cpp library "support.hpp";

fn First(code: i32, cleanup: i32) -> i32 {
    if (code != 0) { return code; }
    return cleanup;
}

fn Observe(phase: i32, target: f64) -> i32 {
    var s: Cpp.wmx3c_axis_status;
    var tries: i32 = 0;
    while (tries < 200) {
        Cpp.Sleep();
        let rc: i32 = Cpp.wmx3c_get_axis_status(Cpp.Handle(), 1, &s);
        if (rc != 0) { return rc; }
        if (phase == 1 and s.servo_on == 1 and s.amp_alarm == 0) { return 0; }
        if (phase == 2 and s.op_state == 0 and s.home_done == 1 and s.home_error == 0) { return 0; }
        if (phase == 3 and s.op_state == 0 and s.command_position > (target - (0.000001 as f64))
            and s.command_position < (target + (0.000001 as f64))) { return 0; }
        if (phase == 4 and s.command_velocity < (0.0 as f64)) { return 0; }
        if (phase == 5 and s.motion_paused == 1 and s.command_velocity == (0.0 as f64)) { return 0; }
        tries += 1;
    }
    return -1000;
}

fn TestOutput() -> i32 {
    var rc: i32 = Cpp.wmx3c_write_output_byte(Cpp.Handle(), 0, 64);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_write_output_bit(Cpp.Handle(), 0, 2, 1);
    if (rc != 0) { return rc; }
    var value: u8 = 0;
    var bit: u8 = 0;
    var tries: i32 = 0;
    while (tries < 200) {
        Cpp.Sleep();
        rc = Cpp.wmx3c_read_output_byte(Cpp.Handle(), 0, &value);
        if (rc != 0) { return rc; }
        rc = Cpp.wmx3c_read_output_bit(Cpp.Handle(), 0, 2, &bit);
        if (rc != 0) { return rc; }
        if (value == 68 and bit == 1) { return 0; }
        tries += 1;
    }
    return -1000;
}

fn TestIO() -> i32 {
    var value: u8 = 0;
    var bit: u8 = 0;
    var rc: i32 = Cpp.wmx3c_read_input_byte(Cpp.Handle(), 0, &value);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_read_input_bit(Cpp.Handle(), 0, 0, &bit);
    if (rc != 0) { return rc; }
    if (bit != (value & 1)) { return -1000; }
    rc = Cpp.wmx3c_read_output_byte(Cpp.Handle(), 0, &value);
    if (rc != 0) { return rc; }
    rc = TestOutput();
    return First(rc, Cpp.wmx3c_write_output_byte(Cpp.Handle(), 0, value));
}

fn Drain() -> i32 {
    while (true) {
        let rc: i32 = Cpp.wmx3c_log_read(Cpp.Handle(), Cpp.Samples(), 512,
                                         Cpp.Count(), Cpp.Overflow());
        if (rc != 0) { return rc; }
        if (not Cpp.AcceptBatch()) { return -1000; }
        if (Cpp.Empty()) { return 0; }
    }
    return -1000;
}

fn Move(speed: Cpp.wmx3c_profile*) -> i32 {
    var rc: i32 = Cpp.wmx3c_move_relative(Cpp.Handle(), 1, 200.0, speed);
    while (rc == 0) {
        let result: WaitResult = DecodeWait(Cpp.wmx3c_wait(Cpp.Handle(), 1, 20));
        if (result.error != 0) { return result.error; }
        if (result.idle) { return 0; }
        rc = Drain();
    }
    return rc;
}

fn Record(speed: Cpp.wmx3c_profile*) -> i32 {
    Cpp.StartClock();
    var rc: i32 = Cpp.wmx3c_log_start(Cpp.Handle(), 0, 1);
    if (rc != 0) { return rc; }
    rc = Move(speed);
    rc = First(rc, Cpp.wmx3c_log_stop(Cpp.Handle()));
    if (rc == 0) { rc = Drain(); }
    return First(rc, Cpp.wmx3c_log_close(Cpp.Handle()));
}

fn Motion() -> i32 {
    var rc: i32 = Observe(1, 0.0);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_home(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_wait(Cpp.Handle(), 1, 10000);
    if (rc != 0) { return rc; }
    rc = Observe(2, 0.0);
    if (rc != 0) { return rc; }
    var home: Cpp.wmx3c_axis_status;
    rc = Cpp.wmx3c_get_axis_status(Cpp.Handle(), 1, &home);
    if (rc != 0) { return rc; }
    var speed: Cpp.wmx3c_profile;
    speed.velocity = 1000.0;
    speed.acceleration = 10000.0;
    speed.deceleration = 10000.0;
    rc = Record(&speed);
    if (rc != 0) { return rc; }
    rc = Observe(3, home.command_position + (200.0 as f64));
    if (rc != 0) { return rc; }
    speed.velocity = -200.0;
    rc = Cpp.wmx3c_jog(Cpp.Handle(), 1, &speed);
    if (rc != 0) { return rc; }
    rc = Observe(4, 0.0);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_stop(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_wait(Cpp.Handle(), 1, 10000);
    if (rc != 0) { return rc; }
    speed.velocity = 1000.0;
    rc = Cpp.wmx3c_move_absolute(Cpp.Handle(), 1, home.command_position, &speed);
    if (rc != 0) { return rc; }
    Cpp.Sleep();
    rc = Cpp.wmx3c_pause(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Observe(5, 0.0);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_resume(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_wait(Cpp.Handle(), 1, 10000);
    if (rc != 0) { return rc; }
    return Observe(3, home.command_position);
}

fn Communicating() -> i32 {
    var status: Cpp.wmx3c_status;
    var rc: i32 = Cpp.wmx3c_get_status(Cpp.Handle(), &status, Cpp.Ids(), 2, Cpp.Axes());
    if (rc != 0) { return rc; }
    if (status.engine_state != 2 or status.emergency_stop != 0 or not Cpp.Ready()) { return -1000; }
    rc = TestIO();
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_clear_axis_alarm(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_clear_amp_alarm(Cpp.Handle(), 1);
    if (rc != 0) { return rc; }
    rc = Cpp.wmx3c_set_servo(Cpp.Handle(), 1, 1, 5000);
    if (rc == 0) { rc = Motion(); }
    if (rc != 0) {
        Cpp.wmx3c_stop(Cpp.Handle(), 1);
        Cpp.wmx3c_wait(Cpp.Handle(), 1, 5000);
    }
    return First(rc, Cpp.wmx3c_set_servo(Cpp.Handle(), 1, 0, 5000));
}

fn Session() -> i32 {
    var status: Cpp.wmx3c_status;
    var rc: i32 = Cpp.wmx3c_get_status(Cpp.Handle(), &status, Cpp.Ids(), 2, Cpp.Axes());
    if (rc != 0) { return rc; }
    if (status.engine_state == 2) { return -1000; }
    rc = Cpp.wmx3c_start_communication(Cpp.Handle(), 10000);
    if (rc == 0) { rc = Communicating(); }
    return First(rc, Cpp.wmx3c_stop_communication(Cpp.Handle(), 10000));
}

fn Run() -> i32 {
    if (Cpp.wmx3c_abi_version() != 1) { return 1; }
    var rc: i32 = Cpp.wmx3c_error_message(65616, Cpp.Message(), 256);
    if (rc != 0) { return Cpp.Report(rc); }
    rc = Cpp.wmx3c_open(Cpp.Sdk(), 0, 10000, Cpp.Out());
    if (rc != 0) { return Cpp.Report(rc); }
    rc = Session();
    return Cpp.Report(First(rc, Cpp.wmx3c_close(Cpp.Handle())));
}
