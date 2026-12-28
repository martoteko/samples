import wmx;
import core.thread : Thread;
import core.time : MonoTime, msecs, seconds;
import std.exception : enforce;
import std.stdio : writeln;
import std.algorithm : map, maxElement;
import std.math : abs;
import std.range : empty;

void until(bool delegate() ready) {
    foreach (_; 0 .. 200) {
        Thread.sleep(5.msecs);
        if (ready()) return;
    }
    throw new Exception("Status timeout");
}

void io(void* d) {
    ubyte bit, value, saved;
    check(wmx3c_read_input_bit(d, 0, 0, &bit));
    check(wmx3c_read_input_byte(d, 0, &value));
    enforce(bit == (value & 1));
    check(wmx3c_read_output_byte(d, 0, &saved));
    scope(exit) check(wmx3c_write_output_byte(d, 0, saved));
    check(wmx3c_write_output_byte(d, 0, 0x40));
    check(wmx3c_write_output_bit(d, 0, 2, 1));
    until({
        check(wmx3c_read_output_bit(d, 0, 2, &bit));
        check(wmx3c_read_output_byte(d, 0, &value));
        return value == 0x44 && bit == 1;
    });
}

void recordMove(Axis axis, Profile speed) {
    auto d = axis.device;
    LogSample[512] buffer;
    ulong count;
    long previous;
    double peak = 0;
    auto deadline = MonoTime.currTime + 10.seconds;
    check(wmx3c_log_start(d, 0, axis.id));
    scope(exit) check(wmx3c_log_close(d));
    bool stopped;
    scope(failure) if (!stopped) wmx3c_log_stop(d);
    axis.moveRelative(200, speed);
    while (!stopped) {
        final switch (axis.wait(20.msecs)) {
            case Wait.idle:
                check(wmx3c_log_stop(d));
                stopped = true;
                break;
            case Wait.timedOut: break;
        }
        while (true) {
            enforce(MonoTime.currTime < deadline, "Log timeout");
            auto batch = readLog(d, buffer[]);
            if (batch.empty) break;
            auto top = batch.map!(s => s.command_velocity).maxElement;
            if (top > peak) peak = top;
            foreach (ref s; batch) {
                enforce(count == 0 || s.cycle == previous + 1, "Cycle gap");
                previous = s.cycle;
                count++;
            }
        }
    }
    enforce(count > 0);
    writeln(count, " consecutive samples, peak ", peak);
}

void run(string[] args) {
    enforce(args.length == 2, "SDK directory required");
    char[256] message;
    check(wmx3c_error_message(65616, message.ptr, 256));
    auto d = openSimulation(args[1]);
    scope(exit) check(wmx3c_close(d));
    Status s;
    AxisStatus[2] states;
    uint[2] ids = [1, 0];
    check(wmx3c_get_status(d, &s, null, 0, null));
    enforce(s.engine_state != 2);
    scope(exit) check(wmx3c_stop_communication(d, 10000));
    check(wmx3c_start_communication(d, 10000));
    check(wmx3c_get_status(d, &s, ids.ptr, 2, states.ptr));
    enforce(s.engine_state == 2 && !s.emergency_stop && !states[0].servo_on && !states[0].op_state);
    io(d);
    auto axis = Axis(d, 1);
    auto speed = Profile(1000, 10000, 10000);
    check(wmx3c_clear_axis_alarm(d, 1));
    check(wmx3c_clear_amp_alarm(d, 1));
    scope(exit) check(wmx3c_set_servo(d, 1, 0, 5000));
    scope(failure) {
        wmx3c_stop(d, 1);
        wmx3c_wait(d, 1, 5000);
    }
    check(wmx3c_set_servo(d, 1, 1, 5000));
    until(() => axis.status.servo_on && !axis.status.amp_alarm);
    check(wmx3c_home(d, 1));
    enforce(axis.wait(10.seconds) == Wait.idle);
    until(() => axis.status.home_done && !axis.status.op_state);
    enforce(!axis.status.home_error);
    auto origin = axis.status.command_position;
    recordMove(axis, speed);
    until(() => !axis.status.op_state && abs(axis.status.command_position - origin - 200) < 1e-6);
    auto jog = Profile(-200, 10000, 10000);
    check(wmx3c_jog(d, 1, &jog));
    until(() => axis.status.command_velocity < 0);
    check(wmx3c_stop(d, 1));
    enforce(axis.wait(10.seconds) == Wait.idle);
    check(wmx3c_move_absolute(d, 1, origin, &speed));
    Thread.sleep(5.msecs);
    check(wmx3c_pause(d, 1));
    until(() => axis.status.motion_paused && axis.status.command_velocity == 0);
    check(wmx3c_resume(d, 1));
    enforce(axis.wait(10.seconds) == Wait.idle);
    until(() => !axis.status.op_state && abs(axis.status.command_position - origin) < 1e-6);
}

void main(string[] args) {
    run(args);
    writeln("PASS");
}
