module wmx;

public import raw;
import std.string : toStringz, fromStringz;
import core.time : Duration, msecs;

static assert(Profile.sizeof == 24 && Status.sizeof == 24);
static assert(AxisStatus.sizeof == 96 && LogSample.sizeof == 48);

class Failure : Exception {
    immutable int code;
    this(int code) {
        this.code = code;
        char[256] message;
        super(wmx3c_error_message(code, message.ptr, 256) == 0 ?
              message.ptr.fromStringz.idup : "wmx3c failure");
    }
}

void check(int code) {
    if (code != 0) throw new Failure(code);
}

enum Wait { idle, timedOut }

struct Axis {
    void* device;
    uint id;

    AxisStatus status() {
        AxisStatus s;
        check(wmx3c_get_axis_status(device, id, &s));
        return s;
    }

    Wait wait(Duration interval) {
        auto ms = interval.total!"msecs";
        if (ms < 1 || ms >= uint.max || interval != ms.msecs)
            throw new Exception("Expected whole milliseconds in ABI range");
        auto code = wmx3c_wait(device, id, cast(uint)ms);
        if (code == 65616) return Wait.timedOut;
        check(code);
        return Wait.idle;
    }

    void moveRelative(double distance, Profile profile) {
        check(wmx3c_move_relative(device, id, distance, &profile));
    }
}

// The returned slice borrows the caller's buffer until its next use.
LogSample[] readLog(void* device, return scope LogSample[] buffer) {
    if (!buffer.length || buffer.length > uint.max) throw new Exception("Invalid capacity");
    uint n, overflow;
    check(wmx3c_log_read(device, buffer.ptr, cast(uint)buffer.length, &n, &overflow));
    if (overflow || n > buffer.length) throw new Exception("Log overflow");
    return buffer[0 .. n];
}

void* openSimulation(string path) {
    if (wmx3c_abi_version() != 1) throw new Exception("Expected ABI v1");
    void* device;
    check(wmx3c_open(path.toStringz, 0, 10000, &device));
    return device;
}
