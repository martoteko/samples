package wmx3;

import java.lang.foreign.*;
import java.time.Duration;
import java.util.*;
import static java.lang.foreign.ValueLayout.*;
import static java.lang.foreign.MemorySegment.NULL;

/** One dedicated Simulation session, owned by the thread that opened it. */
public final class Device implements AutoCloseable {
    public record Profile(double velocity, double acceleration, double deceleration) {
        public Profile {
            if (!Double.isFinite(velocity) || velocity == 0 ||
                !Double.isFinite(acceleration) || acceleration <= 0 ||
                !Double.isFinite(deceleration) || deceleration <= 0)
                throw new IllegalArgumentException("Invalid motion profile");
        }
    }
    public record AxisStatus(double commandPosition, double actualPosition,
                             double commandVelocity, double actualVelocity,
                             int operation, boolean servoOn, boolean ampAlarm,
                             int homeError, boolean homeDone, boolean paused) {}
    public record Status(long cycle, double cycleMs, int engineState,
                         boolean emergencyStop, List<AxisStatus> axes) {}
    public record Sample(long cycle, double commandPosition, double actualPosition,
                         double commandVelocity, double actualVelocity, int operation, int detail) {}

    public sealed interface WaitResult permits Idle, TimedOut {}
    public record Idle() implements WaitResult {}
    public record TimedOut(Duration interval) implements WaitResult {}

    public static final class Failure extends RuntimeException {
        private final int code;
        private Failure(int code) {
            super("wmx3c " + code + " " + message(code));
            this.code = code;
        }
        public int code() { return code; }
    }

    public static int abiVersion() { return Native.abiVersion(); }
    public static String message(int code) {
        try (var a = Arena.ofConfined()) {
            var text = a.allocate(256);
            return Native.errorMessage(code, text, 256) == 0 ? text.getString(0) : "Unknown error";
        }
    }
    private static void check(int code) {
        if (code != 0) throw new Failure(code);
    }
    static int millis(Duration interval) {
        if (interval.compareTo(Duration.ofMillis(1)) < 0 ||
            interval.compareTo(Duration.ofMillis(0xffff_fffeL)) > 0 ||
            interval.getNano() % 1_000_000 != 0)
            throw new IllegalArgumentException("Expected 1..4294967294 whole milliseconds");
        return (int) interval.toMillis();
    }
    static WaitResult result(int code, Duration interval) {
        if (code == 65616) return new TimedOut(interval);
        check(code);
        return new Idle();
    }

    private final Thread owner = Thread.currentThread();
    private final MemorySegment pointer;
    private boolean started, closed;
    private Servo active;

    private Device(MemorySegment pointer) { this.pointer = pointer; }
    private void verifyThread() {
        if (owner != Thread.currentThread()) throw new IllegalStateException("Wrong thread");
    }
    private MemorySegment handle() {
        verifyThread();
        if (closed) throw new IllegalStateException("Device closed");
        return pointer;
    }

    public static Device openSimulation(String sdkDirectory) {
        if (abiVersion() != 1) throw new IllegalStateException("Expected ABI v1");
        if (sdkDirectory.indexOf(0) >= 0) throw new IllegalArgumentException("Embedded NUL");
        try (var a = Arena.ofConfined()) {
            var out = a.allocate(ADDRESS);
            check(Native.open(a.allocateFrom(sdkDirectory), 0, 10000, out));
            var device = new Device(out.get(ADDRESS, 0));
            try {
                if (device.status().engineState() == 2)
                    throw new IllegalStateException("Simulation already communicating");
                device.started = true; // A timed out start may still take effect.
                check(Native.startCommunication(device.handle(), 10000));
                var state = device.status();
                if (state.engineState() != 2 || state.emergencyStop())
                    throw new IllegalStateException("Simulation not ready");
                return device;
            } catch (RuntimeException | Error failure) {
                try (device) { throw failure; }
            }
        }
    }

    @Override public void close() {
        verifyThread();
        if (closed) return;
        try (var release = (Cleanup) () -> check(Native.close(pointer));
             var communication = (Cleanup) () -> {
                 if (started) check(Native.stopCommunication(pointer, 10000));
             };
             var servo = active) {
            // Close in reverse order, retaining suppressed failures.
        } finally { closed = true; }
    }

    @FunctionalInterface
    private interface Cleanup extends AutoCloseable { @Override void close(); }

    // ABI v1 axis_status has four doubles followed by sixteen 32-bit fields.
    private static final int AXIS_BYTES = 96;
    private static AxisStatus decode(MemorySegment s) {
        return new AxisStatus(s.get(JAVA_DOUBLE, 0), s.get(JAVA_DOUBLE, 8),
                s.get(JAVA_DOUBLE, 16), s.get(JAVA_DOUBLE, 24), s.get(JAVA_INT, 32),
                s.get(JAVA_INT, 44) != 0, s.get(JAVA_INT, 52) != 0,
                s.get(JAVA_INT, 68), s.get(JAVA_INT, 72) != 0, s.get(JAVA_INT, 92) != 0);
    }

    public Status status(int... axes) {
        try (var a = Arena.ofConfined()) {
            var s = a.allocate(24, 8);
            var ids = axes.length == 0 ? NULL : a.allocateFrom(JAVA_INT, axes);
            var states = axes.length == 0 ? NULL : a.allocate((long) AXIS_BYTES * axes.length, 8);
            check(Native.getStatus(handle(), s, ids, axes.length, states));
            var snapshots = new ArrayList<AxisStatus>();
            for (int i = 0; i < axes.length; ++i)
                snapshots.add(decode(states.asSlice((long) i * AXIS_BYTES, AXIS_BYTES)));
            return new Status(s.get(JAVA_LONG, 0), s.get(JAVA_DOUBLE, 8),
                    s.get(JAVA_INT, 16), s.get(JAVA_INT, 20) != 0, List.copyOf(snapshots));
        }
    }
    public AxisStatus axisStatus(int id) {
        try (var a = Arena.ofConfined()) {
            var s = a.allocate(AXIS_BYTES, 8);
            check(Native.getAxisStatus(handle(), id, s));
            return decode(s);
        }
    }
    public void clearAxisAlarm(int id) { check(Native.clearAxisAlarm(handle(), id)); }
    public void clearAmpAlarm(int id) { check(Native.clearAmpAlarm(handle(), id)); }

    public Servo servoOn(int id) {
        var s = axisStatus(id);
        if (active != null || s.servoOn() || s.operation() != 0)
            throw new IllegalStateException("Expected one idle axis with servo off");
        var servo = new Servo(id);
        active = servo;
        try {
            check(Native.setServo(handle(), id, 1, 5000));
            return servo;
        } catch (RuntimeException | Error failure) {
            try (servo) { throw failure; }
        }
    }

    public final class Servo implements AutoCloseable {
        private final int id;
        private Recording current;
        private boolean pending;
        private Servo(int id) { this.id = id; }
        private MemorySegment ptr() {
            var p = handle();
            if (active != this) throw new IllegalStateException("Servo closed");
            return p;
        }
        public AxisStatus status() { ptr(); return axisStatus(id); }
        public void home() { check(Native.home(ptr(), id)); pending = true; }
        public void pause() { check(Native.pause(ptr(), id)); }
        public void resume() { check(Native.resume(ptr(), id)); }
        public void stop() { check(Native.stop(ptr(), id)); }
        public WaitResult await(Duration interval) {
            var outcome = result(Native.wait(ptr(), id, millis(interval)), interval);
            if (outcome instanceof Idle) pending = false;
            return outcome;
        }
        public void awaitIdle(Duration timeout) {
            if (await(timeout) instanceof TimedOut)
                throw new IllegalStateException("Axis still busy after " + timeout);
        }

        public void moveRelative(double distance, Profile p) { move(distance, p, false); }
        public void moveAbsolute(double target, Profile p) { move(target, p, true); }
        private void move(double value, Profile p, boolean absolute) {
            if (!Double.isFinite(value) || p.velocity() < 0)
                throw new IllegalArgumentException("Invalid position or velocity");
            try (var a = Arena.ofConfined()) {
                var profile = a.allocateFrom(JAVA_DOUBLE, p.velocity(), p.acceleration(), p.deceleration());
                check(absolute ? Native.moveAbsolute(ptr(), id, value, profile)
                               : Native.moveRelative(ptr(), id, value, profile));
                pending = true;
            }
        }
        public void jog(Profile p) {
            try (var a = Arena.ofConfined()) {
                var profile = a.allocateFrom(JAVA_DOUBLE, p.velocity(), p.acceleration(), p.deceleration());
                check(Native.jog(ptr(), id, profile));
                pending = true;
            }
        }
        public Recording record(int channel) {
            if (current != null) throw new IllegalStateException("Recording already open");
            var log = new Recording();
            check(Native.logStart(ptr(), channel, id));
            current = log;
            return log;
        }

        @Override public void close() {
            verifyThread();
            if (active != this) return;
            try (var off = (Cleanup) () -> check(Native.setServo(ptr(), id, 0, 5000));
                 var halt = (Cleanup) () -> {
                     if (pending) {
                         stop();
                         awaitIdle(Duration.ofSeconds(5));
                     }
                 };
                 var log = current) {
                // Log first, then stop any outstanding motion and disable the servo.
            } finally { active = null; }
        }

        public final class Recording implements AutoCloseable {
            private boolean stopped;
            private Recording() {}
            private MemorySegment logHandle() {
                if (current != this) throw new IllegalStateException("Recording closed");
                return ptr();
            }
            public void stop() {
                var p = logHandle();
                if (!stopped) check(Native.logStop(p));
                stopped = true;
            }
            public List<Sample> read() {
                try (var a = Arena.ofConfined()) {
                    var data = a.allocate(512 * 48, 8);
                    var count = a.allocate(JAVA_INT);
                    var overflow = a.allocate(JAVA_INT);
                    check(Native.logRead(logHandle(), data, 512, count, overflow));
                    if (overflow.get(JAVA_INT, 0) != 0) throw new IllegalStateException("Log overflow");
                    var batch = new ArrayList<Sample>();
                    for (int i = 0; i < count.get(JAVA_INT, 0); i++) {
                        var s = data.asSlice(i * 48L, 48);
                        batch.add(new Sample(s.get(JAVA_LONG, 0), s.get(JAVA_DOUBLE, 8),
                                s.get(JAVA_DOUBLE, 16), s.get(JAVA_DOUBLE, 24),
                                s.get(JAVA_DOUBLE, 32), s.get(JAVA_INT, 40), s.get(JAVA_INT, 44)));
                    }
                    return List.copyOf(batch);
                }
            }
            @Override public void close() {
                verifyThread();
                if (current != this) return;
                try (var release = (Cleanup) () -> check(Native.logClose(ptr()))) {
                    stop();
                } finally { current = null; }
            }
        }
    }

    private int read(int address, int bit, boolean input, boolean single) {
        try (var a = Arena.ofConfined()) {
            var out = a.allocate(JAVA_BYTE);
            if (single) check(input ? Native.readInputBit(handle(), address, bit, out)
                                    : Native.readOutputBit(handle(), address, bit, out));
            else check(input ? Native.readInputByte(handle(), address, out)
                             : Native.readOutputByte(handle(), address, out));
            return Byte.toUnsignedInt(out.get(JAVA_BYTE, 0));
        }
    }
    public int inputByte(int address) { return read(address, 0, true, false); }
    public int outputByte(int address) { return read(address, 0, false, false); }
    public boolean inputBit(int address, int bit) { return read(address, bit, true, true) != 0; }
    public boolean outputBit(int address, int bit) { return read(address, bit, false, true) != 0; }
    public void writeByte(int address, int value) {
        if (value < 0 || value > 255) throw new IllegalArgumentException("Expected byte");
        check(Native.writeOutputByte(handle(), address, (byte) value));
    }
    public void writeBit(int address, int bit, boolean value) {
        check(Native.writeOutputBit(handle(), address, bit, (byte) (value ? 1 : 0)));
    }
}
