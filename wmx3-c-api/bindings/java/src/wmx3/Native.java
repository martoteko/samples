package wmx3;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import static java.lang.foreign.ValueLayout.*;

// ABI v1, wmx3c.h. No native addresses escape the package.
final class Native {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final SymbolLookup LIB = SymbolLookup.libraryLookup(
            System.mapLibraryName("wmx3c"), Arena.global());

    private static MethodHandle bind(String name, MemoryLayout... args) {
        return LINKER.downcallHandle(LIB.findOrThrow("wmx3c_" + name),
                FunctionDescriptor.of(JAVA_INT, args));
    }

    private static final MethodHandle ABI_VERSION = bind("abi_version");
    static int abiVersion() {
        try { return (int) ABI_VERSION.invokeExact(); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle ERROR_MESSAGE = bind("error_message", JAVA_INT, ADDRESS, JAVA_INT);
    static int errorMessage(int code, MemorySegment buffer, int capacity) {
        try { return (int) ERROR_MESSAGE.invokeExact(code, buffer, capacity); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle OPEN = bind("open", ADDRESS, JAVA_INT, JAVA_INT, ADDRESS);
    static int open(MemorySegment sdk_dir, int flags, int timeout_ms, MemorySegment out) {
        try { return (int) OPEN.invokeExact(sdk_dir, flags, timeout_ms, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle CLOSE = bind("close", ADDRESS);
    static int close(MemorySegment device) {
        try { return (int) CLOSE.invokeExact(device); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle START_COMMUNICATION = bind("start_communication", ADDRESS, JAVA_INT);
    static int startCommunication(MemorySegment device, int timeout_ms) {
        try { return (int) START_COMMUNICATION.invokeExact(device, timeout_ms); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle STOP_COMMUNICATION = bind("stop_communication", ADDRESS, JAVA_INT);
    static int stopCommunication(MemorySegment device, int timeout_ms) {
        try { return (int) STOP_COMMUNICATION.invokeExact(device, timeout_ms); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle GET_STATUS = bind("get_status", ADDRESS, ADDRESS, ADDRESS, JAVA_INT, ADDRESS);
    static int getStatus(MemorySegment device, MemorySegment out_status, MemorySegment axes, int count, MemorySegment out_axes) {
        try { return (int) GET_STATUS.invokeExact(device, out_status, axes, count, out_axes); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle GET_AXIS_STATUS = bind("get_axis_status", ADDRESS, JAVA_INT, ADDRESS);
    static int getAxisStatus(MemorySegment device, int axis, MemorySegment out) {
        try { return (int) GET_AXIS_STATUS.invokeExact(device, axis, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle SET_SERVO = bind("set_servo", ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT);
    static int setServo(MemorySegment device, int axis, int on, int timeout_ms) {
        try { return (int) SET_SERVO.invokeExact(device, axis, on, timeout_ms); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle CLEAR_AXIS_ALARM = bind("clear_axis_alarm", ADDRESS, JAVA_INT);
    static int clearAxisAlarm(MemorySegment device, int axis) {
        try { return (int) CLEAR_AXIS_ALARM.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle CLEAR_AMP_ALARM = bind("clear_amp_alarm", ADDRESS, JAVA_INT);
    static int clearAmpAlarm(MemorySegment device, int axis) {
        try { return (int) CLEAR_AMP_ALARM.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle HOME = bind("home", ADDRESS, JAVA_INT);
    static int home(MemorySegment device, int axis) {
        try { return (int) HOME.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle MOVE_ABSOLUTE = bind("move_absolute", ADDRESS, JAVA_INT, JAVA_DOUBLE, ADDRESS);
    static int moveAbsolute(MemorySegment device, int axis, double target, MemorySegment profile) {
        try { return (int) MOVE_ABSOLUTE.invokeExact(device, axis, target, profile); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle MOVE_RELATIVE = bind("move_relative", ADDRESS, JAVA_INT, JAVA_DOUBLE, ADDRESS);
    static int moveRelative(MemorySegment device, int axis, double distance, MemorySegment profile) {
        try { return (int) MOVE_RELATIVE.invokeExact(device, axis, distance, profile); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle JOG = bind("jog", ADDRESS, JAVA_INT, ADDRESS);
    static int jog(MemorySegment device, int axis, MemorySegment profile) {
        try { return (int) JOG.invokeExact(device, axis, profile); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle PAUSE = bind("pause", ADDRESS, JAVA_INT);
    static int pause(MemorySegment device, int axis) {
        try { return (int) PAUSE.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle RESUME = bind("resume", ADDRESS, JAVA_INT);
    static int resume(MemorySegment device, int axis) {
        try { return (int) RESUME.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle STOP = bind("stop", ADDRESS, JAVA_INT);
    static int stop(MemorySegment device, int axis) {
        try { return (int) STOP.invokeExact(device, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle WAIT = bind("wait", ADDRESS, JAVA_INT, JAVA_INT);
    static int wait(MemorySegment device, int axis, int timeout_ms) {
        try { return (int) WAIT.invokeExact(device, axis, timeout_ms); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle READ_INPUT_BIT = bind("read_input_bit", ADDRESS, JAVA_INT, JAVA_INT, ADDRESS);
    static int readInputBit(MemorySegment device, int address, int bit, MemorySegment out) {
        try { return (int) READ_INPUT_BIT.invokeExact(device, address, bit, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle READ_OUTPUT_BIT = bind("read_output_bit", ADDRESS, JAVA_INT, JAVA_INT, ADDRESS);
    static int readOutputBit(MemorySegment device, int address, int bit, MemorySegment out) {
        try { return (int) READ_OUTPUT_BIT.invokeExact(device, address, bit, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle WRITE_OUTPUT_BIT = bind("write_output_bit", ADDRESS, JAVA_INT, JAVA_INT, JAVA_BYTE);
    static int writeOutputBit(MemorySegment device, int address, int bit, byte value) {
        try { return (int) WRITE_OUTPUT_BIT.invokeExact(device, address, bit, value); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle READ_INPUT_BYTE = bind("read_input_byte", ADDRESS, JAVA_INT, ADDRESS);
    static int readInputByte(MemorySegment device, int address, MemorySegment out) {
        try { return (int) READ_INPUT_BYTE.invokeExact(device, address, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle READ_OUTPUT_BYTE = bind("read_output_byte", ADDRESS, JAVA_INT, ADDRESS);
    static int readOutputByte(MemorySegment device, int address, MemorySegment out) {
        try { return (int) READ_OUTPUT_BYTE.invokeExact(device, address, out); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle WRITE_OUTPUT_BYTE = bind("write_output_byte", ADDRESS, JAVA_INT, JAVA_BYTE);
    static int writeOutputByte(MemorySegment device, int address, byte value) {
        try { return (int) WRITE_OUTPUT_BYTE.invokeExact(device, address, value); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle LOG_START = bind("log_start", ADDRESS, JAVA_INT, JAVA_INT);
    static int logStart(MemorySegment device, int channel, int axis) {
        try { return (int) LOG_START.invokeExact(device, channel, axis); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle LOG_READ = bind("log_read", ADDRESS, ADDRESS, JAVA_INT, ADDRESS, ADDRESS);
    static int logRead(MemorySegment device, MemorySegment samples, int capacity, MemorySegment count, MemorySegment overflow) {
        try { return (int) LOG_READ.invokeExact(device, samples, capacity, count, overflow); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle LOG_STOP = bind("log_stop", ADDRESS);
    static int logStop(MemorySegment device) {
        try { return (int) LOG_STOP.invokeExact(device); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

    private static final MethodHandle LOG_CLOSE = bind("log_close", ADDRESS);
    static int logClose(MemorySegment device) {
        try { return (int) LOG_CLOSE.invokeExact(device); }
        catch (Throwable t) { throw new AssertionError(t); }
    }

}
