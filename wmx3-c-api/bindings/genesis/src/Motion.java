package motion;

import Commands.ICommand;
import Commands.Variable;
import Driver.Interpreter;
import UI.UIManager;
import Utilities.NumberExpressionSolver;
import java.nio.file.*;
import java.time.Duration;
import java.util.*;
import java.util.function.BooleanSupplier;
import wmx3.Device;
import wmx3.Device.Profile;

/** A single headless Genesis program per JVM, with one scoped Simulation session. */
public final class Motion implements ICommand {
    private static Session session;

    public static void main(String[] args) throws Exception {
        if (args.length != 2) throw new IllegalArgumentException("SDK_DIR or --offline, program");
        UIManager.consoleInstance = new UI.Console() {
            public void print(String text) { System.out.print(text); }
            public void println(String text) { System.out.println(text); }
            public void println() { System.out.println(); }
            public void printLogMessage(String text) {}
            public void printErrorMessage(String text) { throw new IllegalArgumentException(text); }
            public void printErrorMessage(String text, int line) { throw new IllegalArgumentException(line + ": " + text); }
        };
        var code = UIManager.codeEditorInstance.getTheCode(Files.readString(Path.of(args[1])));
        try (var scope = new Session(args[0])) {
            session = scope;
            Interpreter.sendCodeToInterpret(code);
        } finally { session = null; }
        System.out.println("PASS");
    }

    @Override public void sendParameters(String input, int line, boolean preRun) {
        if (preRun) throw new IllegalStateException("Unexpected pre-run");
        String[] parts = input.strip().split("\\s+", 2);
        String[] fields = parts.length == 1 ? new String[0] : parts[1].split(",", -1);
        try {
            session.execute(parts[0], fields, line);
        } catch (RuntimeException e) {
            throw new IllegalArgumentException("Genesis line " + line + " (" + input + ")", e);
        }
    }

    private static void check(boolean ok, String message) {
        if (!ok) throw new IllegalStateException(message);
    }

    private static double number(String field, int line) {
        String expr = field.replaceAll("\\s", "");
        check(!expr.isEmpty(), "Missing number");
        var value = new NumberExpressionSolver(expr, line).getResult();
        if (value instanceof Number n && Double.isFinite(n.doubleValue())) return n.doubleValue();
        throw new IllegalArgumentException("Expected finite number");
    }

    private static int index(double n) {
        if (n < 0 || n > Integer.MAX_VALUE || n != Math.rint(n))
            throw new IllegalArgumentException("Expected nonnegative integer");
        return (int)n;
    }

    private static void until(BooleanSupplier ready) {
        for (int i = 0; i < 200; ++i) {
            try { Thread.sleep(5); }
            catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new IllegalStateException(e);
            }
            if (ready.getAsBoolean()) return;
        }
        throw new IllegalStateException("Status timeout");
    }

    private static final class Session implements AutoCloseable {
        private final String sdk;
        private Device device;
        private Device.Servo axis;
        private Device.Servo.Recording log;
        private Profile profile;
        private Integer saved;
        private long previous, count, start;
        private double origin;

        Session(String sdk) { this.sdk = sdk; }

        void execute(String op, String[] fields, int line) {
            // Each query writes its result into the last argument, a Genesis variable.
            int outputs = switch (op) {
                case "𐤇𐤊𐤄", "𐤒𐤋𐤈", "𐤐𐤋𐤈", "𐤎𐤐𐤓", "𐤉𐤏𐤃" -> 1;
                default -> 0;
            };
            int arity = switch (op) {
                case "𐤔𐤅𐤄", "𐤍𐤕𐤍" -> 2;
                case "𐤇𐤊𐤄", "𐤒𐤋𐤈", "𐤐𐤋𐤈" -> 1;
                case "𐤎𐤁𐤕", "𐤌𐤄𐤓", "𐤓𐤅𐤑" -> 3;
                case "𐤐𐤕𐤇", "𐤂𐤉𐤔", "𐤊𐤕𐤁", "𐤆𐤅𐤆", "𐤌𐤒𐤅𐤌", "𐤃𐤌𐤌", "𐤁𐤃𐤒" -> 1;
                case "𐤎𐤐𐤓", "𐤉𐤏𐤃", "𐤁𐤉𐤕", "𐤒𐤓𐤀", "𐤇𐤕𐤌", "𐤏𐤑𐤓", "𐤐𐤎𐤒", "𐤔𐤅𐤁" -> 0;
                default -> throw new IllegalArgumentException("Unknown motion command");
            };
            check(fields.length == arity + outputs, "Wrong argument count");
            String name = outputs == 1 ? fields[arity].strip() : "";
            if (outputs == 1) check(Variable.globalVariables.containsKey(name), "Declare result first");
            double[] v = Arrays.stream(fields, 0, arity).mapToDouble(s -> number(s, line)).toArray();
            if (op.equals("𐤔𐤅𐤄")) {
                check(v[0] == v[1], "Numbers differ");
                System.out.println("equal " + v[0]);
                return;
            }
            check(!sdk.equals("--offline"), "Offline mode");
            switch (op) {
                case "𐤐𐤕𐤇" -> {
                    check(device == null && Device.abiVersion() == index(v[0]), "Device or ABI");
                    System.out.println(Device.message(65616));
                    device = Device.openSimulation(sdk);
                }
                case "𐤇𐤊𐤄" -> {
                    boolean idle = axis.await(Duration.ofMillis(index(v[0]))) instanceof Device.Idle;
                    Variable.globalVariables.put(name, idle ? 1.0 : 0.0);
                }
                case "𐤉𐤏𐤃" -> Variable.globalVariables.put(name, axis.status().commandPosition());
                case "𐤎𐤐𐤓" -> Variable.globalVariables.put(name, (double) count);
                case "𐤒𐤋𐤈", "𐤐𐤋𐤈" -> {
                    int address = index(v[0]);
                    boolean input = op.equals("𐤒𐤋𐤈");
                    int value = input ? device.inputByte(address) : device.outputByte(address);
                    boolean bit = input ? device.inputBit(address, 0) : device.outputBit(address, 0);
                    check(bit == ((value & 1) != 0), "Bit/byte mismatch");
                    Variable.globalVariables.put(name, (double) value);
                }
                case "𐤍𐤕𐤍" -> {
                    int address = index(v[0]), value = index(v[1]);
                    check(address == 0 && value <= 255, "Only Simulation byte 0 is writable");
                    if (saved == null) saved = device.outputByte(address);
                    device.writeByte(address, value);
                    until(() -> device.outputByte(address) == value);
                }
                case "𐤎𐤁𐤕" -> {
                    int address = index(v[0]), bit = index(v[1]), value = index(v[2]);
                    check(address == 0 && bit < 8 && value <= 1, "Expected byte 0, bit 0..7 and 0/1");
                    if (saved == null) saved = device.outputByte(address);
                    device.writeBit(address, bit, value == 1);
                    until(() -> device.outputBit(address, bit) == (value == 1));
                }
                case "𐤂𐤉𐤔" -> {
                    int id = index(v[0]);
                    var s = device.status(id, 0).axes().getFirst();
                    check(!s.servoOn() && s.operation() == 0, "Axis busy");
                    device.clearAxisAlarm(id);
                    device.clearAmpAlarm(id);
                    axis = device.servoOn(id);
                    until(() -> axis.status().servoOn() && !axis.status().ampAlarm());
                }
                case "𐤁𐤉𐤕" -> {
                    axis.home();
                    axis.awaitIdle(Duration.ofSeconds(10));
                    until(() -> axis.status().homeDone() && axis.status().operation() == 0);
                    check(axis.status().homeError() == 0, "Home failed");
                    origin = axis.status().commandPosition();
                }
                case "𐤌𐤄𐤓" -> profile = new Profile(v[0], v[1], v[2]);
                case "𐤊𐤕𐤁" -> {
                    log = axis.record(index(v[0]));
                    start = System.nanoTime();
                    count = 0;
                }
                case "𐤆𐤅𐤆" -> axis.moveRelative(v[0], profile);
                case "𐤌𐤒𐤅𐤌" -> axis.moveAbsolute(origin + v[0], profile);
                case "𐤃𐤌𐤌" -> axis.awaitIdle(Duration.ofMillis(index(v[0])));
                case "𐤁𐤃𐤒" -> until(() -> {
                    var s = axis.status();
                    return s.operation() == 0 && Math.abs(s.commandPosition() - origin - v[0]) < 1e-6;
                });
                case "𐤒𐤓𐤀" -> drain();
                case "𐤇𐤕𐤌" -> {
                    log.stop();
                    drain();
                    log.close();
                    log = null;
                    check(count > 0, "Empty log");
                    System.out.println(count + " consecutive samples");
                }
                case "𐤓𐤅𐤑" -> {
                    axis.jog(new Profile(v[0], v[1], v[2]));
                    until(() -> axis.status().commandVelocity() * v[0] > 0);
                }
                case "𐤏𐤑𐤓" -> axis.stop();
                case "𐤐𐤎𐤒" -> {
                    axis.pause();
                    until(() -> axis.status().paused() && axis.status().commandVelocity() == 0);
                }
                case "𐤔𐤅𐤁" -> axis.resume();
            }
        }

        private void drain() {
            while (true) {
                check(System.nanoTime() - start < 10_000_000_000L, "Recording timeout");
                var batch = log.read();
                if (batch.isEmpty()) return;
                for (var sample : batch) {
                    check(count == 0 || sample.cycle() == previous + 1, "Cycle gap");
                    previous = sample.cycle();
                    count++;
                }
            }
        }

        @Override public void close() {
            if (device == null) return;
            try (var d = device) {
                try {
                    if (axis != null) axis.close();
                } finally {
                    if (saved != null) d.writeByte(0, saved);
                }
            }
        }
    }
}
