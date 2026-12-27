import wmx3.Device;
import wmx3.Device.*;
import java.time.Duration;
import java.util.*;
import java.util.function.BooleanSupplier;

public class AllApis {
    static final Duration LIMIT = Duration.ofSeconds(10);
    static final Profile SPEED = new Profile(1000, 10000, 10000);

    static void require(boolean condition, String message) {
        if (!condition) throw new IllegalStateException(message);
    }

    static void until(BooleanSupplier condition) throws InterruptedException {
        for (int i = 0; i < 200; ++i) {
            Thread.sleep(5);
            if (condition.getAsBoolean()) return;
        }
        throw new IllegalStateException("Status timeout");
    }

    static void digitalIO(Device device) throws InterruptedException {
        require(device.inputBit(0, 0) == ((device.inputByte(0) & 1) != 0), "Input mismatch");
        int saved = device.outputByte(0);
        try {
            device.writeByte(0, 0x40);
            device.writeBit(0, 2, true);
            until(() -> device.outputByte(0) == 0x44 && device.outputBit(0, 2));
        } finally {
            device.writeByte(0, saved);
        }
    }

    static List<Sample> recordMove(Servo axis) {
        var samples = new ArrayList<Sample>();
        long start = System.nanoTime();
        try (var log = axis.record(0)) {
            axis.moveRelative(200, SPEED);
            boolean done;
            do {
                done = switch (axis.await(Duration.ofMillis(20))) {
                    case Idle() -> true;
                    case TimedOut(var interval) -> false;
                };
                if (done) log.stop();
                while (true) {
                    require(System.nanoTime() - start < LIMIT.toNanos(), "Recording timeout");
                    var batch = log.read();
                    if (batch.isEmpty()) break;
                    samples.addAll(batch);
                }
            } while (!done);
        }
        require(!samples.isEmpty(), "Empty log");
        for (int i = 1; i < samples.size(); i++)
            require(samples.get(i).cycle() == samples.get(i - 1).cycle() + 1, "Cycle gap");
        return List.copyOf(samples);
    }

    static void atPosition(Servo axis, double target) throws InterruptedException {
        until(() -> {
            var s = axis.status();
            return s.operation() == 0 && Math.abs(s.commandPosition() - target) < 1e-6;
        });
    }

    public static void main(String[] args) throws InterruptedException {
        System.out.println("ABI " + Device.abiVersion() + " / " + Device.message(65616));
        List<Sample> samples;
        try (var device = Device.openSimulation(args[0])) {
            var state = device.status(1, 0);
            var first = state.axes().getFirst();
            require(!state.emergencyStop() && !first.servoOn() && first.operation() == 0,
                    "Expected idle axis with servo off");
            digitalIO(device);
            device.clearAxisAlarm(1);
            device.clearAmpAlarm(1);
            try (var axis = device.servoOn(1)) {
                until(() -> axis.status().servoOn() && !axis.status().ampAlarm());
                axis.home();
                axis.awaitIdle(LIMIT);
                until(() -> axis.status().homeDone() && axis.status().operation() == 0);
                require(axis.status().homeError() == 0, "Home error");
                double origin = axis.status().commandPosition();
                samples = recordMove(axis);
                atPosition(axis, origin + 200);
                axis.jog(new Profile(-200, 10000, 10000));
                until(() -> axis.status().commandVelocity() < 0);
                axis.stop();
                axis.awaitIdle(LIMIT);
                axis.moveAbsolute(origin, SPEED);
                Thread.sleep(5);
                axis.pause();
                until(() -> axis.status().paused() && axis.status().commandVelocity() == 0);
                axis.resume();
                axis.awaitIdle(LIMIT);
                atPosition(axis, origin);
            }
            until(() -> !device.axisStatus(1).servoOn());
        }
        double peak = samples.stream()
                .mapToDouble(Sample::commandVelocity)
                .max().orElseThrow();
        System.out.printf("%d consecutive cycles, peak %.1f, last position %.1f%n",
                samples.size(), peak, samples.getLast().commandPosition());
        System.out.println("PASS");
    }
}
