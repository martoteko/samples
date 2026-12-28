import java.time.Duration;
import wmx3.Device;
import wmx3.Device.Profile;

/** Exit a servo scope by throwing while the simulated axis is moving. */
public class ScopeExit {
    private static final class EndTrial extends RuntimeException {}

    public static void main(String[] args) throws InterruptedException {
        try (var device = Device.openSimulation(args[0])) {
            try (var axis = device.servoOn(1)) {
                axis.home();
                axis.awaitIdle(Duration.ofSeconds(10));
                AllApis.until(() -> axis.status().homeDone() && axis.status().homeError() == 0);
                try (var log = axis.record(0)) {
                    axis.moveRelative(200, new Profile(1000, 10000, 10000));
                    var outcome = axis.await(Duration.ofMillis(20));
                    AllApis.require(outcome instanceof Device.TimedOut, "Expected timeout");
                    AllApis.require(axis.status().commandVelocity() > 0, "Expected motion");
                    throw new EndTrial();
                }
            } catch (EndTrial expected) {
                if (expected.getSuppressed().length != 0) throw expected;
            }
            AllApis.until(() -> {
                var s = device.axisStatus(1);
                return !s.servoOn() && s.commandVelocity() == 0 && s.operation() == 0;
            });
            System.out.println("PASS timeout during motion, then idle, velocity 0 and servo off");
        }
    }
}
