package wmx3;

import java.time.Duration;
import java.nio.file.*;
import java.util.regex.*;
import wmx3.Device.*;

public class Tests {
    static void check(boolean ok) { if (!ok) throw new AssertionError(); }
    static void invalid(Runnable action) {
        try { action.run(); throw new AssertionError(); }
        catch (IllegalArgumentException expected) {}
    }
    public static void main(String[] args) throws Exception {
        var interval = Duration.ofMillis(20);
        check(Device.result(0, interval) instanceof Idle);
        check(Device.result(65616, interval).equals(new TimedOut(interval)));
        check(Device.millis(interval) == 20);
        check(Device.millis(Duration.ofMillis(4294967294L)) == -2);
        invalid(() -> Device.millis(Duration.ZERO));
        invalid(() -> Device.millis(Duration.ofNanos(1500000)));
        invalid(() -> Device.millis(Duration.ofMillis(4294967295L)));
        invalid(() -> new Profile(Double.NaN, 1, 1));
        invalid(() -> new Profile(1, 0, 1));
        invalid(() -> new Profile(1, 1, -1));
        var header = Files.readString(Path.of("../../include/wmx3c.h"));
        var source = Files.readString(Path.of("src/wmx3/Native.java"));
        var functions = Pattern.compile("WMX3C_CALL wmx3c_(\\w+)\\(").matcher(header);
        int count = 0;
        while (functions.find()) {
            check(source.contains("bind(\"" + functions.group(1) + "\""));
            count++;
        }
        check(count == 29);
        System.out.println("PASS timeouts, profiles and 29 bindings");
    }
}
