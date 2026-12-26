// Dedicated idle Simulation engine only. This moves axis 1 and writes output byte 0.
using System.Diagnostics;
using Wmx3c;

if (args.Length != 1) throw new ArgumentException("Usage: all_apis SDK_DIR");
const uint axis = 1;
var profile = new Profile(1000, 10000, 10000);
Console.WriteLine($"ABI {Device.AbiVersion}, timeout: {Device.ErrorMessage(Device.WaitTimeout)}");

using (var dev = new Device(args[0]))
{
    if (dev.GetStatus().EngineState == Device.Communicating)
        throw new InvalidOperationException("Simulation already communicating");
    try
    {
        dev.StartCommunication();
        Span<AxisStatus> axes = stackalloc AxisStatus[2];
        var s = dev.GetStatus([axis, 0], axes);
        if (s.EngineState != Device.Communicating || s.EmergencyStop ||
            axes[0].ServoOn || axes[0].OpState != Device.Idle)
            throw new InvalidOperationException("Expected idle axis with servo off");

        DigitalIO(dev);
        try { Motion(dev); }
        catch
        {
            try { dev.Stop(axis); }
            finally { dev.Wait(axis); }
            throw;
        }
        finally { dev.SetServo(axis, false); }
    }
    finally { dev.StopCommunication(); }
}
Console.WriteLine("PASS");

static AxisStatus Until(Device dev, string label, Func<AxisStatus, bool> ready)
{
    var timer = Stopwatch.StartNew();
    while (timer.Elapsed < TimeSpan.FromSeconds(1))
    {
        Thread.Sleep(5);
        var s = dev.GetAxisStatus(axis);
        if (ready(s)) return s;
    }
    throw new TimeoutException(label);
}

static void At(Device dev, double position) =>
    Until(dev, "position", s => s.OpState == Device.Idle && Math.Abs(s.CommandPosition - position) < 1e-6);

static void DigitalIO(Device dev)
{
    if (dev.ReadInputBit(0, 0) != ((dev.ReadInputByte(0) & 1) != 0))
        throw new InvalidOperationException("Input mismatch");
    byte saved = dev.ReadOutputByte(0);
    try
    {
        dev.WriteOutputByte(0, 0x40);
        dev.WriteOutputBit(0, 2, true);
        for (int i = 0; i < 200; i++)
        {
            Thread.Sleep(5);
            if (dev.ReadOutputByte(0) == 0x44 && dev.ReadOutputBit(0, 2)) return;
        }
        throw new TimeoutException("Output mismatch");
    }
    finally { dev.WriteOutputByte(0, saved); }
}

void RecordMove(Device dev)
{
    using var log = dev.Record(0, axis);
    Span<LogSample> buffer = stackalloc LogSample[100];
    var timer = Stopwatch.StartNew();
    dev.MoveRelative(axis, 200, profile);
    long? previous = null;
    int total = 0;
    bool idle;
    do
    {
        idle = dev.WaitForIdle(axis, 20);
        if (idle) log.Stop();
        while (true)
        {
            if (timer.Elapsed > TimeSpan.FromSeconds(5)) throw new TimeoutException("Log drain");
            int n = log.Read(buffer, out bool overflow);
            if (overflow) throw new InvalidOperationException("Log overflow");
            if (n == 0) break;
            foreach (var sample in buffer[..n])
            {
                if (previous.HasValue && sample.Cycle != previous + 1)
                    throw new InvalidOperationException("Missing cycle");
                previous = sample.Cycle;
                total++;
            }
        }
    } while (!idle);
    if (total == 0) throw new InvalidOperationException("Empty log");
    Console.WriteLine($"{total} consecutive samples");
}

void Motion(Device dev)
{
    dev.ClearAxisAlarm(axis);
    dev.ClearAmpAlarm(axis);
    dev.SetServo(axis, true);
    Until(dev, "servo", s => s.ServoOn && !s.AmpAlarm);
    dev.Home(axis);
    dev.Wait(axis);
    var home = Until(dev, "home", s => s.HomeDone && s.HomeError == 0 && s.OpState == Device.Idle);
    RecordMove(dev);
    At(dev, home.CommandPosition + 200);
    dev.Jog(axis, profile with { Velocity = -200 });
    Until(dev, "jog", s => s.CommandVelocity < 0);
    dev.Stop(axis);
    dev.Wait(axis);
    dev.MoveAbsolute(axis, home.CommandPosition, profile);
    Thread.Sleep(5);
    dev.Pause(axis);
    Until(dev, "pause", s => s.MotionPaused && s.CommandVelocity == 0);
    dev.Resume(axis);
    dev.Wait(axis);
    At(dev, home.CommandPosition);
}
