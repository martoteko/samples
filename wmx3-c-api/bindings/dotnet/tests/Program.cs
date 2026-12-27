using System.Reflection;
using System.Runtime.InteropServices;
using System.Text.RegularExpressions;
using Wmx3c;

static void Require(bool condition, string message)
{
    if (!condition) throw new Exception(message);
}

static T Throws<T>(Action action) where T : Exception
{
    try { action(); }
    catch (T ex) { return ex; }
    throw new Exception($"Expected {typeof(T).Name}");
}

Require(Device.AbiVersion == 1, "Wrong ABI");
Require(Marshal.SizeOf<Profile>() == 24 && Marshal.SizeOf<Status>() == 24 &&
        Marshal.SizeOf<AxisStatus>() == 96 && Marshal.SizeOf<LogSample>() == 48, "ABI sizes");
Require(Marshal.OffsetOf<AxisStatus>("_servo_on") == 44 &&
        Marshal.OffsetOf<AxisStatus>("_motion_paused") == 92 &&
        Marshal.OffsetOf<LogSample>(nameof(LogSample.OpState)) == 40, "ABI offsets");
var header = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "wmx3c.h"));
var expected = Regex.Matches(header, @"WMX3C_CALL\s+(wmx3c_\w+)\s*\(")
    .Select(m => m.Groups[1].Value).ToHashSet();
var imports = typeof(Device).Assembly.GetType("Wmx3c.Native")!
    .GetMethods(BindingFlags.NonPublic | BindingFlags.Static)
    .Select(m => m.GetCustomAttribute<DllImportAttribute>())
    .OfType<DllImportAttribute>().ToArray();
Require(expected.Count >= 29 && expected.SetEquals(imports.Select(i => i.EntryPoint!)), "ABI coverage");
Require(imports.All(i => i.CallingConvention == CallingConvention.Cdecl), "Calling convention");
Require(Device.ErrorMessage(Device.WaitTimeout).Length > 0, "No timeout message");
Throws<ArgumentException>(() => new Device("bad\0path"));
Require(Throws<WmxException>(() => new Device("")).Code == -1, "Lost native error");
Console.WriteLine($"ABI contract PASS ({expected.Count} imports)");

if (args.Length == 0) return;
if (args.Length != 2 || args[1] != "--simulation") throw new ArgumentException("SDK_DIR --simulation");
using var d = new Device(args[0]);
Require(d.GetStatus().EngineState != Device.Communicating, "Already communicating");
Throws<ArgumentException>(() => d.GetStatus([1], []));
Task.Run(() => Throws<InvalidOperationException>(d.Dispose)).GetAwaiter().GetResult();
try
{
    d.StartCommunication();
    var old = d.Record(0, 1);
    using (old)
    {
        Throws<ArgumentException>(() => old.Read([], out _));
        Require(Throws<WmxException>(() => d.Record(0, 1)).Code == -3, "Second log");
    }
    using var log = d.Record(0, 1);
    old.Dispose();
    Throws<ObjectDisposedException>(old.Stop);
    log.Stop();
    log.Read(new LogSample[8], out _);
}
finally { d.StopCommunication(); }
d.Dispose();
Throws<ObjectDisposedException>(() => d.GetAxisStatus(0));
Console.WriteLine("Thread and recording lifetime PASS");
