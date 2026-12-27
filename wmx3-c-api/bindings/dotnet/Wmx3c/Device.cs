using System.Text;

namespace Wmx3c;

public sealed class WmxException : Exception
{
    public int Code { get; }
    internal WmxException(int code) : base($"WMX3 ({code}): {Device.ErrorMessage(code)}") => Code = code;
}

public sealed record OpenOptions(bool AllowHardware = false, bool KeepEngine = false);

/// <summary>One synchronous, thread-bound WMX3 connection. Dispose on the opening thread.</summary>
public sealed class Device : IDisposable
{
    public const int WaitTimeout = 65616;
    public const int Communicating = 2;
    public const int Idle = 0;
    public static uint AbiVersion => Native.AbiVersion();
    private readonly Thread owner = Thread.CurrentThread;
    private nint handle;
    private Recording? active;

    private nint Handle
    {
        get
        {
            if (Thread.CurrentThread != owner)
                throw new InvalidOperationException("Use the device on the thread that opened it.");
            ObjectDisposedException.ThrowIf(handle == 0, this);
            return handle;
        }
    }

    private static void Check(int code)
    {
        if (code != 0) throw new WmxException(code);
    }

    public static unsafe string ErrorMessage(int code)
    {
        Span<byte> text = stackalloc byte[256];
        fixed (byte* p = text)
        {
            if (Native.ErrorMessage(code, p, (uint)text.Length) != 0)
                return $"Unknown error {code}";
        }
        int end = text.IndexOf((byte)0);
        return end < 0 ? $"Unknown error {code}" : Encoding.UTF8.GetString(text[..end]);
    }

    public Device(string sdkDir, OpenOptions? options = null, uint timeoutMs = 5000)
    {
        ArgumentNullException.ThrowIfNull(sdkDir);
        if (sdkDir.Contains('\0')) throw new ArgumentException("Embedded NUL", nameof(sdkDir));
        if (AbiVersion != 1) throw new NotSupportedException("Expected WMX3 C ABI v1.");
        uint flags = (options?.AllowHardware == true ? 1u : 0u) |
                     (options?.KeepEngine == true ? 2u : 0u);
        Check(Native.Open(sdkDir, flags, timeoutMs, out handle));
    }

    // A finalizer would run on a different thread. Close consumes the handle even on failure.
    public void Dispose()
    {
        if (handle == 0) return;
        var h = Handle;
        handle = 0;
        active = null;
        Check(Native.Close(h));
    }

    public void StartCommunication(uint timeoutMs = 5000) =>
        Check(Native.StartCommunication(Handle, timeoutMs));

    public void StopCommunication(uint timeoutMs = 5000)
    {
        Check(Native.StopCommunication(Handle, timeoutMs));
        active = null;
    }

    public Status GetStatus() => GetStatus([], []);

    public unsafe Status GetStatus(ReadOnlySpan<uint> axes, Span<AxisStatus> output)
    {
        if (axes.Length != output.Length) throw new ArgumentException("Axis and output lengths must match.");
        fixed (uint* ids = axes)
        fixed (AxisStatus* values = output)
        {
            Check(Native.GetStatus(Handle, out var status, ids, (uint)axes.Length, values));
            return status;
        }
    }

    public AxisStatus GetAxisStatus(uint axis)
    {
        Check(Native.GetAxisStatus(Handle, axis, out var status));
        return status;
    }

    public void SetServo(uint axis, bool on, uint timeoutMs = 5000) =>
        Check(Native.SetServo(Handle, axis, on ? 1u : 0u, timeoutMs));
    public void ClearAxisAlarm(uint axis) => Check(Native.ClearAxisAlarm(Handle, axis));
    public void ClearAmpAlarm(uint axis) => Check(Native.ClearAmpAlarm(Handle, axis));
    public void Home(uint axis) => Check(Native.Home(Handle, axis));
    public void MoveAbsolute(uint axis, double target, Profile profile) =>
        Check(Native.MoveAbsolute(Handle, axis, target, profile));
    public void MoveRelative(uint axis, double distance, Profile profile) =>
        Check(Native.MoveRelative(Handle, axis, distance, profile));
    public void Jog(uint axis, Profile profile) => Check(Native.Jog(Handle, axis, profile));
    public void Pause(uint axis) => Check(Native.Pause(Handle, axis));
    public void Resume(uint axis) => Check(Native.Resume(Handle, axis));
    public void Stop(uint axis) => Check(Native.Stop(Handle, axis));
    public void Wait(uint axis, uint timeoutMs = 5000) => Check(Native.Wait(Handle, axis, timeoutMs));

    /// <summary>False means the interval expired. Motion continues.</summary>
    public bool WaitForIdle(uint axis, uint timeoutMs)
    {
        int rc = Native.Wait(Handle, axis, timeoutMs);
        if (rc == WaitTimeout) return false;
        Check(rc);
        return true;
    }

    public bool ReadInputBit(uint address, uint bit)
    {
        Check(Native.ReadInputBit(Handle, address, bit, out var value));
        return value != 0;
    }
    public bool ReadOutputBit(uint address, uint bit)
    {
        Check(Native.ReadOutputBit(Handle, address, bit, out var value));
        return value != 0;
    }
    public void WriteOutputBit(uint address, uint bit, bool value) =>
        Check(Native.WriteOutputBit(Handle, address, bit, (byte)(value ? 1 : 0)));
    public byte ReadInputByte(uint address)
    {
        Check(Native.ReadInputByte(Handle, address, out var value));
        return value;
    }
    public byte ReadOutputByte(uint address)
    {
        Check(Native.ReadOutputByte(Handle, address, out var value));
        return value;
    }
    public void WriteOutputByte(uint address, byte value) =>
        Check(Native.WriteOutputByte(Handle, address, value));

    public Recording Record(uint channel, uint axis)
    {
        var log = new Recording(this);
        Check(Native.LogStart(Handle, channel, axis));
        active = log;
        return log;
    }

    /// <summary>Use Stop to end collection, then Read until empty before disposing.</summary>
    public sealed class Recording : IDisposable
    {
        private readonly Device device;
        internal Recording(Device device) => this.device = device;
        private nint Handle
        {
            get
            {
                var h = device.Handle;
                ObjectDisposedException.ThrowIf(device.active != this, this);
                return h;
            }
        }
        public void Stop() => Check(Native.LogStop(Handle));

        public unsafe int Read(Span<LogSample> buffer, out bool overflow)
        {
            if (buffer.IsEmpty) throw new ArgumentException("Empty log buffer.", nameof(buffer));
            fixed (LogSample* p = buffer)
            {
                Check(Native.LogRead(Handle, p, (uint)buffer.Length, out var count, out var lost));
                overflow = lost != 0;
                return checked((int)count);
            }
        }

        public void Dispose()
        {
            if (device.active != this) return;
            Check(Native.LogClose(Handle));
            device.active = null;
        }
    }
}
