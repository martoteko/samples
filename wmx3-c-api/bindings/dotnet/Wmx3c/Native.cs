using System.Runtime.InteropServices;

namespace Wmx3c;

// ABI v1. All pointers are borrowed for the duration of a synchronous call.
internal static unsafe class Native
{
    private const string Library = "wmx3c";

    static Native()
    {
        if (Environment.GetEnvironmentVariable("WMX3C_LIB_DIR") is { Length: > 0 } dir)
        {
            string file = OperatingSystem.IsWindows() ? "wmx3c.dll" : "libwmx3c.so.1";
            string path = Path.GetFullPath(Path.Combine(dir, file));
            var module = new Lazy<nint>(() => NativeLibrary.Load(path));
            NativeLibrary.SetDllImportResolver(typeof(Native).Assembly,
                (name, _, _) => name == Library ? module.Value : 0);
        }
    }

    [DllImport(Library, EntryPoint = "wmx3c_abi_version", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern uint AbiVersion();

    [DllImport(Library, EntryPoint = "wmx3c_error_message", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ErrorMessage(int code, byte* buffer, uint capacity);

    [DllImport(Library, EntryPoint = "wmx3c_open", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Open([MarshalAs(UnmanagedType.LPUTF8Str)] string sdk_dir, uint flags, uint timeout_ms, out nint value);

    [DllImport(Library, EntryPoint = "wmx3c_close", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Close(nint device);

    [DllImport(Library, EntryPoint = "wmx3c_start_communication", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int StartCommunication(nint device, uint timeout_ms);

    [DllImport(Library, EntryPoint = "wmx3c_stop_communication", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int StopCommunication(nint device, uint timeout_ms);

    [DllImport(Library, EntryPoint = "wmx3c_get_status", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int GetStatus(nint device, out Status out_status, uint* axes, uint count, AxisStatus* out_axes);

    [DllImport(Library, EntryPoint = "wmx3c_get_axis_status", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int GetAxisStatus(nint device, uint axis, out AxisStatus value);

    [DllImport(Library, EntryPoint = "wmx3c_set_servo", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int SetServo(nint device, uint axis, uint on, uint timeout_ms);

    [DllImport(Library, EntryPoint = "wmx3c_clear_axis_alarm", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ClearAxisAlarm(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_clear_amp_alarm", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ClearAmpAlarm(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_home", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Home(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_move_absolute", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int MoveAbsolute(nint device, uint axis, double target, in Profile profile);

    [DllImport(Library, EntryPoint = "wmx3c_move_relative", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int MoveRelative(nint device, uint axis, double distance, in Profile profile);

    [DllImport(Library, EntryPoint = "wmx3c_jog", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Jog(nint device, uint axis, in Profile profile);

    [DllImport(Library, EntryPoint = "wmx3c_pause", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Pause(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_resume", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Resume(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_stop", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Stop(nint device, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_wait", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int Wait(nint device, uint axis, uint timeout_ms);

    [DllImport(Library, EntryPoint = "wmx3c_read_input_bit", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ReadInputBit(nint device, uint address, uint bit, out byte value);

    [DllImport(Library, EntryPoint = "wmx3c_read_output_bit", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ReadOutputBit(nint device, uint address, uint bit, out byte value);

    [DllImport(Library, EntryPoint = "wmx3c_write_output_bit", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int WriteOutputBit(nint device, uint address, uint bit, byte value);

    [DllImport(Library, EntryPoint = "wmx3c_read_input_byte", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ReadInputByte(nint device, uint address, out byte value);

    [DllImport(Library, EntryPoint = "wmx3c_read_output_byte", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int ReadOutputByte(nint device, uint address, out byte value);

    [DllImport(Library, EntryPoint = "wmx3c_write_output_byte", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int WriteOutputByte(nint device, uint address, byte value);

    [DllImport(Library, EntryPoint = "wmx3c_log_start", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int LogStart(nint device, uint channel, uint axis);

    [DllImport(Library, EntryPoint = "wmx3c_log_read", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int LogRead(nint device, LogSample* samples, uint capacity, out uint count, out uint overflow);

    [DllImport(Library, EntryPoint = "wmx3c_log_stop", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int LogStop(nint device);

    [DllImport(Library, EntryPoint = "wmx3c_log_close", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    internal static extern int LogClose(nint device);
}
