using System.Runtime.InteropServices;

namespace Wmx3c;

[StructLayout(LayoutKind.Sequential)]
public readonly record struct Profile(double Velocity, double Acceleration, double Deceleration);

[StructLayout(LayoutKind.Sequential)]
public struct Status
{
    public long Cycle;
    public double CycleTimeMs;
    public int EngineState;
    private uint _emergency_stop;
    public readonly bool EmergencyStop => _emergency_stop != 0;
}

[StructLayout(LayoutKind.Sequential)]
public struct AxisStatus
{
    public double CommandPosition;
    public double ActualPosition;
    public double CommandVelocity;
    public double ActualVelocity;
    public int OpState;
    public int DetailOpState;
    public int AmpAlarmCode;
    private uint _servo_on;
    public readonly bool ServoOn => _servo_on != 0;
    private uint _servo_offline;
    public readonly bool ServoOffline => _servo_offline != 0;
    private uint _amp_alarm;
    public readonly bool AmpAlarm => _amp_alarm != 0;
    private uint _following_error_alarm;
    public readonly bool FollowingErrorAlarm => _following_error_alarm != 0;
    private uint _encoder_delta_overflow_alarm;
    public readonly bool EncoderDeltaOverflowAlarm => _encoder_delta_overflow_alarm != 0;
    public int HomeState;
    public int HomeError;
    private uint _home_done;
    public readonly bool HomeDone => _home_done != 0;
    private uint _in_position;
    public readonly bool InPosition => _in_position != 0;
    private uint _command_distribution_end;
    public readonly bool CommandDistributionEnd => _command_distribution_end != 0;
    private uint _position_set;
    public readonly bool PositionSet => _position_set != 0;
    private uint _motion_complete;
    public readonly bool MotionComplete => _motion_complete != 0;
    private uint _motion_paused;
    public readonly bool MotionPaused => _motion_paused != 0;
}

[StructLayout(LayoutKind.Sequential)]
public struct LogSample
{
    public long Cycle;
    public double CommandPosition;
    public double ActualPosition;
    public double CommandVelocity;
    public double ActualVelocity;
    public int OpState;
    public int DetailOpState;
}
