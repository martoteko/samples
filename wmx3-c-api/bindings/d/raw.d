module raw;

extern(C) nothrow @nogc:

struct Profile {
    double velocity;
    double acceleration;
    double deceleration;
}

struct Status {
    long cycle;
    double cycle_time_ms;
    int engine_state;
    uint emergency_stop;
}

struct AxisStatus {
    double command_position;
    double actual_position;
    double command_velocity;
    double actual_velocity;
    int op_state;
    int detail_op_state;
    int amp_alarm_code;
    uint servo_on;
    uint servo_offline;
    uint amp_alarm;
    uint following_error_alarm;
    uint encoder_delta_overflow_alarm;
    int home_state;
    int home_error;
    uint home_done;
    uint in_position;
    uint command_distribution_end;
    uint position_set;
    uint motion_complete;
    uint motion_paused;
}

struct LogSample {
    long cycle;
    double command_position;
    double actual_position;
    double command_velocity;
    double actual_velocity;
    int op_state;
    int detail_op_state;
}

uint wmx3c_abi_version();
int wmx3c_error_message(int code, char* buffer, uint capacity);
int wmx3c_open(const(char)* sdk_dir, uint flags, uint timeout_ms, void** dest);
int wmx3c_close(void* device);
int wmx3c_start_communication(void* device, uint timeout_ms);
int wmx3c_stop_communication(void* device, uint timeout_ms);
int wmx3c_get_status(void* device, Status* out_status, const(uint)* axes, uint count, AxisStatus* out_axes);
int wmx3c_get_axis_status(void* device, uint axis, AxisStatus* dest);
int wmx3c_set_servo(void* device, uint axis, uint on, uint timeout_ms);
int wmx3c_clear_axis_alarm(void* device, uint axis);
int wmx3c_clear_amp_alarm(void* device, uint axis);
int wmx3c_home(void* device, uint axis);
int wmx3c_move_absolute(void* device, uint axis, double target, const(Profile)* profile);
int wmx3c_move_relative(void* device, uint axis, double distance, const(Profile)* profile);
int wmx3c_jog(void* device, uint axis, const(Profile)* profile);
int wmx3c_pause(void* device, uint axis);
int wmx3c_resume(void* device, uint axis);
int wmx3c_stop(void* device, uint axis);
int wmx3c_wait(void* device, uint axis, uint timeout_ms);
int wmx3c_read_input_bit(void* device, uint address, uint bit, ubyte* dest);
int wmx3c_read_output_bit(void* device, uint address, uint bit, ubyte* dest);
int wmx3c_write_output_bit(void* device, uint address, uint bit, ubyte value);
int wmx3c_read_input_byte(void* device, uint address, ubyte* dest);
int wmx3c_read_output_byte(void* device, uint address, ubyte* dest);
int wmx3c_write_output_byte(void* device, uint address, ubyte value);
int wmx3c_log_start(void* device, uint channel, uint axis);
int wmx3c_log_read(void* device, LogSample* samples, uint capacity, uint* count, uint* overflow);
int wmx3c_log_stop(void* device);
int wmx3c_log_close(void* device);
