#ifndef WMX3C_H
#define WMX3C_H

#include <stdint.h>

#ifdef _WIN32
#  ifdef WMX3C_BUILD
#    define WMX3C_API __declspec(dllexport)
#  else
#    define WMX3C_API __declspec(dllimport)
#  endif
#  define WMX3C_CALL __cdecl
#else
#  define WMX3C_API __attribute__((visibility("default")))
#  define WMX3C_CALL
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ABI v1: fixed layouts, natural alignment, no SDK types or owned strings. */
#define WMX3C_ABI_VERSION 1u
#define WMX3C_OK 0
#define WMX3C_ERR_ARGUMENT (-1)
#define WMX3C_ERR_PLATFORM (-2)
#define WMX3C_ERR_STATE (-3)
#define WMX3C_ERR_BUFFER (-4)
#define WMX3C_ERR_INTERNAL (-5)
#define WMX3C_ERR_NO_MEMORY (-6)
#define WMX3C_WAIT_TIMEOUT 65616  /* Native CoreMotion WaitTimeout. */
#define WMX3C_ERROR_CAPACITY 256u

#define WMX3C_OPEN_ALLOW_HARDWARE 1u
#define WMX3C_OPEN_KEEP_ENGINE 2u
#define WMX3C_ENGINE_COMMUNICATING 2
#define WMX3C_AXIS_IDLE 0

typedef struct wmx3c_device wmx3c_device;

/* Trapezoidal profile in user units/s and user units/s^2. Only jog accepts
   negative velocity. All fields must be finite and nonzero. */
typedef struct wmx3c_profile {
    double velocity;
    double acceleration;
    double deceleration;
} wmx3c_profile;

typedef struct wmx3c_status {
    int64_t cycle;           /* Interrupt 0. */
    double cycle_time_ms;
    int32_t engine_state;    /* WMX3 EngineState */
    uint32_t emergency_stop;
} wmx3c_status;

typedef struct wmx3c_axis_status {
    double command_position;
    double actual_position;
    double command_velocity;
    double actual_velocity;
    int32_t op_state;        /* WMX3 OperationState */
    int32_t detail_op_state; /* WMX3 DetailOperationState */
    int32_t amp_alarm_code;
    uint32_t servo_on;
    uint32_t servo_offline;
    uint32_t amp_alarm;
    uint32_t following_error_alarm;
    uint32_t encoder_delta_overflow_alarm;
    int32_t home_state;       /* WMX3 HomeState */
    int32_t home_error;       /* WMX3 HomeError */
    uint32_t home_done;
    uint32_t in_position;
    uint32_t command_distribution_end;
    uint32_t position_set;
    uint32_t motion_complete;
    uint32_t motion_paused;
} wmx3c_axis_status;

typedef struct wmx3c_log_sample {
    int64_t cycle;
    double command_position;
    double actual_position;
    double command_velocity;
    double actual_velocity;
    int32_t op_state;
    int32_t detail_op_state;
} wmx3c_log_sample;

WMX3C_API uint32_t WMX3C_CALL wmx3c_abi_version(void);

/* All other functions return 0 on success, a positive SDK error, or a negative
   wrapper error. Outputs are valid on success only. capacity includes the NUL. */
WMX3C_API int32_t WMX3C_CALL wmx3c_error_message(
    int32_t code, char *buffer, uint32_t capacity);

/* Use and close each handle on its opening thread. Pass the UTF-8 SDK directory.
   flags=0 requires Simulation only. CreateDevice may start the engine. No
   communication, servo, or motion command is issued by open. *out is NULL on
   failure. All timeouts are finite milliseconds in [1, UINT32_MAX-1]. */
WMX3C_API int32_t WMX3C_CALL wmx3c_open(
    const char *sdk_dir, uint32_t flags, uint32_t timeout_ms, wmx3c_device **out);
/* Consumes the handle even on error. CloseDevice may exit the engine when last
   unless KEEP_ENGINE was set. Stop motion and communication explicitly. */
WMX3C_API int32_t WMX3C_CALL wmx3c_close(wmx3c_device *device);

WMX3C_API int32_t WMX3C_CALL wmx3c_start_communication(
    wmx3c_device *device, uint32_t timeout_ms);
/* Closes this handle's log first, discarding unread samples. If log cleanup
   fails, returns its error before issuing the engine-wide stop request. */
WMX3C_API int32_t WMX3C_CALL wmx3c_stop_communication(
    wmx3c_device *device, uint32_t timeout_ms);

/* One GetStatus call. Either request engine status, axes, or both. For
   count > 0, axes and out_axes each have count elements in matching order. */
WMX3C_API int32_t WMX3C_CALL wmx3c_get_status(
    wmx3c_device *device, wmx3c_status *out_status, const uint32_t *axes,
    uint32_t count, wmx3c_axis_status *out_axes);
WMX3C_API int32_t WMX3C_CALL wmx3c_get_axis_status(
    wmx3c_device *device, uint32_t axis, wmx3c_axis_status *out);

WMX3C_API int32_t WMX3C_CALL wmx3c_set_servo(
    wmx3c_device *device, uint32_t axis, uint32_t on, uint32_t timeout_ms);
WMX3C_API int32_t WMX3C_CALL wmx3c_clear_axis_alarm(wmx3c_device *device, uint32_t axis);
WMX3C_API int32_t WMX3C_CALL wmx3c_clear_amp_alarm(wmx3c_device *device, uint32_t axis);

/* Nonblocking commands. Home uses the configured homing parameters. */
WMX3C_API int32_t WMX3C_CALL wmx3c_home(wmx3c_device *device, uint32_t axis);
WMX3C_API int32_t WMX3C_CALL wmx3c_move_absolute(
    wmx3c_device *device, uint32_t axis, double target, const wmx3c_profile *profile);
WMX3C_API int32_t WMX3C_CALL wmx3c_move_relative(
    wmx3c_device *device, uint32_t axis, double distance, const wmx3c_profile *profile);
WMX3C_API int32_t WMX3C_CALL wmx3c_jog(
    wmx3c_device *device, uint32_t axis, const wmx3c_profile *profile);
WMX3C_API int32_t WMX3C_CALL wmx3c_pause(wmx3c_device *device, uint32_t axis);
WMX3C_API int32_t WMX3C_CALL wmx3c_resume(wmx3c_device *device, uint32_t axis);
WMX3C_API int32_t WMX3C_CALL wmx3c_stop(wmx3c_device *device, uint32_t axis);
/* Wait for Idle. Timeout does not cancel motion. Idle does not imply InPos. */
WMX3C_API int32_t WMX3C_CALL wmx3c_wait(
    wmx3c_device *device, uint32_t axis, uint32_t timeout_ms);

/* Zero-based byte addresses and bits [0,7]. Bit values are 0 or 1. */
WMX3C_API int32_t WMX3C_CALL wmx3c_read_input_bit(
    wmx3c_device *device, uint32_t address, uint32_t bit, uint8_t *out);
WMX3C_API int32_t WMX3C_CALL wmx3c_read_output_bit(
    wmx3c_device *device, uint32_t address, uint32_t bit, uint8_t *out);
WMX3C_API int32_t WMX3C_CALL wmx3c_write_output_bit(
    wmx3c_device *device, uint32_t address, uint32_t bit, uint8_t value);
WMX3C_API int32_t WMX3C_CALL wmx3c_read_input_byte(
    wmx3c_device *device, uint32_t address, uint8_t *out);
WMX3C_API int32_t WMX3C_CALL wmx3c_read_output_byte(
    wmx3c_device *device, uint32_t address, uint8_t *out);
WMX3C_API int32_t WMX3C_CALL wmx3c_write_output_byte(
    wmx3c_device *device, uint32_t address, uint8_t value);

/* One single-axis memory log per handle. Read repeatedly while recording.
   After stop, drain to count=0 before close. close discards unread samples. */
WMX3C_API int32_t WMX3C_CALL wmx3c_log_start(
    wmx3c_device *device, uint32_t channel, uint32_t axis);
WMX3C_API int32_t WMX3C_CALL wmx3c_log_read(
    wmx3c_device *device, wmx3c_log_sample *samples, uint32_t capacity,
    uint32_t *count, uint32_t *overflow);
WMX3C_API int32_t WMX3C_CALL wmx3c_log_stop(wmx3c_device *device);
WMX3C_API int32_t WMX3C_CALL wmx3c_log_close(wmx3c_device *device);

#ifdef __cplusplus
}
#endif
#endif
