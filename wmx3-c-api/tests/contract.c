#include "wmx3c.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

_Static_assert(WMX3C_ABI_VERSION == 1, "Review layouts for the new ABI");
_Static_assert(sizeof(wmx3c_profile) == 24, "profile");
_Static_assert(offsetof(wmx3c_profile, deceleration) == 16, "deceleration");
_Static_assert(sizeof(wmx3c_status) == 24, "status");
_Static_assert(offsetof(wmx3c_status, engine_state) == 16, "engine_state");
_Static_assert(sizeof(wmx3c_axis_status) == 96, "axis_status");
_Static_assert(offsetof(wmx3c_axis_status, op_state) == 32, "op_state");
_Static_assert(offsetof(wmx3c_axis_status, servo_on) == 44, "servo_on");
_Static_assert(offsetof(wmx3c_axis_status, motion_paused) == 92, "motion_paused");
_Static_assert(sizeof(wmx3c_log_sample) == 48, "log_sample");
_Static_assert(offsetof(wmx3c_log_sample, op_state) == 40, "log op_state");

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)
#define INVALID(call) CHECK((call) == WMX3C_ERR_ARGUMENT)

int main(void)
{
    const int32_t codes[] = {WMX3C_OK, WMX3C_ERR_ARGUMENT, WMX3C_WAIT_TIMEOUT};
    char message[WMX3C_ERROR_CAPACITY];
    CHECK(wmx3c_abi_version() == WMX3C_ABI_VERSION);
    for (size_t i = 0; i < sizeof codes / sizeof codes[0]; ++i) {
        memset(message, '?', sizeof message);
        CHECK(wmx3c_error_message(codes[i], message, sizeof message) == WMX3C_OK);
        CHECK(message[0] != '\0' && memchr(message, '\0', sizeof message) != NULL);
    }
    INVALID(wmx3c_error_message(WMX3C_OK, NULL, sizeof message));
    INVALID(wmx3c_error_message(WMX3C_OK, message, 0));
    message[1] = '?';
    CHECK(wmx3c_error_message(WMX3C_ERR_ARGUMENT, message, 1) == WMX3C_ERR_BUFFER);
    CHECK(message[1] == '?');

    /* Only rejected opens. This test must run without an engine. */
    wmx3c_status status;
    wmx3c_device *device = (void *)&status;
    INVALID(wmx3c_open(NULL, 0, 10, &device));
    CHECK(device == NULL);
    INVALID(wmx3c_open("", 0, 10, &device));
    INVALID(wmx3c_open("unused", 0, 10, NULL));
    INVALID(wmx3c_open("unused", 0x80000000u, 10, &device));
    INVALID(wmx3c_open("unused", 0, 0, &device));
    INVALID(wmx3c_open("unused", 0, UINT32_MAX, &device));

    const wmx3c_profile profile = {1.0, 2.0, 2.0};
    wmx3c_axis_status axis;
    wmx3c_log_sample sample;
    uint32_t count, overflow;
    uint8_t value;
    INVALID(wmx3c_close(NULL));
    INVALID(wmx3c_start_communication(NULL, 10));
    INVALID(wmx3c_stop_communication(NULL, 10));
    INVALID(wmx3c_get_status(NULL, &status, NULL, 0, NULL));
    INVALID(wmx3c_get_axis_status(NULL, 0, &axis));
    INVALID(wmx3c_set_servo(NULL, 0, 0, 10));
    INVALID(wmx3c_clear_axis_alarm(NULL, 0));
    INVALID(wmx3c_clear_amp_alarm(NULL, 0));
    INVALID(wmx3c_home(NULL, 0));
    INVALID(wmx3c_move_absolute(NULL, 0, 1.0, &profile));
    INVALID(wmx3c_move_relative(NULL, 0, 1.0, &profile));
    INVALID(wmx3c_jog(NULL, 0, &profile));
    INVALID(wmx3c_pause(NULL, 0));
    INVALID(wmx3c_resume(NULL, 0));
    INVALID(wmx3c_stop(NULL, 0));
    INVALID(wmx3c_wait(NULL, 0, 10));
    INVALID(wmx3c_read_input_bit(NULL, 0, 0, &value));
    INVALID(wmx3c_read_output_bit(NULL, 0, 0, &value));
    INVALID(wmx3c_write_output_bit(NULL, 0, 0, 1));
    INVALID(wmx3c_read_input_byte(NULL, 0, &value));
    INVALID(wmx3c_read_output_byte(NULL, 0, &value));
    INVALID(wmx3c_write_output_byte(NULL, 0, 1));
    INVALID(wmx3c_log_start(NULL, 0, 0));
    INVALID(wmx3c_log_read(NULL, &sample, 1, &count, &overflow));
    INVALID(wmx3c_log_stop(NULL));
    INVALID(wmx3c_log_close(NULL));
    return 0;
}
