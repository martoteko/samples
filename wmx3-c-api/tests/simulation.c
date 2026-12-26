/* Integration test for an idle, dedicated WMX3 Simulation setup. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif
#include "wmx3c.h"

#include <math.h>
#include <stdio.h>
#ifdef _WIN32
#include <windows.h>
static void settle(void) { Sleep(25); }
#else
#include <time.h>
static void settle(void) {
    const struct timespec delay = {0, 25000000};
    nanosleep(&delay, NULL);
}
#endif

static int failed(int32_t result, const char *operation)
{
    if (result == WMX3C_OK) return 0;
    char message[WMX3C_ERROR_CAPACITY] = "";
    wmx3c_error_message(result, message, sizeof message);
    fprintf(stderr, "%s returned %d (%s)\n", operation, (int)result, message);
    return 1;
}

#define CALL(expr) do { if (failed((expr), #expr)) goto cleanup; } while (0)
#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "line %d: %s failed\n", __LINE__, #expr); \
        goto cleanup; \
    } \
} while (0)
#define INVALID(expr) CHECK((expr) == WMX3C_ERR_ARGUMENT)

int main(int argc, char **argv)
{
    const uint32_t timeout = 5000, axis = 1, axes[] = {1, 0};
    const wmx3c_profile profile = {1000, 10000, 10000};
    const wmx3c_profile reverse = {-200, 10000, 10000};
    wmx3c_device *device = NULL;
    wmx3c_status status;
    wmx3c_axis_status states[2];
    wmx3c_log_sample samples[7];
    uint32_t count, overflow, total = 0;
    int64_t last_cycle = -1;
    double start, last_position;
    uint8_t saved_output = 0, data;
    int communication = 0, restore_output = 0, servo = 0, moving = 0, result = 1;

    if (argc != 2) {
        fprintf(stderr, "Usage: wmx3c_simulation SDK_DIR\n");
        return 2;
    }
    CALL(wmx3c_open(argv[1], 0, timeout, &device));
    CALL(wmx3c_get_status(device, &status, NULL, 0, NULL));
    CHECK(status.engine_state != WMX3C_ENGINE_COMMUNICATING);
    INVALID(wmx3c_get_status(device, NULL, NULL, 0, NULL));
    INVALID(wmx3c_get_status(device, &status, axes, UINT32_MAX, states));
    INVALID(wmx3c_get_axis_status(device, UINT32_MAX, states));
    INVALID(wmx3c_set_servo(device, axis, 2, timeout));
    INVALID(wmx3c_move_absolute(device, axis, NAN, &profile));
    INVALID(wmx3c_move_relative(device, axis, 20, &reverse));
    INVALID(wmx3c_jog(device, axis, NULL));
    INVALID(wmx3c_write_output_bit(device, 0, 8, 0));
    INVALID(wmx3c_write_output_bit(device, 0, 0, 2));
    INVALID(wmx3c_read_input_byte(device, UINT32_MAX, &data));
    INVALID(wmx3c_log_start(device, UINT32_MAX, axis));
    CHECK(wmx3c_log_stop(device) == WMX3C_ERR_STATE);

    communication = 1; /* Even a timed-out request can take effect. */
    CALL(wmx3c_start_communication(device, timeout));
    CALL(wmx3c_get_status(device, &status, axes, 2, states));
    CHECK(status.engine_state == WMX3C_ENGINE_COMMUNICATING && !status.emergency_stop);
    CHECK(!states[0].servo_on && states[0].op_state == WMX3C_AXIS_IDLE);
    CALL(wmx3c_read_input_byte(device, 0, &data));
    CALL(wmx3c_read_input_bit(device, 0, 0, &data));
    CALL(wmx3c_read_output_byte(device, 0, &saved_output));
    restore_output = 1;
    CALL(wmx3c_write_output_byte(device, 0, 0x40));
    CALL(wmx3c_write_output_bit(device, 0, 2, 1));
    settle();
    CALL(wmx3c_read_output_bit(device, 0, 2, &data));
    CHECK(data == 1);
    CALL(wmx3c_read_output_byte(device, 0, &data));
    CHECK(data == 0x44);

    servo = 1;
    CALL(wmx3c_set_servo(device, axis, 1, timeout));
    CALL(wmx3c_get_axis_status(device, axis, &states[0]));
    CHECK(states[0].servo_on);
    start = states[0].command_position;
    CALL(wmx3c_log_start(device, 0, axis));
    CHECK(wmx3c_log_start(device, 0, axis) == WMX3C_ERR_STATE);
    INVALID(wmx3c_log_read(device, samples, 0, &count, &overflow));
    moving = 1;
    CALL(wmx3c_move_relative(device, axis, 200, &profile));
    CHECK(wmx3c_wait(device, axis, 20) == WMX3C_WAIT_TIMEOUT);
    CALL(wmx3c_wait(device, axis, timeout));
    moving = 0;
    settle();
    CALL(wmx3c_get_status(device, &status, axes, 2, states));
    CHECK(fabs(states[0].command_position - (start + 200)) < 1e-6);
    CHECK(states[0].op_state == WMX3C_AXIS_IDLE && states[0].servo_on && !states[1].servo_on);

    /* Consume part of a batch, stop, then verify that no cycles are lost. */
    last_position = start;
    do {
        CALL(wmx3c_log_read(device, samples, 7, &count, &overflow));
        CHECK(count <= 7 && !overflow);
        if (total == 0) {
            CHECK(count > 0);
            CALL(wmx3c_log_stop(device));
        }
        for (uint32_t i = 0; i < count; ++i) {
            CHECK(last_cycle < 0 || samples[i].cycle == last_cycle + 1);
            last_cycle = samples[i].cycle;
            last_position = samples[i].command_position;
        }
        total += count;
        CHECK(total < 10000);
    } while (count);
    CHECK(total > 7 && fabs(last_position - (start + 200)) < 1e-6);
    CALL(wmx3c_log_close(device));
    CHECK(wmx3c_log_read(device, samples, 7, &count, &overflow) == WMX3C_ERR_STATE);
    CALL(wmx3c_log_start(device, 0, axis));
    CALL(wmx3c_log_close(device)); /* Stops an active log before releasing it. */
    printf("Axis 1 reached %.3f, read %u consecutive samples\n", last_position, (unsigned)total);

    moving = 1;
    CALL(wmx3c_jog(device, axis, &reverse));
    settle();
    CALL(wmx3c_get_axis_status(device, axis, &states[0]));
    CHECK(states[0].command_velocity < 0);
    CALL(wmx3c_stop(device, axis));
    CALL(wmx3c_wait(device, axis, timeout));
    CALL(wmx3c_move_absolute(device, axis, start, &profile));
    settle();
    CALL(wmx3c_pause(device, axis));
    for (int i = 0; i < 40; ++i) {
        settle();
        CALL(wmx3c_get_axis_status(device, axis, &states[0]));
        if (states[0].motion_paused && states[0].command_velocity == 0) break;
    }
    CHECK(states[0].motion_paused && states[0].command_velocity == 0);
    CALL(wmx3c_resume(device, axis));
    CALL(wmx3c_wait(device, axis, timeout));
    moving = 0;
    CALL(wmx3c_get_axis_status(device, axis, &states[0]));
    CHECK(fabs(states[0].command_position - start) < 1e-6);

    CALL(wmx3c_log_start(device, 0, axis));
    CALL(wmx3c_stop_communication(device, timeout));
    communication = 0;
    CHECK(wmx3c_log_read(device, samples, 7, &count, &overflow) == WMX3C_ERR_STATE);
    communication = 1;
    CALL(wmx3c_start_communication(device, timeout));
    CALL(wmx3c_log_start(device, 0, axis));
    CALL(wmx3c_log_close(device));
    result = 0;

cleanup:
    if (moving) {
        failed(wmx3c_stop(device, axis), "stop");
        failed(wmx3c_wait(device, axis, timeout), "wait");
    }
    if (device) result |= failed(wmx3c_log_close(device), "close log");
    if (servo) result |= failed(wmx3c_set_servo(device, axis, 0, timeout), "servo off");
    if (restore_output) result |= failed(wmx3c_write_output_byte(device, 0, saved_output), "restore output");
    if (communication) result |= failed(wmx3c_stop_communication(device, timeout), "stop communication");
    if (device) result |= failed(wmx3c_close(device), "close device");
    return result;
}
