/* Run on a dedicated, idle WMX3 Simulation engine with default homing. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif
#include "wmx3c.h"
#include <math.h>
#include <stdio.h>
#ifdef _WIN32
#include <windows.h>
static void tick(void) { Sleep(5); }
#else
#include <time.h>
static void tick(void) {
    const struct timespec delay = {0, 5000000};
    nanosleep(&delay, NULL);
}
#endif

static const uint32_t axis = 1, timeout_ms = 5000;

static int failed(int32_t code, const char *call)
{
    if (!code) return 0;
    char text[WMX3C_ERROR_CAPACITY] = "";
    wmx3c_error_message(code, text, sizeof text);
    fprintf(stderr, "%s returned %d (%s)\n", call, (int)code, text);
    return 1;
}

#define TRY(call) do { if (failed((call), #call)) return 1; } while (0)
#define REQUIRE(test) do { if (!(test)) { \
    fprintf(stderr, "line %d: %s failed\n", __LINE__, #test); return 1; \
} } while (0)

static int digital_io(wmx3c_device *dev)
{
    uint8_t input, bit, output;
    TRY(wmx3c_read_input_byte(dev, 0, &input));
    TRY(wmx3c_read_input_bit(dev, 0, 0, &bit));
    REQUIRE(bit == (input & 1));
    TRY(wmx3c_write_output_byte(dev, 0, 0x40));
    TRY(wmx3c_write_output_bit(dev, 0, 2, 1));
    for (int i = 0; i < 200; ++i) {
        tick();
        TRY(wmx3c_read_output_byte(dev, 0, &output));
        if (output == 0x44) break;
    }
    TRY(wmx3c_read_output_bit(dev, 0, 2, &bit));
    REQUIRE(output == 0x44 && bit == 1);
    puts("I/O: output byte 0 = 0x44");
    return 0;
}

/* Wait returns on Idle. The status snapshot may still show the previous cycle. */
static int at_position(wmx3c_device *dev, double target)
{
    for (int i = 0; i < 200; ++i) {
        wmx3c_axis_status s;
        tick();
        TRY(wmx3c_get_axis_status(dev, axis, &s));
        if (s.op_state == WMX3C_AXIS_IDLE && fabs(s.command_position - target) < 1e-6)
            return 0;
    }
    fprintf(stderr, "Axis 1 did not settle at %.3f\n", target);
    return 1;
}

static int record_move(wmx3c_device *dev, const wmx3c_profile *profile, double start)
{
    wmx3c_log_sample samples[100];
    int64_t last_cycle = -1;
    unsigned total = 0;
    int stopped = 0;
#ifdef WMX3C_TRACE_CSV
    wmx3c_status state;
    FILE *trace = fopen("relative.csv", "wx");
    REQUIRE(trace != NULL);
    TRY(wmx3c_get_status(dev, &state, NULL, 0, NULL));
    fprintf(trace, "cycle,cycle_ms,command_position,actual_position,command_velocity,actual_velocity,op_state,detail_op_state\n");
#endif
    TRY(wmx3c_log_start(dev, 0, axis));
    TRY(wmx3c_move_relative(dev, axis, 200, profile));
    /* A timeout leaves motion active. Drain between waits and once after stop. */
    for (int attempt = 0; attempt < 250 && !stopped; ++attempt) {
        int32_t rc = wmx3c_wait(dev, axis, 20);
        if (rc != WMX3C_WAIT_TIMEOUT) {
            if (failed(rc, "wmx3c_wait")) return 1;
            TRY(wmx3c_log_stop(dev));
            stopped = 1;
        }
        uint32_t count, overflow;
        do {
            TRY(wmx3c_log_read(dev, samples, 100, &count, &overflow));
            REQUIRE(!overflow && count <= 100);
            for (uint32_t i = 0; i < count; ++i) {
                REQUIRE(!total || samples[i].cycle == last_cycle + 1);
#ifdef WMX3C_TRACE_CSV
                const wmx3c_log_sample *s = &samples[i];
                fprintf(trace, "%lld,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d\n",
                       (long long)s->cycle, state.cycle_time_ms, s->command_position,
                       s->actual_position, s->command_velocity, s->actual_velocity,
                       (int)s->op_state, (int)s->detail_op_state);
#endif
                last_cycle = samples[i].cycle;
                ++total;
            }
            REQUIRE(total < 100000);
        } while (count);
    }
#ifdef WMX3C_TRACE_CSV
    REQUIRE(fclose(trace) == 0);
#endif
    REQUIRE(stopped && total > 0);
    TRY(wmx3c_log_close(dev));
    if (at_position(dev, start + 200)) return 1;
    printf("Relative +200: %u consecutive samples\n", total);
    return 0;
}

static int motion(wmx3c_device *dev)
{
    const wmx3c_profile profile = {1000, 10000, 10000};
    const wmx3c_profile reverse = {-200, 10000, 10000};
    wmx3c_axis_status s;
    TRY(wmx3c_clear_axis_alarm(dev, axis));
    TRY(wmx3c_clear_amp_alarm(dev, axis));
    TRY(wmx3c_set_servo(dev, axis, 1, timeout_ms));
    for (int i = 0; i < 200; ++i) {
        tick();
        TRY(wmx3c_get_axis_status(dev, axis, &s));
        if (s.servo_on && !s.amp_alarm) break;
    }
    REQUIRE(s.servo_on && !s.amp_alarm);
    TRY(wmx3c_home(dev, axis));
    TRY(wmx3c_wait(dev, axis, timeout_ms));
    for (int i = 0; i < 200; ++i) {
        tick();
        TRY(wmx3c_get_axis_status(dev, axis, &s));
        if (s.home_done && s.op_state == WMX3C_AXIS_IDLE) break;
    }
    REQUIRE(s.home_done && !s.home_error && s.op_state == WMX3C_AXIS_IDLE);
    const double start = s.command_position;
    printf("Home: %.3f\n", start);
    if (record_move(dev, &profile, start)) return 1;

    TRY(wmx3c_jog(dev, axis, &reverse));
    for (int i = 0; i < 100; ++i) {
        tick();
        TRY(wmx3c_get_axis_status(dev, axis, &s));
        if (s.command_velocity < 0) break;
    }
    REQUIRE(s.command_velocity < 0);
    TRY(wmx3c_stop(dev, axis));
    TRY(wmx3c_wait(dev, axis, timeout_ms));
    TRY(wmx3c_move_absolute(dev, axis, start, &profile));
    tick();
    TRY(wmx3c_pause(dev, axis));
    for (int i = 0; i < 200; ++i) {
        tick();
        TRY(wmx3c_get_axis_status(dev, axis, &s));
        if (s.motion_paused && s.command_velocity == 0) break;
    }
    REQUIRE(s.motion_paused && s.command_velocity == 0);
    TRY(wmx3c_resume(dev, axis));
    TRY(wmx3c_wait(dev, axis, timeout_ms));
    if (at_position(dev, start)) return 1;
    puts("Jog, stop, pause, resume and return: OK");
    return 0;
}

static int exercise(wmx3c_device *dev)
{
    const uint32_t axes[] = {1, 0};
    wmx3c_status status;
    wmx3c_axis_status states[2];
    TRY(wmx3c_get_status(dev, &status, axes, 2, states));
    REQUIRE(status.engine_state == WMX3C_ENGINE_COMMUNICATING && !status.emergency_stop);
    REQUIRE(!states[0].servo_on && states[0].op_state == WMX3C_AXIS_IDLE);
    uint8_t saved;
    TRY(wmx3c_read_output_byte(dev, 0, &saved));
    int result = digital_io(dev);
    result |= failed(wmx3c_write_output_byte(dev, 0, saved), "restore output");
    if (result) return result;
    result = motion(dev);
    if (result) {
        failed(wmx3c_stop(dev, axis), "stop after error");
        failed(wmx3c_wait(dev, axis, timeout_ms), "wait after error");
        failed(wmx3c_log_close(dev), "release log after error");
    }
    result |= failed(wmx3c_set_servo(dev, axis, 0, timeout_ms), "servo off");
    return result;
}

int main(int argc, char **argv)
{
    if (argc != 2) {
        fprintf(stderr, "Usage: %s SDK_DIR\n", argv[0]);
        return 2;
    }
    REQUIRE(wmx3c_abi_version() == WMX3C_ABI_VERSION);
    char text[WMX3C_ERROR_CAPACITY];
    TRY(wmx3c_error_message(WMX3C_WAIT_TIMEOUT, text, sizeof text));
    printf("ABI %u, wait timeout: %s\n", WMX3C_ABI_VERSION, text);
    wmx3c_device *dev = NULL;
    TRY(wmx3c_open(argv[1], 0, timeout_ms, &dev));
    wmx3c_status status;
    int result = failed(wmx3c_get_status(dev, &status, NULL, 0, NULL), "engine status");
    if (!result && status.engine_state == WMX3C_ENGINE_COMMUNICATING) {
        fprintf(stderr, "Simulation already communicating\n");
        result = 1;
    }
    if (!result) {
        result = failed(wmx3c_start_communication(dev, timeout_ms), "start communication");
        if (!result) result = exercise(dev);
        result |= failed(wmx3c_stop_communication(dev, timeout_ms), "stop communication");
    }
    result |= failed(wmx3c_close(dev), "close device");
    if (!result) puts("PASS");
    return result;
}
