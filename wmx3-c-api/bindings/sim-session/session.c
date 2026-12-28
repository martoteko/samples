#define _POSIX_C_SOURCE 200809L
#include "session.h"
#include "wmx3c.h"
#include <math.h>
#include <stdlib.h>
#include <time.h>

static wmx3c_device *device;
static int communication, servo, recording, log_open, restore, moving, idle, ready;
static uint8_t saved;
static double origin, target;
static int64_t previous;
static int seen;
static const wmx3c_profile speed = {1000, 10000, 10000};
static const wmx3c_profile jog = {-200, 10000, 10000};

static int error(int code) { return code > 0 ? -code : code; }
#define TRY(call) do { int rc = (call); if (rc) return error(rc); } while (0)
#define REQUIRE(test) do { if (!(test)) return -1000; } while (0)

static void delay(void) {
    struct timespec t = {0, 5000000};
    nanosleep(&t, NULL);
}

enum phase { ON, HOME, POSITION, JOG, PAUSED };
static int observe(enum phase phase) {
    for (int i = 0; i < 200; ++i) {
        wmx3c_axis_status s;
        TRY(wmx3c_get_axis_status(device, 1, &s));
        REQUIRE(!s.amp_alarm);
        switch (phase) {
        case ON: if (s.servo_on) return 0; break;
        case HOME:
            if (s.home_done && !s.op_state) {
                REQUIRE(!s.home_error);
                origin = s.command_position;
                return 0;
            }
            break;
        case POSITION:
            if (!s.op_state && fabs(s.command_position - target) < 1e-6) return 0;
            break;
        case JOG: if (s.command_velocity < 0) return 0; break;
        case PAUSED: if (s.motion_paused && !s.command_velocity) return 0; break;
        }
        delay();
    }
    return -1000;
}

static int check_io(void) {
    uint8_t bit, byte;
    TRY(wmx3c_read_input_bit(device, 0, 0, &bit));
    TRY(wmx3c_read_input_byte(device, 0, &byte));
    REQUIRE(bit == (byte & 1));
    TRY(wmx3c_read_output_byte(device, 0, &saved));
    restore = 1;
    TRY(wmx3c_write_output_byte(device, 0, 0x40));
    TRY(wmx3c_write_output_bit(device, 0, 2, 1));
    for (int i = 0; i < 200; ++i) {
        TRY(wmx3c_read_output_bit(device, 0, 2, &bit));
        TRY(wmx3c_read_output_byte(device, 0, &byte));
        if (bit && byte == 0x44) {
            TRY(wmx3c_write_output_byte(device, 0, saved));
            restore = 0;
            return 0;
        }
        delay();
    }
    return -1000;
}

int sim_open(void) {
    char msg[256];
    const char *root = getenv("WMX3_ROOT");
    REQUIRE(!device && root && *root && wmx3c_abi_version() == 1);
    TRY(wmx3c_error_message(65616, msg, sizeof msg));
    TRY(wmx3c_open(root, 0, 10000, &device));
    return 0;
}

int sim_prepare(void) {
    REQUIRE(device && !communication);
    wmx3c_status status;
    wmx3c_axis_status axes[2];
    uint32_t ids[] = {1, 0};
    TRY(wmx3c_get_status(device, &status, NULL, 0, NULL));
    REQUIRE(status.engine_state != 2);
    communication = 1;
    TRY(wmx3c_start_communication(device, 10000));
    TRY(wmx3c_get_status(device, &status, ids, 2, axes));
    REQUIRE(status.engine_state == 2 && !status.emergency_stop &&
            !axes[0].servo_on && !axes[0].op_state);
    TRY(check_io());
    TRY(wmx3c_clear_axis_alarm(device, 1));
    TRY(wmx3c_clear_amp_alarm(device, 1));
    servo = 1;
    TRY(wmx3c_set_servo(device, 1, 1, 5000));
    TRY(observe(ON));
    TRY(wmx3c_home(device, 1));
    TRY(wmx3c_wait(device, 1, 10000));
    TRY(observe(HOME));
    ready = 1;
    return 0;
}

int sim_record(void) {
    REQUIRE(ready && !log_open);
    TRY(wmx3c_log_start(device, 0, 1));
    log_open = recording = 1;
    seen = 0;
    return 0;
}

int sim_relative(double distance) {
    REQUIRE(recording && !moving && isfinite(distance) && distance > 0 && distance <= 200);
    target = origin + distance;
    TRY(wmx3c_move_relative(device, 1, distance, &speed));
    moving = 1;
    return 0;
}

int sim_poll(int ms) {
    REQUIRE(moving && recording && ms > 0 && ms <= 10000);
    int rc = wmx3c_wait(device, 1, ms);
    if (rc == 65616) return 1;
    if (rc) return error(rc);
    idle = 1;
    return 0;
}

int sim_stop_log(void) {
    REQUIRE(idle && recording);
    TRY(wmx3c_log_stop(device));
    recording = 0;
    return 0;
}

int sim_drain(void) {
    REQUIRE(log_open);
    wmx3c_log_sample rows[512];
    uint32_t n, overflow;
    TRY(wmx3c_log_read(device, rows, 512, &n, &overflow));
    REQUIRE(!overflow && n <= 512);
    for (uint32_t i = 0; i < n; ++i) {
        REQUIRE(!seen || rows[i].cycle == previous + 1);
        previous = rows[i].cycle;
        seen = 1;
    }
    return (int)n;
}

int sim_return_home(void) {
    REQUIRE(log_open && !recording && seen && idle);
    TRY(wmx3c_log_close(device));
    log_open = 0;
    ready = 0;
    TRY(observe(POSITION));
    TRY(wmx3c_jog(device, 1, &jog));
    TRY(observe(JOG));
    TRY(wmx3c_stop(device, 1));
    TRY(wmx3c_wait(device, 1, 10000));
    target = origin;
    TRY(wmx3c_move_absolute(device, 1, target, &speed));
    delay();
    TRY(wmx3c_pause(device, 1));
    TRY(observe(PAUSED));
    TRY(wmx3c_resume(device, 1));
    TRY(wmx3c_wait(device, 1, 10000));
    return observe(POSITION);
}

// Preserve the first failure while attempting every remaining cleanup.
#define CLEAN(call) do { int rc = (call); if (!first) first = error(rc); } while (0)
int sim_close(void) {
    if (!device) return 0;
    int first = 0;
    if (recording) CLEAN(wmx3c_log_stop(device));
    if (log_open) CLEAN(wmx3c_log_close(device));
    if (servo) {
        CLEAN(wmx3c_stop(device, 1));
        CLEAN(wmx3c_wait(device, 1, 5000));
        CLEAN(wmx3c_set_servo(device, 1, 0, 5000));
    }
    if (restore) CLEAN(wmx3c_write_output_byte(device, 0, saved));
    if (communication) CLEAN(wmx3c_stop_communication(device, 10000));
    CLEAN(wmx3c_close(device));
    device = NULL;
    ready = communication = recording = log_open = servo = restore = moving = idle = 0;
    return first;
}
