#include "support.hpp"
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <unistd.h>

namespace {
wmx3c_device* device;
char message[256];
uint32_t ids[] = {1, 0};
wmx3c_axis_status axes[2];
wmx3c_log_sample samples[512];
uint32_t count, overflow;
long long total, previous;
timespec start;
}

const char* Sdk() { return std::getenv("WMX3_ROOT"); }
wmx3c_device** Out() { return &device; }
wmx3c_device* Handle() { return device; }
char* Message() { return message; }
uint32_t* Ids() { return ids; }
wmx3c_axis_status* Axes() { return axes; }
bool Ready() { return !axes[0].servo_on && !axes[0].op_state; }
wmx3c_log_sample* Samples() { return samples; }
uint32_t* Count() { return &count; }
uint32_t* Overflow() { return &overflow; }
void StartClock() { clock_gettime(CLOCK_MONOTONIC, &start); }
bool AcceptBatch() {
    timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (overflow || count > 512 || now.tv_sec - start.tv_sec >= 10) return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (total && samples[i].cycle != previous + 1) return false;
        previous = samples[i].cycle;
        ++total;
    }
    return true;
}
bool Empty() { return count == 0; }
int Report(int code) {
    if (code || !total) {
        std::fprintf(stderr, "Failure %d, samples %lld\n", code, total);
        return 1;
    }
    std::printf("%lld consecutive samples, PASS\n", total);
    return 0;
}
void Sleep() { usleep(5000); }
