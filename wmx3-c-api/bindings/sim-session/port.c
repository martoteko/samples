#define _POSIX_C_SOURCE 200809L
#include "session.h"
#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>

static int dispatch(const char *line) {
    double distance;
    char extra;
    if (!strcmp(line, "open")) return sim_open();
    if (!strcmp(line, "prepare")) return sim_prepare();
    if (!strcmp(line, "record")) return sim_record();
    if (sscanf(line, "relative %lf%c", &distance, &extra) == 1)
        return sim_relative(distance);
    if (!strcmp(line, "poll")) return sim_poll(20);
    if (!strcmp(line, "drain")) return sim_drain();
    if (!strcmp(line, "stop_log")) return sim_stop_log();
    if (!strcmp(line, "return_home")) return sim_return_home();
    if (!strcmp(line, "close")) return sim_close();
    return -1000;
}

int main(void) {
    // Keep native SDK diagnostics out of the line protocol.
    FILE *reply = fdopen(dup(STDOUT_FILENO), "w");
    if (!reply || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;
    signal(SIGPIPE, SIG_IGN);
    char line[128];
    while (fgets(line, sizeof line, stdin)) {
        char *end = strchr(line, '\n');
        if (!end) break;
        *end = 0;
        int rc = dispatch(line);
        if (fprintf(reply, "%d\n", rc) < 0 || fflush(reply)) break;
        if (!strcmp(line, "close")) return rc != 0;
    }
    return sim_close() != 0;
}
