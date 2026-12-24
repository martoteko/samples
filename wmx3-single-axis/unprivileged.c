// Lets the WMX3 Simulation engine run without root. Loaded with LD_PRELOAD by run-unprivileged.sh.
// 1. Files that WMX3 keeps in /usr/local/share/.shm go to $WMX3_SHM_DIR.
// 2. Threads keep the normal priority, because SCHED_FIFO needs CAP_SYS_NICE.
// For recording simulations only: do not use it with real hardware or to judge real-time behavior.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ipc.h>
#include <sys/stat.h>
#include <unistd.h>

#define REAL(name) ((__typeof__(&name))dlsym(RTLD_NEXT, #name))

static const char* redirect(const char* path, char* buffer, size_t size) {
    static const char from[] = "/usr/local/share/.shm";
    const char* to = getenv("WMX3_SHM_DIR");
    const size_t n = sizeof(from) - 1;
    if (!path || !to || strncmp(path, from, n) != 0 || (path[n] != '\0' && path[n] != '/')) return path;
    return snprintf(buffer, size, "%s%s", to, path + n) < (int)size ? buffer : path;
}
#define PATH(path) char buffer[4096]; path = redirect(path, buffer, sizeof buffer)

int access(const char* path, int mode) { PATH(path); return REAL(access)(path, mode); }
int mkdir(const char* path, mode_t mode) { PATH(path); return REAL(mkdir)(path, mode); }
int remove(const char* path) { PATH(path); return REAL(remove)(path); }
int stat(const char* restrict path, struct stat* restrict s) { PATH(path); return REAL(stat)(path, s); }
FILE* fopen(const char* restrict path, const char* restrict mode) { PATH(path); return REAL(fopen)(path, mode); }
key_t ftok(const char* path, int id) { PATH(path); return REAL(ftok)(path, id); }
int open(const char* path, int flags, ...) {
    mode_t mode = 0;
    if (flags & (O_CREAT | __O_TMPFILE)) {
        va_list arguments;
        va_start(arguments, flags);
        mode = va_arg(arguments, mode_t);
        va_end(arguments);
    }
    PATH(path);
    return REAL(open)(path, flags, mode);
}

int pthread_attr_setinheritsched(pthread_attr_t* a, int inherit) {
    (void)inherit;
    return REAL(pthread_attr_setinheritsched)(a, PTHREAD_INHERIT_SCHED);
}
int pthread_attr_setschedpolicy(pthread_attr_t* a, int policy) { (void)a; (void)policy; return 0; }
int pthread_attr_setschedparam(pthread_attr_t* restrict a, const struct sched_param* restrict p) { (void)a; (void)p; return 0; }
int pthread_setschedparam(pthread_t t, int policy, const struct sched_param* p) { (void)t; (void)policy; (void)p; return 0; }
