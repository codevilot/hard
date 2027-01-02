// Process-local test double. No motors, sockets or device files.
#include "hard.h"
#include <stdlib.h>
#include <string.h>

static int connected, enabled;
static double angle;

uint32_t hard_abi(void) { return 1; }
int32_t hard_setup_v2(uint32_t ms, const char *events, const char *owner) {
    (void)events;
    (void)owner;
    return ms == 2500 ? 0 : 6;
}
int32_t bench_open(void) {
    if (getenv("BENCH_OPEN_FAIL")) return -2;
    connected = 1;
    enabled = getenv("BENCH_ALREADY_READY") != NULL;
    return 0;
}
int32_t bench_enable(void) {
    if (!connected || getenv("BENCH_DENY")) return -7;
    enabled = !getenv("BENCH_NO_ACK");
    return 0;
}
int32_t bench_disable(void) {
    if (getenv("BENCH_STUCK")) return -8;
    enabled = 0;
    return 0;
}
int32_t bench_cancel(void) { return getenv("BENCH_CANCEL_FAIL") ? -9 : 0; }
int32_t bench_close(void) {
    connected = 0;
    return getenv("BENCH_CLOSE_FAIL") ? -10 : 0;
}
int32_t hard_poll_v2(uint32_t age, hard_report *out) {
    if (!connected || age != 150) return 4;
    if (!enabled) return 10;
    if (angle != 0 && getenv("BENCH_HOT")) {
        out->count = 1;
        out->component = 7;
        out->faults[0] = (hard_fault){20, 7, 4};
        return 20;
    }
    out->position = angle;
    return 0;
}
int32_t hard_read_v1(const char *const *names, uint32_t n, double *out) {
    if (n != 1 || strcmp(names[0], "wrist")) return 6;
    out[0] = angle;
    return 0;
}
int32_t hard_move_v2(const char *joint, double expected, double target, uint32_t ms) {
    if (!connected || !enabled || strcmp(joint,"wrist") || expected != angle || ms != 2000)
        return 34;
    angle = target;
    return 0;
}
