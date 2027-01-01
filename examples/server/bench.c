// Simulated device only. A real provider must supervise motion independently.
#define _POSIX_C_SOURCE 200809L
#include "../lifecycle/bench.c"
#include <time.h>

int32_t hard_move_v3(const char *joint, double expected, double target, uint32_t ms,
                     int32_t (*interrupt_requested)(void)) {
    if (!enabled || !connected || expected != angle || strcmp(joint, "wrist"))
        return 34;
    const struct timespec tick = {0, 1000000};
    for (uint32_t i = 0; i < ms; ++i) {
        if (interrupt_requested()) return bench_cancel() == 0 ? 32 : 33;
        nanosleep(&tick, NULL);
        double t = (double)(i + 1) / ms;
        angle = expected + (target - expected) * t * t * (3 - 2 * t);
    }
    return 0;
}
