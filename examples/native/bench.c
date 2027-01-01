#include "hard.h"
#include <string.h>

static double wrist = 0.125;

uint32_t hard_abi(void) { return 1; }

int32_t hard_read_v1(const char *const *names, uint32_t count, double *out) {
    /* Synthetic data only. A real adapter would read the vendor SDK here. */
    for (uint32_t i = 0; i < count; ++i) {
        if (!strcmp(names[i], "axis_1")) out[i] = 0.25;
        else if (!strcmp(names[i], "axis_2")) out[i] = -0.5;
        else if (!strcmp(names[i], "wrist")) out[i] = wrist;
        else return -1;
    }
    return 0;
}

/* Process-local simulation. No I/O or elapsed wall time. */
int32_t hard_move_v1(const char *name, double expected, double target, uint32_t duration_ms) {
    if (strcmp(name, "wrist") || expected != wrist || !duration_ms) return -1;
    for (uint32_t i = 1; i <= duration_ms; ++i) {
        double t = (double)i / duration_ms;
        wrist = expected + (target - expected) * t * t * (3 - 2 * t);
    }
    return 0;
}
