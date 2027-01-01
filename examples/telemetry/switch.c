// Memory-only SDK fixture. No HARD exports and no access to hardware.
#include <stdint.h>
#include <stdlib.h>

static int connected;
static int32_t mode = 4;

int32_t sdk_open(void) { connected = 1; return 0; }
int32_t sdk_enable(void) {
    if (getenv("DENY")) return -7;
    if (!getenv("NO_ACK")) mode = 8;
    return 0;
}
int32_t sdk_disable(void) { mode = 4; return 0; }
int32_t sdk_cancel(void) { return 0; }
int32_t sdk_close(void) { connected = 0; return 0; }
int32_t sdk_angle(uint32_t id, double *out) {
    if (!connected || id != 7) return -5;
    *out = 30;
    return 0;
}
int32_t sdk_status(uint32_t id, int32_t *state, uint32_t *age_ms) {
    if (!connected || id != 7) return -5;
    *state = getenv("UNKNOWN") ? 99 : mode;
    *age_ms = getenv("STALE") ? 999 : 2;
    return 0;
}
