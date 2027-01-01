// In-memory C SDK. No ROS, HARD headers, device files or background threads.
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
struct motor { int32_t mode; };
struct status { int32_t mode; uint32_t age_ms; };
static void log_call(const char *op) {
    const char *path = getenv("BENCH_TRACE");
    if (!path) return;
    FILE *f = fopen(path, "a");
    if (f) { fprintf(f, "%s\n",op); fclose(f); }
}
int32_t sdk_open(void **out) {
    log_call("open");
    if (getenv("BENCH_NULL")) return 0;
    struct motor *m = malloc(sizeof *m);
    if (!m) return -1;
    m->mode = 4;
    *out = m;
    return 0;
}
int32_t sdk_enable(void *p) {
    log_call("enable");
    if (getenv("BENCH_DENY")) return -7;
    ((struct motor *)p)->mode = 8;
    return 0;
}
int32_t sdk_disable(void *p) {
    log_call("disable");
    ((struct motor *)p)->mode = 4;
    return 0;
}
int32_t sdk_cancel(void *p) { log_call("cancel"); return p ? 0 : -1; }
int32_t sdk_close(void *p) { log_call("close"); free(p); return 0; }
int32_t sdk_angle(void *p, uint32_t id, void (*callback)(void *,double), void *ctx) {
    if (!p || id != 7) return -2;
    if (!getenv("BENCH_MISSING")) callback(ctx, 30.);
    if (getenv("BENCH_DUPLICATE")) callback(ctx, 60.);
    return 0;
}
int32_t sdk_status(void *p, uint32_t id, struct status *out) {
    if (!p || id != 7) return -3;
    out->mode = ((struct motor *)p)->mode;
    out->age_ms = getenv("BENCH_STALE") ? 1000 : 1;
    return 0;
}
