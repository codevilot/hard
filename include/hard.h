#ifndef HARD_H
#define HARD_H
#include <stdint.h>
/* Optional native lifecycle symbols declared by hook OP SYMBOL.
 * No arguments, zero on confirmed success. See docs/lifecycle.md. */
typedef int32_t (*hard_lifecycle_hook)(void);
#ifdef __cplusplus
extern "C" {
#endif

/* Return 1 for this ABI. */
uint32_t hard_abi(void);

/* Write count finite angles (radians), in names order. Return zero on success.
 * All pointers are borrowed for this call. Never retain or free them.
 * No exception may cross this boundary. Finish cleanup before returning. */
int32_t hard_read_v1(const char *const *names, uint32_t count, double *out);

/* Optional synchronous cubic move. Compare expected with fresh feedback before
 * starting. Enforce device interlocks and an independent watchdog. */
int32_t hard_move_v1(const char *name, double expected, double target, uint32_t duration_ms);

/* Supervised session ABI. Pointers are borrowed for the call only. All functions
 * run on a single worker thread. See docs/session-v2.md for status codes. */
typedef struct {
    int32_t signal, component, raw;
} hard_fault;
typedef struct {
    double position;
    uint32_t count;
    int32_t component;
    hard_fault faults[64];
} hard_report;
int32_t hard_setup_v2(uint32_t startup_ms, const char *fault_topic, const char *supervisor);
int32_t hard_poll_v2(uint32_t max_age_ms, hard_report *report);
/* Optional action provider. Poll the borrowed callback during dispatch.
 * Return 32 only after verified stationary cancellation, 33 on uncertainty. */
int32_t hard_move_v3(const char *name, double expected, double target, uint32_t duration_ms,
                     int32_t (*interrupt_requested)(void));
int32_t hard_move_v2(const char *name, double expected, double target, uint32_t duration_ms);
#ifdef __cplusplus
}
#endif
#endif
