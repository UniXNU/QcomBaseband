/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * 64-bit monotonic millisecond control-context admission contract.
 * Replaces 32-bit deadline checks so unbounded recovery sessions (deadline_ms == 0
 * or deadline_ms > UINT32_MAX) never fail admission or wrap at 49.7 days.
 */
#ifndef QCOM_CONTROL_CONTEXT_H
#define QCOM_CONTROL_CONTEXT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct QcomControlContext {
    uint64_t epoch;
    uint64_t deadline_ms; /* 0 means no expiration (unbounded session) */
    uint32_t admitted;
} QcomControlContext;

static inline int qcom_control_context_ready(QcomControlContext c, uint64_t now_ms)
{
    if (!c.epoch || c.admitted != 1u) return 0;
    if (c.deadline_ms != 0 && now_ms >= c.deadline_ms) return 0;
    return 1;
}

static inline uint64_t qcom_control_context_deadline_ms(uint64_t now_ms, uint64_t duration_ms)
{
    if (!duration_ms) return 0;
    if (UINT64_MAX - now_ms < duration_ms) return UINT64_MAX;
    return now_ms + duration_ms;
}

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CONTROL_CONTEXT_H */
