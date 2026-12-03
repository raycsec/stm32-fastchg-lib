/**
 * @file time_util.h
 * @brief Wraparound-safe 32-bit unsigned millisecond/microsecond timer utilities.
 */
#ifndef FASTCHG_INTERNAL_TIME_UTIL_H
#define FASTCHG_INTERNAL_TIME_UTIL_H

#include <stdint.h>
#include <stdbool.h>
#include "compiler_opt.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FASTCHG_WAIT_FOREVER_MS  0xFFFFFFFFu

/**
 * @brief Returns true if (now - start) >= duration_ms using modulo-2^32 arithmetic.
 */
FASTCHG_INLINE bool fastchg_time_elapsed(uint32_t now, uint32_t start, uint32_t duration)
{
    return (uint32_t)(now - start) >= duration;
}

/**
 * @brief Returns remaining ticks before deadline (0 if already expired).
 */
FASTCHG_INLINE uint32_t fastchg_time_remaining(uint32_t now, uint32_t start, uint32_t duration)
{
    uint32_t elapsed = (uint32_t)(now - start);
    return (elapsed >= duration) ? 0u : (uint32_t)(duration - elapsed);
}

/**
 * @brief Minimum of two wakeup intervals (for tickless scheduler aggregation).
 */
FASTCHG_INLINE uint32_t fastchg_wakeup_min(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_INTERNAL_TIME_UTIL_H */
