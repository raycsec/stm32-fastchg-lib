/**
 * @file compiler_opt.h
 * @brief Zero-overhead ISO C99 compiler intrinsics, unaligned-safe endianness
 *        primitives, and Cortex-M7 / Cortex-M55 SCB D-Cache maintenance across
 *        GCC, Clang/ARM Compiler 6, IAR EWARM (`__ICCARM__`), and Keil ARMCC v5 (`__CC_ARM`).
 */
#ifndef FASTCHG_COMPILER_OPT_H
#define FASTCHG_COMPILER_OPT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fastchg/config.h"

#if defined(__ICCARM__)
#  include <intrinsics.h>
#endif

#ifndef FASTCHG_UNUSED
#  define FASTCHG_UNUSED(x)   ((void)(x))
#endif

#if defined(__GNUC__) || defined(__clang__)
#  define FASTCHG_INLINE      static inline __attribute__((always_inline))
#  define FASTCHG_LIKELY(x)   __builtin_expect(!!(x), 1)
#  define FASTCHG_UNLIKELY(x) __builtin_expect(!!(x), 0)
#  define FASTCHG_ALIGN4      __attribute__((aligned(4)))
#  define FASTCHG_ALIGN32     __attribute__((aligned(32)))
#  define FASTCHG_WEAK        __attribute__((weak))
#elif defined(__CC_ARM)
#  define FASTCHG_INLINE      static __forceinline
#  define FASTCHG_LIKELY(x)   (x)
#  define FASTCHG_UNLIKELY(x) (x)
#  define FASTCHG_ALIGN4      __attribute__((aligned(4)))
#  define FASTCHG_ALIGN32     __attribute__((aligned(32)))
#  define FASTCHG_WEAK        __weak
#elif defined(__ICCARM__)
#  define FASTCHG_INLINE      _Pragma("inline=forced") static inline
#  define FASTCHG_LIKELY(x)   (x)
#  define FASTCHG_UNLIKELY(x) (x)
#  if (__VER__ >= 7080000)
#    define FASTCHG_ALIGN4    __attribute__((aligned(4)))
#    define FASTCHG_ALIGN32   __attribute__((aligned(32)))
#  else
#    define FASTCHG_ALIGN4    _Pragma("data_alignment=4")
#    define FASTCHG_ALIGN32   _Pragma("data_alignment=32")
#  endif
#  define FASTCHG_WEAK        __weak
#else
#  define FASTCHG_INLINE      static inline
#  define FASTCHG_LIKELY(x)   (x)
#  define FASTCHG_UNLIKELY(x) (x)
#  define FASTCHG_ALIGN4
#  define FASTCHG_ALIGN32
#  define FASTCHG_WEAK
#endif

#if (defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8_1M_MAIN__) || \
     defined(__ARM7EM__) || defined(__ARM8M_MAINLINE__) || \
     defined(__ARM8EM_MAINLINE__) || defined(__TARGET_ARCH_7E_M))
#  define FASTCHG_ARCH_HAS_SCB_DCACHE  1
#else
#  define FASTCHG_ARCH_HAS_SCB_DCACHE  0
#endif

FASTCHG_INLINE uint16_t fastchg_get_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

FASTCHG_INLINE uint32_t fastchg_get_le32(const uint8_t *p)
{
    return ((uint32_t)p[0])             |
           ((uint32_t)p[1] << 8)        |
           ((uint32_t)p[2] << 16)       |
           ((uint32_t)p[3] << 24);
}

FASTCHG_INLINE uint16_t fastchg_get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

FASTCHG_INLINE uint32_t fastchg_get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24)       |
           ((uint32_t)p[1] << 16)       |
           ((uint32_t)p[2] << 8)        |
           ((uint32_t)p[3]);
}

FASTCHG_INLINE void fastchg_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

FASTCHG_INLINE void fastchg_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

FASTCHG_INLINE void fastchg_put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFu);
    p[1] = (uint8_t)(v & 0xFFu);
}

FASTCHG_INLINE void fastchg_put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFu);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

FASTCHG_INLINE uint32_t fastchg_rotr32(uint32_t x, unsigned n)
{
    return (x >> (n & 31u)) | (x << ((32u - (n & 31u)) & 31u));
}

FASTCHG_INLINE uint32_t fastchg_bitrev32(uint32_t x)
{
#if (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__) || \
     defined(__ARM_ARCH_8M_MAIN__) || defined(__ARM_ARCH_8_1M_MAIN__))
    uint32_t out;
    __asm__ ("rbit %0, %1" : "=r"(out) : "r"(x));
    return out;
#elif defined(__CC_ARM) && (defined(__TARGET_ARCH_7_M) || defined(__TARGET_ARCH_7E_M))
    return __rbit(x);
#elif defined(__ICCARM__) && (defined(__ARM7M__) || defined(__ARM7EM__) || \
      defined(__ARM8M_MAINLINE__) || defined(__ARM8EM_MAINLINE__))
    return __RBIT(x);
#else
    x = ((x >> 1) & 0x55555555UL) | ((x & 0x55555555UL) << 1);
    x = ((x >> 2) & 0x33333333UL) | ((x & 0x33333333UL) << 2);
    x = ((x >> 4) & 0x0F0F0F0FUL) | ((x & 0x0F0F0F0FUL) << 4);
    x = ((x >> 8) & 0x00FF00FFUL) | ((x & 0x00FF00FFUL) << 8);
    return (x >> 16) | (x << 16);
#endif
}

FASTCHG_INLINE void fastchg_dsb(void)
{
#if (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__ARM_ARCH_6M__) || defined(__ARM_ARCH_7M__) || \
     defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8M_MAIN__) || \
     defined(__ARM_ARCH_8_1M_MAIN__))
    __asm__ volatile ("dsb 0xF" ::: "memory");
#elif defined(__CC_ARM)
    __dsb(0xFu);
#elif defined(__ICCARM__)
    __DSB();
#endif
}

FASTCHG_INLINE void fastchg_isb(void)
{
#if (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__ARM_ARCH_6M__) || defined(__ARM_ARCH_7M__) || \
     defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8M_MAIN__) || \
     defined(__ARM_ARCH_8_1M_MAIN__))
    __asm__ volatile ("isb 0xF" ::: "memory");
#elif defined(__CC_ARM)
    __isb(0xFu);
#elif defined(__ICCARM__)
    __ISB();
#endif
}

/* Cortex-M7 (STM32H7RS) & Cortex-M55 (STM32N6) Architectural SCB D-Cache Maintenance:
 * SCB->CCR = 0xE000ED14 (bit 16 = DC), DCCMVAC = 0xE000EF68, DCIMVAC = 0xE000EF5C */
FASTCHG_INLINE void fastchg_dcache_clean_by_addr(const void *addr, size_t dsize)
{
#if FASTCHG_ARCH_HAS_SCB_DCACHE
    volatile uint32_t *const scb_ccr     = (volatile uint32_t *)0xE000ED14UL;
    volatile uint32_t *const scb_dccmvac = (volatile uint32_t *)0xE000EF68UL;
    if (addr == NULL || dsize == 0u || ((*scb_ccr) & (1UL << 16)) == 0u) {
        return;
    }
    {
        uintptr_t cur = ((uintptr_t)addr) & ~(uintptr_t)31u;
        uintptr_t end = ((uintptr_t)addr) + dsize;
        fastchg_dsb();
        while (cur < end) {
            *scb_dccmvac = (uint32_t)cur;
            cur += 32u;
        }
        fastchg_dsb();
        fastchg_isb();
    }
#else
    FASTCHG_UNUSED(addr);
    FASTCHG_UNUSED(dsize);
#endif
}

FASTCHG_INLINE void fastchg_dcache_invalidate_by_addr(void *addr, size_t dsize)
{
#if FASTCHG_ARCH_HAS_SCB_DCACHE
    volatile uint32_t *const scb_ccr     = (volatile uint32_t *)0xE000ED14UL;
    volatile uint32_t *const scb_dcimvac = (volatile uint32_t *)0xE000EF5CUL;
    if (addr == NULL || dsize == 0u || ((*scb_ccr) & (1UL << 16)) == 0u) {
        return;
    }
    {
        uintptr_t cur = ((uintptr_t)addr) & ~(uintptr_t)31u;
        uintptr_t end = ((uintptr_t)addr) + dsize;
        fastchg_dsb();
        while (cur < end) {
            *scb_dcimvac = (uint32_t)cur;
            cur += 32u;
        }
        fastchg_dsb();
        fastchg_isb();
    }
#else
    FASTCHG_UNUSED(addr);
    FASTCHG_UNUSED(dsize);
#endif
}

#endif /* FASTCHG_COMPILER_OPT_H */
