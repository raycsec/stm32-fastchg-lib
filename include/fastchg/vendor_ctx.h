/**
 * @file vendor_ctx.h
 * @brief Pure-scalar proprietary protocol state structures included directly
 *        as union members of `fastchg_vendor_arena_t` (eliminates ISO C99
 *        Sec 6.5p7 strict-aliasing violations while keeping total arena <= 64 B).
 */
#ifndef FASTCHG_VENDOR_CTX_H
#define FASTCHG_VENDOR_CTX_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t timer_ms;
    uint32_t hb_timer_ms;
    uint16_t max_mv;
    uint16_t max_ma;
    uint8_t  phase;
    uint8_t  role;
    uint8_t  tier_watts;
    bool     unlocked;
    uint8_t  nonce[8];
    uint8_t  expected_mac[8];
} vendor_xiaomi_ctx_t;

typedef struct {
    uint32_t timer_ms;
    uint16_t tier_watts;
    uint16_t target_mv;
    uint16_t target_ma;
    uint8_t  phase;
    uint8_t  role;
    uint8_t  transport;
    uint8_t  cell_arch;
    uint8_t  auth_frame_step;
    bool     auth_ok;
    uint8_t  challenge[8];
} vendor_vooc_ctx_t;

typedef struct {
    uint32_t timer_ms;
    uint16_t tier_decawatt;
    uint16_t target_mv;
    uint16_t target_ma;
    uint8_t  phase;
    uint8_t  role;
    uint8_t  transport;
    uint8_t  auth_ok;
    uint8_t  nonce[8];
} vendor_vivo_ctx_t;

typedef struct {
    uint32_t timer_ms;
    uint16_t tier_watts;
    uint16_t set_mv;
    uint16_t set_ma;
    uint16_t applied_mv;
    uint16_t cable_mohm;
    uint8_t  phase;
    uint8_t  role;
    uint8_t  transport;
    uint8_t  is_hv_scp;
    uint8_t  adp_temp_c;
    uint8_t  auth_ok;
    uint8_t  nonce[8];
} vendor_scp_ctx_t;

typedef struct {
    uint32_t timer_ms;
    uint16_t max_mv;
    uint16_t max_ma;
    uint8_t  phase;
    uint8_t  role;
    uint8_t  tier_watts;
    uint8_t  auth_ok;
    uint8_t  reneg_pending;
    uint8_t  nonce[8];
    uint8_t  mac[8];
} vendor_moto_ctx_t;

FASTCHG_STATIC_ASSERT(sizeof(vendor_xiaomi_ctx_t) <= 64u, xiaomi_ctx_fits_64b);
FASTCHG_STATIC_ASSERT(sizeof(vendor_vooc_ctx_t)   <= 64u, vooc_ctx_fits_64b);
FASTCHG_STATIC_ASSERT(sizeof(vendor_vivo_ctx_t)   <= 64u, vivo_ctx_fits_64b);
FASTCHG_STATIC_ASSERT(sizeof(vendor_scp_ctx_t)    <= 64u, scp_ctx_fits_64b);
FASTCHG_STATIC_ASSERT(sizeof(vendor_moto_ctx_t)   <= 64u, moto_ctx_fits_64b);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_VENDOR_CTX_H */
