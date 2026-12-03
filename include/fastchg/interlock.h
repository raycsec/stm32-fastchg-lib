/**
 * @file interlock.h
 * @brief Electrical & protocol safety interlocks and strict-aliasing-safe
 *        64-byte union protocol arena (`fastchg_vendor_arena_t`).
 */
#ifndef FASTCHG_INTERLOCK_H
#define FASTCHG_INTERLOCK_H

#include <stdint.h>
#include <stdbool.h>
#include "types.h"
#include "vendor_ctx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FASTCHG_LOCK_NONE            0x00000000UL
#define FASTCHG_LOCK_PD_EXPLICIT     (1UL << 0)
#define FASTCHG_LOCK_DPDM_HV_ACTIVE  (1UL << 1)
#define FASTCHG_LOCK_DIRECT_CHARGE   (1UL << 2)
#define FASTCHG_LOCK_OVP_FAULT       (1UL << 3)
#define FASTCHG_LOCK_OCP_FAULT       (1UL << 4)
#define FASTCHG_LOCK_OTP_SHUTDOWN    (1UL << 5)
#define FASTCHG_LOCK_HARD_RESET      (1UL << 6)
#define FASTCHG_LOCK_PR_SWAP_BUSY    (1UL << 7)
#define FASTCHG_LOCK_SHARED_5V       (1UL << 8)
#define FASTCHG_LOCK_LOOPBACK        (1UL << 9)
#define FASTCHG_LOCK_SINK_TX_NG      (1UL << 10)
#define FASTCHG_LOCK_VBUS_NOT_SAFE0V (1UL << 11)

#define FASTCHG_LOCK_FAULT_MASK \
    (FASTCHG_LOCK_OVP_FAULT | FASTCHG_LOCK_OCP_FAULT | \
     FASTCHG_LOCK_OTP_SHUTDOWN | FASTCHG_LOCK_LOOPBACK)

typedef enum {
    FASTCHG_ARENA_FREE   = 0,
    FASTCHG_ARENA_DPDM   = 1,
    FASTCHG_ARENA_UFCS   = 2,
    FASTCHG_ARENA_XIAOMI = 3,
    FASTCHG_ARENA_VOOC   = 4,
    FASTCHG_ARENA_VIVO   = 5,
    FASTCHG_ARENA_SCP    = 6,
    FASTCHG_ARENA_MOTO   = 7
} fastchg_arena_owner_t;

/**
 * @brief ISO C99 Sec 6.5.2.3 compliant union arena (<= 64 B on 32-bit & 64-bit).
 */
typedef union {
    uint64_t            align_u64[8];
    uint32_t            words[16];
    uint8_t             bytes[64];
    vendor_xiaomi_ctx_t xiaomi;
    vendor_vooc_ctx_t   vooc;
    vendor_vivo_ctx_t   vivo;
    vendor_scp_ctx_t    scp;
    vendor_moto_ctx_t   moto;
} fastchg_vendor_arena_t;

FASTCHG_STATIC_ASSERT(sizeof(fastchg_vendor_arena_t) <= 64u,
                      vendor_arena_fits_64_bytes);

typedef struct {
    uint32_t              lock_bits;
    fastchg_arena_owner_t arena_owner;
    uint8_t               fault_retry_count;
    uint16_t              ovp_limit_mv;
    uint16_t              ocp_limit_ma;
    int16_t               otp_warn_deci_c;
    int16_t               otp_crit_deci_c;
    int16_t               otp_hyst_deci_c;
} fastchg_interlock_t;

void fastchg_interlock_init(fastchg_interlock_t *il);
void fastchg_interlock_reset_attach(fastchg_interlock_t *il);

void fastchg_interlock_set(fastchg_interlock_t *il, uint32_t mask);
void fastchg_interlock_clear(fastchg_interlock_t *il, uint32_t mask);
bool fastchg_interlock_has(const fastchg_interlock_t *il, uint32_t mask);

bool fastchg_interlock_acquire_arena(fastchg_interlock_t *il,
                                     fastchg_vendor_arena_t *arena,
                                     fastchg_arena_owner_t owner);
void fastchg_interlock_release_arena(fastchg_interlock_t *il,
                                     fastchg_vendor_arena_t *arena,
                                     fastchg_arena_owner_t owner);

fastchg_status_t fastchg_interlock_check_request(const fastchg_interlock_t *il,
                                                 const fastchg_cable_info_t *cable,
                                                 fastchg_proto_t proto,
                                                 uint32_t req_mv,
                                                 uint32_t req_ma);

uint32_t fastchg_interlock_poll_protection(fastchg_interlock_t *il,
                                           uint32_t target_mv,
                                           uint32_t target_ma,
                                           uint32_t measured_mv,
                                           int32_t  measured_ma,
                                           int16_t  temp_deci_c);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_INTERLOCK_H */
