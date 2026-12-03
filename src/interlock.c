/**
 * @file interlock.c
 * @brief Electrical & protocol safety interlock engine + 64-byte arena guard.
 */
#include "fastchg/interlock.h"
#include "fastchg/crypto.h"

static bool proto_is_legacy_dpdm_hv(fastchg_proto_t proto)
{
    switch (proto) {
    case FASTCHG_PROTO_QC20_A:
    case FASTCHG_PROTO_QC20_B:
    case FASTCHG_PROTO_QC30:
    case FASTCHG_PROTO_QC3_PLUS:
    case FASTCHG_PROTO_AFC:
    case FASTCHG_PROTO_FCP:
    case FASTCHG_PROTO_PE_PLUS_11:
    case FASTCHG_PROTO_PE_PLUS_20:
        return true;
    default:
        return false;
    }
}

void fastchg_interlock_init(fastchg_interlock_t *il)
{
    if (il == NULL) {
        return;
    }
    il->lock_bits         = FASTCHG_LOCK_NONE;
    il->arena_owner       = FASTCHG_ARENA_FREE;
    il->fault_retry_count = 0u;
    il->ovp_limit_mv      = 6000u;
    il->ocp_limit_ma      = 3600u;
    il->otp_warn_deci_c   = 650; /* 65.0 C */
    il->otp_crit_deci_c   = 850; /* 85.0 C */
    il->otp_hyst_deci_c   = 50;  /*  5.0 C */
}

void fastchg_interlock_reset_attach(fastchg_interlock_t *il)
{
    if (il == NULL) {
        return;
    }
    /* Preserve system-level shared-rail, loopback, or thermal shutdown locks */
    il->lock_bits &= (FASTCHG_LOCK_SHARED_5V | FASTCHG_LOCK_LOOPBACK | FASTCHG_LOCK_OTP_SHUTDOWN);
    il->arena_owner  = FASTCHG_ARENA_FREE;
    il->ovp_limit_mv = 6000u;
    il->ocp_limit_ma = 3600u;
}

void fastchg_interlock_set(fastchg_interlock_t *il, uint32_t mask)
{
    if (il != NULL) {
        il->lock_bits |= mask;
    }
}

void fastchg_interlock_clear(fastchg_interlock_t *il, uint32_t mask)
{
    if (il != NULL) {
        il->lock_bits &= ~mask;
    }
}

bool fastchg_interlock_has(const fastchg_interlock_t *il, uint32_t mask)
{
    if (il == NULL) {
        return false;
    }
    return (il->lock_bits & mask) != 0u;
}

bool fastchg_interlock_acquire_arena(fastchg_interlock_t *il,
                                     fastchg_vendor_arena_t *arena,
                                     fastchg_arena_owner_t owner)
{
    if (il == NULL || arena == NULL || owner == FASTCHG_ARENA_FREE) {
        return false;
    }
    if (il->arena_owner == owner) {
        return true;
    }
    if (il->arena_owner != FASTCHG_ARENA_FREE) {
        return false;
    }
    fastchg_memzero_volatile(arena, sizeof(*arena));
    il->arena_owner = owner;
    return true;
}

void fastchg_interlock_release_arena(fastchg_interlock_t *il,
                                     fastchg_vendor_arena_t *arena,
                                     fastchg_arena_owner_t owner)
{
    if (il == NULL || arena == NULL) {
        return;
    }
    if (owner == FASTCHG_ARENA_FREE || il->arena_owner == owner) {
        fastchg_memzero_volatile(arena, sizeof(*arena));
        il->arena_owner = FASTCHG_ARENA_FREE;
    }
}

fastchg_status_t fastchg_interlock_check_request(const fastchg_interlock_t *il,
                                                 const fastchg_cable_info_t *cable,
                                                 fastchg_proto_t proto,
                                                 uint32_t req_mv,
                                                 uint32_t req_ma)
{
    if (il == NULL) {
        return FASTCHG_ERR_PARAM;
    }

    /* 1. Hard fault or C-to-C self-loopback blocks any power grant */
    if ((il->lock_bits & (FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET |
                          FASTCHG_LOCK_PR_SWAP_BUSY)) != 0u) {
        return FASTCHG_ERR_INTERLOCK;
    }

    /* 2. Multi-port shared DC-DC rail lock strictly caps VBUS to vSafe5V (<=5.5V) */
    if ((il->lock_bits & FASTCHG_LOCK_SHARED_5V) != 0u && req_mv > 5500u) {
        return FASTCHG_ERR_INTERLOCK;
    }

    /* 3. USB-PD Rev 3.2 Sec 6.2: Once PD explicit contract exists, legacy HV D+/D- is forbidden */
    if ((il->lock_bits & FASTCHG_LOCK_PD_EXPLICIT) != 0u && proto_is_legacy_dpdm_hv(proto)) {
        return FASTCHG_ERR_INTERLOCK;
    }

    /* 4. Conversely, while D+/D- HV is active, direct-charge or PD HV transition must wait */
    if ((il->lock_bits & FASTCHG_LOCK_DPDM_HV_ACTIVE) != 0u && !proto_is_legacy_dpdm_hv(proto) &&
        req_mv > 5500u) {
        return FASTCHG_ERR_INTERLOCK;
    }

    /* 5. Cable rating interlocks: >3A requires verified 5A+ E-Marker or VOOC/SCP special cable */
    if (req_ma > 3000u) {
        if (cable == NULL || !cable->present) {
            /* Standard un-marked Type-C cable is strictly limited to 3.0 A */
            return FASTCHG_ERR_INTERLOCK;
        }
        if (req_ma > (uint32_t)cable->max_ibus_ma) {
            return FASTCHG_ERR_INTERLOCK;
        }
    }

    /* 6. EPR (>21V up to 48V) requires verified EPR-capable 50V E-Marker cable */
    if (req_mv > 21000u) {
        if (cable == NULL || !cable->present || !cable->epr_capable ||
            req_mv > (uint32_t)cable->max_vbus_mv) {
            return FASTCHG_ERR_INTERLOCK;
        }
    }

    return FASTCHG_OK;
}

uint32_t fastchg_interlock_poll_protection(fastchg_interlock_t *il,
                                           uint32_t target_mv,
                                           uint32_t target_ma,
                                           uint32_t measured_mv,
                                           int32_t measured_ma,
                                           int16_t temp_deci_c)
{
    uint32_t abs_ma;
    uint32_t ovp_ceil;
    uint32_t ocp_ceil;

    if (il == NULL) {
        return 0u;
    }

    /* Dynamic OVP ceiling: max(target * 1.20, target + 1200 mV), capped at 54000 mV */
    ovp_ceil = target_mv + ((target_mv / 5u > 1200u) ? (target_mv / 5u) : 1200u);
    if (ovp_ceil < 6000u) {
        ovp_ceil = 6000u;
    }
    if (ovp_ceil > 54000u) {
        ovp_ceil = 54000u;
    }
    il->ovp_limit_mv = (uint16_t)ovp_ceil;

    /* Dynamic OCP ceiling: target * 1.25 + 400 mA */
    ocp_ceil = target_ma + (target_ma / 4u) + 400u;
    if (ocp_ceil > 15000u) {
        ocp_ceil = 15000u;
    }
    il->ocp_limit_ma = (uint16_t)ocp_ceil;

    if (measured_mv > ovp_ceil) {
        il->lock_bits |= FASTCHG_LOCK_OVP_FAULT;
    }

    abs_ma = (measured_ma < 0) ? (uint32_t)(-(int64_t)measured_ma) : (uint32_t)measured_ma;
    if (target_ma > 0u && abs_ma > ocp_ceil) {
        il->lock_bits |= FASTCHG_LOCK_OCP_FAULT;
    }

    /* Thermal hysteresis latch */
    if (temp_deci_c >= il->otp_crit_deci_c) {
        il->lock_bits |= FASTCHG_LOCK_OTP_SHUTDOWN;
    } else if ((il->lock_bits & FASTCHG_LOCK_OTP_SHUTDOWN) != 0u &&
               temp_deci_c <= (int16_t)(il->otp_crit_deci_c - il->otp_hyst_deci_c)) {
        il->lock_bits &= ~FASTCHG_LOCK_OTP_SHUTDOWN;
    }

    return il->lock_bits & FASTCHG_LOCK_FAULT_MASK;
}
