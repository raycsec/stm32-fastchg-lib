/**
 * @file vendor_moto_vdm.c
 * @brief Bidirectional (Sink + Source) Motorola TurboPower / Ready For Engine:
 *        USB-PD UVDM (SVID 0x22B8) + High-Current PPS (68W 11V/6.2A,
 *        125W 20V/6.25A, and 140W 28V/5A EPR/PPS) with HMAC-SHA256 auth
 *        and Sink anti-downgrade guard against higher standard PD contracts.
 */
#include "fastchg/vendor.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_MOTO

#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO

enum {
    MOTO_PH_IDLE = 0,
    MOTO_PH_SNK_QUERY,
    MOTO_PH_SNK_WAIT_CAP,
    MOTO_PH_SNK_WAIT_AUTH,
    MOTO_PH_SNK_ACTIVE,
    MOTO_PH_SRC_LISTENING,
    MOTO_PH_SRC_SEND_CAPS_PENDING,
    MOTO_PH_SRC_ACTIVE
};

static void moto_tier_to_vi(uint8_t tier_w, const fastchg_cable_info_t *cable,
                            const pd_pe_t *pe, bool is_snk,
                            const fastchg_interlock_t *il,
                            uint16_t *mv, uint16_t *ma, fastchg_proto_t *proto)
{
    bool has_6a  = false;
    bool has_5a  = false;
    bool has_epr = false;

    if (cable != NULL && cable->present) {
        has_6a  = (cable->max_ibus_ma >= 6000u);
        has_5a  = (cable->max_ibus_ma >= 5000u);
        has_epr = cable->epr_capable;
    } else if (is_snk && pe != NULL) {
        has_epr = pe->snk_allow_epr && ((pe->peer_src_pdos[0] & (1UL << 23)) != 0u);
        for (uint8_t i = 0u; i < pe->peer_src_pdo_cnt; ++i) {
            uint32_t pdo = pe->peer_src_pdos[i];
            if (PD_PDO_GET_TYPE(pdo) == PD_PDO_TYPE_FIXED && PD_PDO_FIXED_MA(pdo) >= 5000u) {
                has_5a = true;
                break;
            }
        }
    }

    if (tier_w >= 140u && has_epr) {
        *mv = 28000u; *ma = 5000u; *proto = FASTCHG_PROTO_MOTO_TURBO_140W;
    } else if (tier_w >= 125u && has_6a) {
        *mv = 20000u; *ma = 6250u; *proto = FASTCHG_PROTO_MOTO_TURBO_125W;
    } else {
        *mv    = 11000u;
        *ma    = has_6a ? 6200u : (has_5a ? 5000u : 3000u);
        *proto = FASTCHG_PROTO_MOTO_TURBO_68W;
    }
    if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
        if (*mv > 5000u) { *mv = 5000u; }
        if (*ma > 3000u) { *ma = 3000u; }
    }
}

#endif /* FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO */

void vendor_moto_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, uint8_t max_tier_watts, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_moto_ctx_t *ctx;
    if (!fastchg_interlock_acquire_arena(il, arena, FASTCHG_ARENA_MOTO)) {
        return;
    }
    ctx                = &arena->moto;
    ctx->role          = (uint8_t)role;
    ctx->tier_watts    = (max_tier_watts == 0u) ? 125u : max_tier_watts;
    ctx->max_mv        = 5000u;
    ctx->max_ma        = 3000u;
    ctx->auth_ok       = 0u;
    ctx->reneg_pending = 0u;
    ctx->timer_ms      = now_ms;
    ctx->phase         = (role == FASTCHG_ROLE_SRC) ? MOTO_PH_SRC_LISTENING : MOTO_PH_SNK_QUERY;
#else
    FASTCHG_UNUSED(arena);
    FASTCHG_UNUSED(il);
    FASTCHG_UNUSED(role);
    FASTCHG_UNUSED(max_tier_watts);
    FASTCHG_UNUSED(now_ms);
#endif
}

bool vendor_moto_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_moto_ctx_t *ctx;
    uint16_t svid;
    uint8_t  cmd;

    if (arena == NULL || pe == NULL || prl == NULL || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    if (svid != PD_SVID_MOTOROLA) {
        return false;
    }
    ctx = &arena->moto;
    cmd = (uint8_t)(vdos[0] & 0xFFu);

    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        if (cmd == MOTO_VDM_CMD_QUERY_CAP && count >= 2u && ctx->phase == MOTO_PH_SNK_WAIT_CAP) {
            fastchg_proto_t dummy_p;
            uint16_t dv, di;
            uint8_t full[32];
            uint32_t req[3];
            ctx->tier_watts = (uint8_t)(vdos[1] & 0xFFu);
            moto_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &dv, &di, &dummy_p);
            /* Anti-downgrade guard: abort if Moto tier yields less power than active PD contract */
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_MOTO) ||
                ((uint64_t)dv * (uint64_t)di < (uint64_t)pe->contract_mv * (uint64_t)pe->contract_ma)) {
                ctx->phase = MOTO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
                return true;
            }
            vendor_fill_nonce8(hal, now_ms, 0x22B8CAFEUL, ctx->nonce);
            fastchg_hmac_sha256(hal, keys->keys[FASTCHG_KEY_MOTO],
                                keys->key_lens[FASTCHG_KEY_MOTO], ctx->nonce, 8u, full);
            for (unsigned i = 0u; i < 8u; ++i) {
                ctx->mac[i] = full[i];
            }
            fastchg_memzero_volatile(full, sizeof(full));
            req[0] = ((uint32_t)PD_SVID_MOTOROLA << 16) | MOTO_VDM_CMD_AUTH_REQ;
            req[1] = fastchg_get_le32(&ctx->nonce[0]);
            req[2] = fastchg_get_le32(&ctx->nonce[4]);
            ctx->phase    = MOTO_PH_SNK_WAIT_AUTH;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, req, 3u, sink_tx_ok, now_ms);
            return true;
        }
        if (cmd == MOTO_VDM_CMD_AUTH_RESP && count >= 3u && ctx->phase == MOTO_PH_SNK_WAIT_AUTH) {
            uint8_t rx_mac[8];
            fastchg_put_le32(&rx_mac[0], vdos[1]);
            fastchg_put_le32(&rx_mac[4], vdos[2]);
            if (fastchg_ct_memeq(rx_mac, ctx->mac, 8u)) {
                fastchg_proto_t p;
                uint32_t en = ((uint32_t)PD_SVID_MOTOROLA << 16) | MOTO_VDM_CMD_TURBO_ENABLE;
                moto_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &ctx->max_mv, &ctx->max_ma, &p);
                ctx->auth_ok       = 1u;
                ctx->reneg_pending = 1u;
                ctx->timer_ms      = now_ms;
                ctx->phase         = MOTO_PH_SNK_ACTIVE;
                pd_pe_set_sink_target(pe, ctx->max_mv,
                                      (ctx->max_ma > 6350u) ? 6350u : ctx->max_ma,
                                      true, ctx->max_mv > 20000u);
                (void)pd_pe_send_uvdm(pe, prl, hal, &en, 1u, sink_tx_ok, now_ms);
            } else {
                ctx->phase = MOTO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
            }
            return true;
        }
        return true;
    }

#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
        if (fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
            return false;
        }
        if (cmd == MOTO_VDM_CMD_QUERY_CAP) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_MOTOROLA << 16) | MOTO_VDM_CMD_QUERY_CAP;
            resp[1] = ctx->tier_watts;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == MOTO_VDM_CMD_AUTH_REQ && count >= 3u) {
            uint8_t full[32];
            uint32_t resp[3];
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_MOTO)) {
                ctx->phase = MOTO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
                return false;
            }
            fastchg_put_le32(&ctx->nonce[0], vdos[1]);
            fastchg_put_le32(&ctx->nonce[4], vdos[2]);
            fastchg_hmac_sha256(hal, keys->keys[FASTCHG_KEY_MOTO],
                                keys->key_lens[FASTCHG_KEY_MOTO], ctx->nonce, 8u, full);
            resp[0] = ((uint32_t)PD_SVID_MOTOROLA << 16) | MOTO_VDM_CMD_AUTH_RESP;
            resp[1] = fastchg_get_le32(&full[0]);
            resp[2] = fastchg_get_le32(&full[4]);
            ctx->auth_ok  = 1u;
            ctx->timer_ms = now_ms;
            fastchg_memzero_volatile(full, sizeof(full));
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 3u, true, now_ms);
            return true;
        }
        if (cmd == MOTO_VDM_CMD_TURBO_ENABLE && ctx->auth_ok != 0u) {
            fastchg_proto_t p;
            uint32_t spr[5] = { 0u };
            uint32_t epr[2] = { 0u };
            uint8_t  epr_cnt = 0u;
            moto_tier_to_vi(ctx->tier_watts, cable, pe, false, il, &ctx->max_mv, &ctx->max_ma, &p);
            spr[0] = PD_PDO_FIXED_MAKE(5000u, 3000u, (1UL << 29) | (1UL << 26) | (1UL << 24));
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                pd_pe_set_source_caps(pe, spr, 1u, NULL, 0u, 15u);
            } else {
                spr[1] = PD_PDO_FIXED_MAKE(9000u,  3000u, 0u);
                spr[2] = PD_PDO_FIXED_MAKE(15000u, 3000u, 0u);
                spr[3] = PD_PDO_FIXED_MAKE(20000u, 5000u, 0u);
                spr[4] = PD_APDO_PPS_MAKE(3300u, 21000u,
                                          (ctx->max_ma > 6350u) ? 6350u : ctx->max_ma, false);
                if (ctx->tier_watts >= 140u) {
                    epr[epr_cnt++] = PD_PDO_FIXED_MAKE(28000u, 5000u, 0u);
                    epr[epr_cnt++] = PD_APDO_EPR_AVS_MAKE(15000u, 28000u, ctx->tier_watts);
                }
                pd_pe_set_source_caps(pe, spr, 5u, epr, epr_cnt, ctx->tier_watts);
            }
            ctx->phase    = MOTO_PH_SRC_SEND_CAPS_PENDING;
            ctx->timer_ms = now_ms;
            return true;
        }
    }
#else
    FASTCHG_UNUSED(cable);
#endif
    return false;
#else
    FASTCHG_UNUSED(arena);
    FASTCHG_UNUSED(pe);
    FASTCHG_UNUSED(prl);
    FASTCHG_UNUSED(hal);
    FASTCHG_UNUSED(il);
    FASTCHG_UNUSED(keys);
    FASTCHG_UNUSED(cable);
    FASTCHG_UNUSED(sink_tx_ok);
    FASTCHG_UNUSED(vdos);
    FASTCHG_UNUSED(count);
    FASTCHG_UNUSED(now_ms);
    return false;
#endif
}

uint32_t vendor_moto_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_moto_ctx_t *ctx;
    FASTCHG_UNUSED(keys);

    if (arena == NULL || pe == NULL || prl == NULL || !pe->explicit_contract) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    ctx = &arena->moto;

    if (ctx->phase == MOTO_PH_SNK_QUERY) {
        uint32_t req = ((uint32_t)PD_SVID_MOTOROLA << 16) | MOTO_VDM_CMD_QUERY_CAP;
        if (pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
            ctx->phase    = MOTO_PH_SNK_WAIT_CAP;
            ctx->timer_ms = now_ms;
            return 100u;
        }
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
            ctx->phase = MOTO_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return 25u;
    }
    if (ctx->phase == MOTO_PH_SNK_WAIT_CAP || ctx->phase == MOTO_PH_SNK_WAIT_AUTH) {
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u)) {
            ctx->phase = MOTO_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
    }
    if (ctx->phase == MOTO_PH_SNK_ACTIVE) {
        fastchg_proto_t p;
        uint16_t dv, di;
        moto_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &dv, &di, &p);
        ctx->max_mv = dv;
        ctx->max_ma = di;
        if (out_proto != NULL) { *out_proto = p;  }
        if (out_mv    != NULL) { *out_mv    = dv; }
        if (out_ma    != NULL) { *out_ma    = di; }

        if (((ctx->reneg_pending != 0u && fastchg_time_elapsed(now_ms, ctx->timer_ms, 60u)) ||
             (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V) && pe->contract_mv > 5000u)) &&
            !prl->tx_awaiting_gcrc && pe->state == PE_SNK_READY) {
            ctx->reneg_pending = 0u;
            ctx->timer_ms      = now_ms;
            pd_pe_set_sink_target(pe, dv, (di > 6350u) ? 6350u : di, true, dv > 20000u);
            (void)pd_pe_trigger_renegotiate(pe, prl, hal, il, cable, now_ms);
            return 50u;
        }
        return (ctx->reneg_pending != 0u) ? 20u : FASTCHG_WAIT_FOREVER_MS;
    }

#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (ctx->phase == MOTO_PH_SRC_LISTENING) {
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) {
            ctx->phase = MOTO_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_MOTO);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
    }
    if (ctx->phase == MOTO_PH_SRC_SEND_CAPS_PENDING) {
        if (!prl->tx_awaiting_gcrc && pe->state == PE_SRC_READY) {
            ctx->phase = MOTO_PH_SRC_ACTIVE;
            (void)pd_pe_trigger_renegotiate(pe, prl, hal, il, cable, now_ms);
            return 20u;
        }
        return 5u;
    }
    if (ctx->phase == MOTO_PH_SRC_ACTIVE) {
        fastchg_proto_t p;
        uint16_t dv, di;
        moto_tier_to_vi(ctx->tier_watts, cable, pe, false, il, &dv, &di, &p);
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
            if (out_mv    != NULL) { *out_mv    = (pe->contract_mv < 5000u) ? pe->contract_mv : 5000u; }
            if (out_ma    != NULL) { *out_ma    = (pe->contract_ma < 3000u) ? pe->contract_ma : 3000u; }
        } else {
            if (out_proto != NULL) { *out_proto = p; }
            if (out_mv    != NULL) { *out_mv    = pe->contract_mv; }
            if (out_ma    != NULL) { *out_ma    = pe->contract_ma; }
        }
        return FASTCHG_WAIT_FOREVER_MS;
    }
#endif
    return FASTCHG_WAIT_FOREVER_MS;
#else
    FASTCHG_UNUSED(arena);
    FASTCHG_UNUSED(pe);
    FASTCHG_UNUSED(prl);
    FASTCHG_UNUSED(hal);
    FASTCHG_UNUSED(il);
    FASTCHG_UNUSED(keys);
    FASTCHG_UNUSED(cable);
    FASTCHG_UNUSED(sink_tx_ok);
    FASTCHG_UNUSED(now_ms);
    FASTCHG_UNUSED(out_proto);
    FASTCHG_UNUSED(out_mv);
    FASTCHG_UNUSED(out_ma);
    return FASTCHG_WAIT_FOREVER_MS;
#endif
}

#else
typedef int fastchg_vendor_moto_disabled_tu;
#endif /* FASTCHG_ENABLE_MOTO */
