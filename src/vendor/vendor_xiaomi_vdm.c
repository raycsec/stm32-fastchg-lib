/**
 * @file vendor_xiaomi_vdm.c
 * @brief Bidirectional (Sink + Source) Xiaomi Mi Turbo / HyperCharge Engine:
 *        USB-PD UVDM (SVID 0x2717) + Dual-Track High-Current PPS Unlock across
 *        33W, 55W, 67W, 90W, 120W, and 210W (PD PPS <=6.35A + UVDM >6.35A)
 *        with 64-bit truncated HMAC-SHA256 authentication, Shared-5V 5V/3A
 *        clamping + DIRECT_CHARGE auto-clear, and 2s/6s watchdog.
 */
#include "fastchg/vendor.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_XIAOMI

#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO

enum {
    MI_PH_IDLE = 0,
    MI_PH_SNK_SEND_GET_ID,
    MI_PH_SNK_WAIT_ID,
    MI_PH_SNK_WAIT_TIER,
    MI_PH_SNK_WAIT_AUTH,
    MI_PH_SNK_WAIT_UNLOCK,
    MI_PH_SNK_ACTIVE,
    MI_PH_SRC_LISTENING,
    MI_PH_SRC_SEND_CAPS_PENDING,
    MI_PH_SRC_AUTHED_ACTIVE
};

static bool mi_peer_advertised_5a(const pd_pe_t *pe)
{
    if (pe == NULL) {
        return false;
    }
    for (uint8_t i = 0u; i < pe->peer_src_pdo_cnt; ++i) {
        uint32_t pdo = pe->peer_src_pdos[i];
        uint32_t pt  = PD_PDO_GET_TYPE(pdo);
        if (pt == PD_PDO_TYPE_FIXED && PD_PDO_FIXED_MA(pdo) >= 5000u) {
            return true;
        }
        if (pt == PD_PDO_TYPE_APDO && PD_PDO_GET_APDO_SUB(pdo) == PD_APDO_SUBTYPE_SPR_PPS &&
            PD_APDO_PPS_MAX_MA(pdo) >= 5000u) {
            return true;
        }
    }
    return false;
}

static void mi_tier_to_vi(uint8_t tier_w, const fastchg_cable_info_t *cable,
                          const pd_pe_t *pe, bool is_snk,
                          const fastchg_interlock_t *il,
                          uint16_t *out_mv, uint16_t *out_ma, fastchg_proto_t *out_proto)
{
    uint16_t eff_ma = 3000u;
    bool has_10a, has_6a, has_5a;

    if (cable != NULL && cable->present) {
        eff_ma = cable->max_ibus_ma;
    } else if (is_snk && mi_peer_advertised_5a(pe)) {
        /* Non-VCONN UFP Sink delegates <=5A E-Marker verification to DFP Source */
        eff_ma = 5000u;
    }

    has_10a = (eff_ma >= 10000u);
    has_6a  = (eff_ma >= 6000u);
    has_5a  = (eff_ma >= 5000u);

    if (tier_w >= 210u && has_10a) {
        *out_mv = 20000u; *out_ma = 10500u; *out_proto = FASTCHG_PROTO_MI_HYPER_210W;
    } else if (tier_w >= 120u && has_6a) {
        *out_mv = 20000u; *out_ma = 6000u;  *out_proto = FASTCHG_PROTO_MI_HYPER_120W;
    } else if (tier_w >= 90u && has_5a) {
        *out_mv = 18000u; *out_ma = 5000u;  *out_proto = FASTCHG_PROTO_MI_HYPER_90W;
    } else if (tier_w >= 67u && has_6a) {
        *out_mv = 11000u; *out_ma = 6100u;  *out_proto = FASTCHG_PROTO_MI_TURBO_67W;
    } else if (tier_w >= 55u && has_5a) {
        *out_mv = 11000u; *out_ma = 5000u;  *out_proto = FASTCHG_PROTO_MI_TURBO_55W;
    } else {
        *out_mv = 11000u; *out_ma = 3000u;  *out_proto = FASTCHG_PROTO_MI_TURBO_33W;
    }

    if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
        if (*out_mv > 5000u) {
            *out_mv = 5000u;
        }
        if (*out_ma > 3000u) {
            *out_ma = 3000u;
        }
    }
}

static void mi_compute_mac64(const fastchg_hal_t *hal, const fastchg_key_store_t *keys,
                             const uint8_t nonce[8], uint8_t tier_w, uint8_t out_mac[8])
{
    uint8_t msg[9];
    uint8_t full[32];
    for (unsigned i = 0u; i < 8u; ++i) {
        msg[i] = nonce[i];
    }
    msg[8] = tier_w;
    fastchg_hmac_sha256(hal, keys->keys[FASTCHG_KEY_XIAOMI],
                        keys->key_lens[FASTCHG_KEY_XIAOMI], msg, sizeof(msg), full);
    for (unsigned i = 0u; i < 8u; ++i) {
        out_mac[i] = full[i];
    }
    fastchg_memzero_volatile(full, sizeof(full));
}

#endif /* FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO */

void vendor_xiaomi_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                         fastchg_role_t role, uint8_t max_src_tier_w, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_xiaomi_ctx_t *ctx;
    if (!fastchg_interlock_acquire_arena(il, arena, FASTCHG_ARENA_XIAOMI)) {
        return;
    }
    ctx             = &arena->xiaomi;
    ctx->role       = (uint8_t)role;
    ctx->tier_watts = (max_src_tier_w == 0u) ? 120u : max_src_tier_w;
    ctx->max_mv     = 5000u;
    ctx->max_ma     = 3000u;
    ctx->unlocked   = false;
    ctx->timer_ms   = now_ms;
    ctx->hb_timer_ms= now_ms;
    ctx->phase      = (role == FASTCHG_ROLE_SRC) ? MI_PH_SRC_LISTENING : MI_PH_SNK_SEND_GET_ID;
#else
    FASTCHG_UNUSED(arena);
    FASTCHG_UNUSED(il);
    FASTCHG_UNUSED(role);
    FASTCHG_UNUSED(max_src_tier_w);
    FASTCHG_UNUSED(now_ms);
#endif
}

bool vendor_xiaomi_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                           const fastchg_hal_t *hal, fastchg_interlock_t *il,
                           const fastchg_key_store_t *keys,
                           const fastchg_cable_info_t *cable, bool sink_tx_ok,
                           const uint32_t *vdos, uint8_t count, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_xiaomi_ctx_t *ctx;
    uint16_t svid;
    uint8_t  cmd;

    if (arena == NULL || pe == NULL || prl == NULL || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    if (svid != PD_SVID_XIAOMI) {
        return false;
    }
    ctx = &arena->xiaomi;
    cmd = (uint8_t)(vdos[0] & 0xFFu);

    /* Sink Role UVDM Handler */
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        if (cmd == MI_UVDM_CMD_GET_ADAPTER_ID && ctx->phase == MI_PH_SNK_WAIT_ID) {
            uint32_t req = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_GET_CAP_TIER;
            ctx->phase    = MI_PH_SNK_WAIT_TIER;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_GET_CAP_TIER && count >= 2u && ctx->phase == MI_PH_SNK_WAIT_TIER) {
            uint32_t chal[3];
            ctx->tier_watts = (uint8_t)(vdos[1] & 0xFFu);
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_XIAOMI)) {
                ctx->phase = MI_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
                return true;
            }
            vendor_fill_nonce8(hal, now_ms, 0x2717A55AUL, ctx->nonce);
            mi_compute_mac64(hal, keys, ctx->nonce, ctx->tier_watts, ctx->expected_mac);

            chal[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_AUTH_CHALLENGE;
            chal[1] = fastchg_get_le32(&ctx->nonce[0]);
            chal[2] = fastchg_get_le32(&ctx->nonce[4]);
            ctx->phase    = MI_PH_SNK_WAIT_AUTH;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, chal, 3u, sink_tx_ok, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_AUTH_RESPONSE && count >= 3u && ctx->phase == MI_PH_SNK_WAIT_AUTH) {
            uint8_t rx_mac[8];
            fastchg_put_le32(&rx_mac[0], vdos[1]);
            fastchg_put_le32(&rx_mac[4], vdos[2]);
            if (fastchg_ct_memeq(rx_mac, ctx->expected_mac, 8u)) {
                fastchg_proto_t dummy_p;
                uint32_t unl[3];
                mi_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &ctx->max_mv, &ctx->max_ma, &dummy_p);
                unl[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_PPS_UNLOCK;
                unl[1] = ctx->tier_watts;
                unl[2] = ((uint32_t)ctx->max_mv << 16) | ctx->max_ma;
                ctx->phase    = MI_PH_SNK_WAIT_UNLOCK;
                ctx->timer_ms = now_ms;
                (void)pd_pe_send_uvdm(pe, prl, hal, unl, 3u, sink_tx_ok, now_ms);
            } else {
                ctx->phase = MI_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
            }
            return true;
        }
        if (cmd == MI_UVDM_CMD_PPS_UNLOCK && ctx->phase == MI_PH_SNK_WAIT_UNLOCK) {
            fastchg_proto_t dummy_p;
            uint32_t pps_ma;
            mi_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &ctx->max_mv, &ctx->max_ma, &dummy_p);
            if (count >= 2u && (vdos[1] >> 16) >= 5000u) {
                uint16_t src_mv = (uint16_t)(vdos[1] >> 16);
                uint16_t src_ma = (uint16_t)(vdos[1] & 0xFFFFu);
                if (src_mv < ctx->max_mv) { ctx->max_mv = src_mv; }
                if (src_ma > 0u && src_ma < ctx->max_ma) { ctx->max_ma = src_ma; }
            }
            pps_ma          = (ctx->max_ma > 6350u) ? 6350u : ctx->max_ma;
            ctx->unlocked   = true;
            ctx->phase      = MI_PH_SNK_ACTIVE;
            ctx->timer_ms   = now_ms;
            ctx->hb_timer_ms= now_ms;
            if (ctx->max_ma > 6350u) {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            pd_pe_set_sink_target(pe, ctx->max_mv, pps_ma, true, false);
            return true;
        }
        if (cmd == MI_UVDM_CMD_HEARTBEAT) {
            ctx->hb_timer_ms = now_ms;
            return true;
        }
        return true;
    }

    /* Source Role UVDM Handler */
#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
        if (fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
            return false;
        }
        if (cmd == MI_UVDM_CMD_GET_ADAPTER_ID) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_GET_ADAPTER_ID;
            resp[1] = 0x27170100UL | ctx->tier_watts;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_GET_CAP_TIER) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_GET_CAP_TIER;
            resp[1] = ctx->tier_watts;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_AUTH_CHALLENGE && count >= 3u) {
            uint8_t mac[8];
            uint32_t resp[3];
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_XIAOMI)) {
                ctx->phase = MI_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
                return false;
            }
            fastchg_put_le32(&ctx->nonce[0], vdos[1]);
            fastchg_put_le32(&ctx->nonce[4], vdos[2]);
            mi_compute_mac64(hal, keys, ctx->nonce, ctx->tier_watts, mac);
            resp[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_AUTH_RESPONSE;
            resp[1] = fastchg_get_le32(&mac[0]);
            resp[2] = fastchg_get_le32(&mac[4]);
            ctx->unlocked    = true;
            ctx->timer_ms    = now_ms;
            ctx->hb_timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 3u, true, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_PPS_UNLOCK && ctx->unlocked) {
            fastchg_proto_t dummy_p;
            uint32_t resp[2];
            uint32_t spr[5];
            uint32_t pps_ma;
            mi_tier_to_vi(ctx->tier_watts, cable, pe, false, il, &ctx->max_mv, &ctx->max_ma, &dummy_p);
            if (count >= 3u && (vdos[2] >> 16) >= 5000u) {
                uint16_t req_mv = (uint16_t)(vdos[2] >> 16);
                uint16_t req_ma = (uint16_t)(vdos[2] & 0xFFFFu);
                if (req_mv < ctx->max_mv) { ctx->max_mv = req_mv; }
                if (req_ma > 0u && req_ma < ctx->max_ma) { ctx->max_ma = req_ma; }
            }
            pps_ma = (ctx->max_ma > 6350u) ? 6350u : ctx->max_ma;
            spr[0] = PD_PDO_FIXED_MAKE(5000u, 3000u, (1UL << 29) | (1UL << 26) | (1UL << 24));
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                pd_pe_set_source_caps(pe, spr, 1u, NULL, 0u, 15u);
            } else {
                spr[1] = PD_PDO_FIXED_MAKE(9000u,  3000u, 0u);
                spr[2] = PD_PDO_FIXED_MAKE(15000u, 3000u, 0u);
                spr[3] = PD_PDO_FIXED_MAKE(20000u, (ctx->max_ma > 5000u) ? 5000u : ctx->max_ma, 0u);
                spr[4] = PD_APDO_PPS_MAKE(3300u, 21000u, pps_ma, false);
                pd_pe_set_source_caps(pe, spr, 5u, NULL, 0u, ctx->tier_watts);
                if (ctx->max_ma > 6350u) {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
            }
            resp[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_PPS_UNLOCK;
            resp[1] = ((uint32_t)ctx->max_mv << 16) | ctx->max_ma;
            ctx->phase       = MI_PH_SRC_SEND_CAPS_PENDING;
            ctx->timer_ms    = now_ms;
            ctx->hb_timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == MI_UVDM_CMD_HEARTBEAT && ctx->unlocked) {
            uint32_t resp = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_HEARTBEAT;
            ctx->hb_timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, &resp, 1u, true, now_ms);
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

uint32_t vendor_xiaomi_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                            const fastchg_hal_t *hal, fastchg_interlock_t *il,
                            const fastchg_key_store_t *keys,
                            const fastchg_cable_info_t *cable, bool sink_tx_ok,
                            uint32_t now_ms, fastchg_proto_t *out_proto,
                            uint32_t *out_mv, uint32_t *out_ma)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_xiaomi_ctx_t *ctx;
    FASTCHG_UNUSED(keys);

    if (arena == NULL || pe == NULL || prl == NULL || !pe->explicit_contract) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    ctx = &arena->xiaomi;

    if (ctx->phase == MI_PH_SNK_SEND_GET_ID) {
        uint32_t req = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_GET_ADAPTER_ID;
        if (pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
            ctx->phase    = MI_PH_SNK_WAIT_ID;
            ctx->timer_ms = now_ms;
            return 100u;
        }
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
            ctx->phase = MI_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return 25u;
    }

    if (ctx->phase >= MI_PH_SNK_WAIT_ID && ctx->phase <= MI_PH_SNK_WAIT_UNLOCK) {
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u)) {
            ctx->phase = MI_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
    }

    if (ctx->phase == MI_PH_SNK_ACTIVE) {
        fastchg_proto_t p;
        uint16_t dv, di;
        mi_tier_to_vi(ctx->tier_watts, cable, pe, true, il, &dv, &di, &p);
        ctx->max_mv = dv;
        ctx->max_ma = di;
        if (di > 6350u) {
            fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
        } else {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
        }
        if (out_proto != NULL) { *out_proto = p;  }
        if (out_mv    != NULL) { *out_mv    = dv; }
        if (out_ma    != NULL) { *out_ma    = di; }

        if (((!pe->pps_active && fastchg_time_elapsed(now_ms, ctx->timer_ms, 60u)) ||
             (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V) && pe->contract_mv > 5000u)) &&
            !prl->tx_awaiting_gcrc && pe->state == PE_SNK_READY) {
            uint32_t pps_ma = (di > 6350u) ? 6350u : di;
            ctx->timer_ms = now_ms;
            pd_pe_set_sink_target(pe, dv, pps_ma, true, false);
            (void)pd_pe_trigger_renegotiate(pe, prl, hal, il, cable, now_ms);
        }

        if (fastchg_time_elapsed(now_ms, ctx->hb_timer_ms, MI_SNK_HEARTBEAT_MS)) {
            uint32_t hb = ((uint32_t)PD_SVID_XIAOMI << 16) | MI_UVDM_CMD_HEARTBEAT;
            if (pd_pe_send_uvdm(pe, prl, hal, &hb, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                ctx->hb_timer_ms = now_ms;
            }
        }
        return fastchg_time_remaining(now_ms, ctx->hb_timer_ms, MI_SNK_HEARTBEAT_MS);
    }

#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (ctx->phase == MI_PH_SRC_LISTENING) {
        if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) {
            ctx->phase = MI_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
    }

    if (ctx->phase == MI_PH_SRC_SEND_CAPS_PENDING) {
        if (!prl->tx_awaiting_gcrc && pe->state == PE_SRC_READY) {
            ctx->phase = MI_PH_SRC_AUTHED_ACTIVE;
            (void)pd_pe_trigger_renegotiate(pe, prl, hal, il, cable, now_ms);
            return 20u;
        }
        return 5u;
    }

    if (ctx->phase == MI_PH_SRC_AUTHED_ACTIVE) {
        fastchg_proto_t p;
        uint16_t dv, di;
        mi_tier_to_vi(ctx->tier_watts, cable, pe, false, il, &dv, &di, &p);
        ctx->max_mv = dv;
        ctx->max_ma = di;
        if (di > 6350u && pe->pps_active) {
            fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            if (hal != NULL && hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, pe->contract_mv, di);
            }
        } else {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
        }
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
            if (out_mv    != NULL) { *out_mv    = (pe->contract_mv < 5000u) ? pe->contract_mv : 5000u; }
            if (out_ma    != NULL) { *out_ma    = (pe->contract_ma < 3000u) ? pe->contract_ma : 3000u; }
        } else {
            if (out_proto != NULL) { *out_proto = p; }
            if (out_mv    != NULL) { *out_mv    = (pe->pps_active ? pe->contract_mv : dv); }
            if (out_ma    != NULL) { *out_ma    = (di > 6350u) ? di : pe->contract_ma; }
        }

        /* Source 6s Heartbeat Watchdog: revoke HyperCharge unlock & release arena */
        if (fastchg_time_elapsed(now_ms, ctx->hb_timer_ms, MI_SRC_WATCHDOG_MS)) {
            uint32_t safe_spr[4];
            safe_spr[0] = PD_PDO_FIXED_MAKE(5000u,  3000u, (1UL << 29) | (1UL << 26));
            safe_spr[1] = PD_PDO_FIXED_MAKE(9000u,  3000u, 0u);
            safe_spr[2] = PD_PDO_FIXED_MAKE(15000u, 3000u, 0u);
            safe_spr[3] = PD_PDO_FIXED_MAKE(20000u, 3000u, 0u);
            ctx->unlocked = false;
            ctx->phase    = MI_PH_IDLE;
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_XIAOMI);
            pd_pe_set_source_caps(pe, safe_spr, 4u, NULL, 0u, 60u);
            (void)pd_pe_trigger_renegotiate(pe, prl, hal, il, cable, now_ms);
            if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, ctx->hb_timer_ms, MI_SRC_WATCHDOG_MS);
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
typedef int fastchg_vendor_xiaomi_disabled_tu;
#endif /* FASTCHG_ENABLE_XIAOMI */
