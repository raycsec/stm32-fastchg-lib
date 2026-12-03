/**
 * @file vendor_vooc.c
 * @brief Bidirectional (Sink + Source) OPPO / OnePlus / Realme VOOC, Warp &
 *        SuperVOOC Engine:
 *        - Dual transport: 10-bit synchronous 2-Wire (`D+ CLK / D- DATA`) +
 *          USB-PD UVDM (`SVID 0x22D9`)
 *        - Full power tiers: 20W/30W (1S 5V), 50W Warp, 65W/80W/100W (2S 10-11V),
 *          150W & 240W (20V dual charge pump)
 *        - Immediate active Source 5V/3A clamping + `DIRECT_CHARGE` auto-clear
 *          (never re-latches `DIRECT_CHARGE` while `FASTCHG_LOCK_SHARED_5V` is set)
 *        - 4-round prefix-chained 32-bit AES-128-CMAC over 2-Wire + 64-bit over VDM.
 */
#include "fastchg/vendor.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_VOOC

enum {
    VOOC_PH_IDLE = 0,
    VOOC_PH_SNK_INQUIRE,
    VOOC_PH_SNK_CABLE_CHECK,
    VOOC_PH_SNK_AUTH,
    VOOC_PH_SNK_CELL_CFG,
    VOOC_PH_SNK_CLOSED_LOOP,
    VOOC_PH_SRC_SERVING
};

static fastchg_proto_t vooc_watts_to_proto(uint16_t w)
{
    if (w >= 240u) { return FASTCHG_PROTO_SUPERVOOC_240W; }
    if (w >= 150u) { return FASTCHG_PROTO_SUPERVOOC_150W; }
    if (w >= 100u) { return FASTCHG_PROTO_SUPERVOOC_100W; }
    if (w >= 80u)  { return FASTCHG_PROTO_SUPERVOOC_80W;  }
    if (w >= 65u)  { return FASTCHG_PROTO_SUPERVOOC_65W;  }
    if (w >= 50u)  { return FASTCHG_PROTO_WARP_50W;       }
    if (w >= 30u)  { return FASTCHG_PROTO_VOOC_30W;       }
    return FASTCHG_PROTO_VOOC_20W;
}

static void vooc_tier_vi(uint16_t w, uint8_t cells, uint16_t *mv, uint16_t *ma)
{
    if      (w >= 240u && cells >= 2u) { *mv = 20000u; *ma = 12000u; }
    else if (w >= 150u && cells >= 2u) { *mv = 20000u; *ma = 7500u;  }
    else if (w >= 100u && cells >= 2u) { *mv = 11000u; *ma = 9100u;  }
    else if (w >= 80u  && cells >= 2u) { *mv = 11000u; *ma = 7300u;  }
    else if (w >= 65u  && cells >= 2u) { *mv = 10000u; *ma = 6500u;  }
    else if (w >= 50u)                 { *mv = 10000u; *ma = 5000u;  }
    else if (w >= 30u)                 { *mv = 5000u;  *ma = 6000u;  }
    else                               { *mv = 5000u;  *ma = 4000u;  }
}

#if FASTCHG_ENABLE_PD
static uint16_t vooc_snk_eff_cable_ma(const fastchg_cable_info_t *cable, const pd_pe_t *pe)
{
    if (cable != NULL && cable->present) {
        return cable->vooc_special_id ? 12000u : cable->max_ibus_ma;
    }
    if (pe != NULL) {
        for (uint8_t i = 0u; i < pe->peer_src_pdo_cnt; ++i) {
            uint32_t pdo = pe->peer_src_pdos[i];
            if (PD_PDO_GET_TYPE(pdo) == PD_PDO_TYPE_FIXED && PD_PDO_FIXED_MA(pdo) >= 5000u) {
                return 5000u;
            }
        }
    }
    return 3000u;
}
#endif

void vendor_vooc_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, bool use_pd_vdm,
                       uint16_t max_tier_watts, uint32_t now_ms)
{
    vendor_vooc_ctx_t *ctx;
    if (!fastchg_interlock_acquire_arena(il, arena, FASTCHG_ARENA_VOOC)) {
        return;
    }
    ctx = &arena->vooc;
    ctx->role            = (uint8_t)role;
    ctx->transport       = use_pd_vdm ? 1u : 0u;
    ctx->cell_arch       = 2u;
    ctx->tier_watts      = (max_tier_watts == 0u) ? 100u : max_tier_watts;
    ctx->target_mv       = 5000u;
    ctx->target_ma       = 2000u;
    ctx->auth_frame_step = 0u;
    ctx->auth_ok         = false;
    ctx->timer_ms        = now_ms;
    ctx->phase           = (role == FASTCHG_ROLE_SRC) ? VOOC_PH_SRC_SERVING : VOOC_PH_SNK_INQUIRE;
}

bool vendor_vooc_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_vooc_ctx_t *ctx;
    uint16_t svid;
    uint8_t cmd;

    if (arena == NULL || pe == NULL || prl == NULL || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    if (svid != PD_SVID_OPPO_VOOC) {
        return false;
    }
    ctx = &arena->vooc;
    cmd = (uint8_t)(vdos[0] & 0xFFu);

    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        FASTCHG_UNUSED(cable);
        if (cmd == VOOC_CMD_ADAPTER_INQUIRE && count >= 2u) {
            uint32_t chal[3];
            ctx->tier_watts = (uint16_t)(vdos[1] & 0xFFFFu);
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_VOOC)) {
                ctx->phase = VOOC_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                return true;
            }
            vendor_fill_nonce8(hal, now_ms, 0x22D91111UL, ctx->challenge);
            chal[0] = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_AUTH_CHALLENGE;
            chal[1] = fastchg_get_le32(&ctx->challenge[0]);
            chal[2] = fastchg_get_le32(&ctx->challenge[4]);
            ctx->phase    = VOOC_PH_SNK_AUTH;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, chal, 3u, sink_tx_ok, now_ms);
            return true;
        }
        if (cmd == VOOC_CMD_AUTH_CHALLENGE && count >= 3u && ctx->phase == VOOC_PH_SNK_AUTH) {
            uint8_t mac16[16], rx8[8];
            fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VOOC], ctx->challenge, 8u, mac16);
            fastchg_put_le32(&rx8[0], vdos[1]);
            fastchg_put_le32(&rx8[4], vdos[2]);
            ctx->auth_ok = fastchg_ct_memeq(rx8, mac16, 8u);
            fastchg_memzero_volatile(mac16, sizeof(mac16));
            if (ctx->auth_ok) {
                fastchg_bat_telemetry_t bat = { 8200u, 2000, 300, 50u, 2u, 8900u, 9000u };
                if (hal != NULL && hal->get_bat_telemetry != NULL) {
                    (void)hal->get_bat_telemetry(hal->user_ctx, &bat);
                }
                ctx->cell_arch = (bat.cell_count == 0u) ? 2u : bat.cell_count;
                vooc_tier_vi(ctx->tier_watts, ctx->cell_arch, &ctx->target_mv, &ctx->target_ma);
                ctx->phase    = VOOC_PH_SNK_CLOSED_LOOP;
                ctx->timer_ms = now_ms;
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
            } else {
                ctx->phase = VOOC_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
            }
            return true;
        }
        if (cmd == VOOC_CMD_TELEMETRY_LOOP) {
            ctx->timer_ms = now_ms;
            return true;
        }
        return true;
    }

#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
        if (fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
            return false;
        }
        if (cmd == VOOC_CMD_ADAPTER_INQUIRE) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_ADAPTER_INQUIRE;
            resp[1] = ctx->tier_watts;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == VOOC_CMD_AUTH_CHALLENGE && count >= 3u) {
            uint8_t mac16[16];
            uint32_t resp[3];
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_VOOC)) {
                ctx->phase = VOOC_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                return false;
            }
            fastchg_put_le32(&ctx->challenge[0], vdos[1]);
            fastchg_put_le32(&ctx->challenge[4], vdos[2]);
            fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VOOC], ctx->challenge, 8u, mac16);
            resp[0] = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_AUTH_CHALLENGE;
            resp[1] = fastchg_get_le32(&mac16[0]);
            resp[2] = fastchg_get_le32(&mac16[4]);
            ctx->auth_ok  = true;
            ctx->timer_ms = now_ms;
            fastchg_memzero_volatile(mac16, sizeof(mac16));
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 3u, true, now_ms);
            return true;
        }
        if (cmd == VOOC_CMD_TELEMETRY_LOOP && count >= 2u && ctx->auth_ok) {
            uint16_t max_mv, max_ma;
            uint16_t req_mv = (uint16_t)(vdos[1] >> 16);
            uint16_t req_ma = (uint16_t)(vdos[1] & 0xFFFFu);
            uint32_t ack = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_TELEMETRY_LOOP;
            vooc_tier_vi(ctx->tier_watts, 2u, &max_mv, &max_ma);
            if (req_mv > max_mv) { req_mv = max_mv; }
            if (req_ma > max_ma) { req_ma = max_ma; }
            if (cable != NULL && cable->present && !cable->vooc_special_id &&
                req_ma > cable->max_ibus_ma) {
                req_ma = cable->max_ibus_ma;
            } else if ((cable == NULL || !cable->present) && req_ma > 3000u) {
                req_ma = 3000u;
            }
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (req_mv > 5000u) { req_mv = 5000u; }
                if (req_ma > 3000u) { req_ma = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            ctx->target_mv = req_mv;
            ctx->target_ma = req_ma;
            ctx->timer_ms  = now_ms;
            if (hal != NULL && hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, req_mv, req_ma);
            }
            (void)pd_pe_send_uvdm(pe, prl, hal, &ack, 1u, true, now_ms);
            return true;
        }
        if (cmd == VOOC_CMD_STOP_FASTCHG) {
            ctx->auth_ok   = false;
            ctx->phase     = VOOC_PH_IDLE;
            ctx->target_mv = 5000u;
            ctx->target_ma = 2000u;
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
            if (hal != NULL && hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 3000u);
            }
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

uint32_t vendor_vooc_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma)
{
    vendor_vooc_ctx_t *ctx;
    FASTCHG_UNUSED(cable);
    FASTCHG_UNUSED(now_ms);

    if (arena == NULL || hal == NULL) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    ctx = &arena->vooc;

    /* PD VDM Transport Path */
    if (ctx->transport == 1u) {
#if FASTCHG_ENABLE_PD
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
            if (ctx->phase == VOOC_PH_SNK_INQUIRE && pe != NULL && pe->explicit_contract) {
                uint32_t req = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_ADAPTER_INQUIRE;
                if (pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                    ctx->timer_ms = now_ms;
                    ctx->phase    = VOOC_PH_SNK_CABLE_CHECK;
                    return 100u;
                }
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
                    ctx->phase = VOOC_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return 25u;
            }
            if (ctx->phase == VOOC_PH_SNK_CABLE_CHECK || ctx->phase == VOOC_PH_SNK_AUTH) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u)) {
                    ctx->phase = VOOC_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
            }
            if (ctx->phase == VOOC_PH_SNK_CLOSED_LOOP && ctx->auth_ok) {
                uint16_t eff_cma = vooc_snk_eff_cable_ma(cable, pe);
                uint32_t req_mv  = ctx->target_mv;
                uint32_t req_ma  = (ctx->target_ma > eff_cma) ? eff_cma : ctx->target_ma;
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    if (req_mv > 5000u) { req_mv = 5000u; }
                    if (req_ma > 3000u) { req_ma = 3000u; }
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                if (out_proto != NULL) { *out_proto = vooc_watts_to_proto(ctx->tier_watts); }
                if (out_mv    != NULL) { *out_mv    = req_mv; }
                if (out_ma    != NULL) { *out_ma    = req_ma; }

                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u) && pe != NULL) {
                    uint32_t tel[2];
                    tel[0] = ((uint32_t)PD_SVID_OPPO_VOOC << 16) | VOOC_CMD_TELEMETRY_LOOP;
                    tel[1] = (req_mv << 16) | (req_ma & 0xFFFFu);
                    if (pd_pe_send_uvdm(pe, prl, hal, tel, 2u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                        ctx->timer_ms = now_ms;
                    }
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
            }
        }
#if FASTCHG_ENABLE_VENDOR_SOURCE
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
            if (!ctx->auth_ok) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) {
                    ctx->phase = VOOC_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
            }
            /* Immediate active VBUS step-down + DIRECT_CHARGE clear on Shared-5V */
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                if (ctx->target_mv > 5000u || ctx->target_ma > 3000u) {
                    if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                    if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                    if (hal->src_set_vbus_mv_ma != NULL) {
                        (void)hal->src_set_vbus_mv_ma(hal->user_ctx, ctx->target_mv, ctx->target_ma);
                    }
                }
            }
            if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 1500u)) {
                ctx->auth_ok = false;
                ctx->phase   = VOOC_PH_IDLE;
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 3000u);
                }
                if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
                if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
                if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
            } else if (ctx->target_mv > 5000u || ctx->target_ma > 3000u ||
                       fastchg_interlock_has(il, FASTCHG_LOCK_DIRECT_CHARGE)) {
                if (out_proto != NULL) { *out_proto = vooc_watts_to_proto(ctx->tier_watts); }
                if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
                if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
            }
            return fastchg_time_remaining(now_ms, ctx->timer_ms, 1500u);
        }
#endif
#else
        FASTCHG_UNUSED(pe);
        FASTCHG_UNUSED(prl);
        FASTCHG_UNUSED(sink_tx_ok);
#endif
        return FASTCHG_WAIT_FOREVER_MS;
    }

    /* 10-Bit Synchronous 2-Wire (D+ CLK / D- DATA) Transport Path */
    if (hal->twowire_vooc_xfer == NULL) {
        ctx->phase = VOOC_PH_IDLE;
        fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
        return FASTCHG_WAIT_FOREVER_MS;
    }
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        uint16_t rx10 = 0u;
        if (ctx->phase == VOOC_PH_SNK_INQUIRE) {
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_TWOWIRE);
            }
            if (hal->twowire_vooc_xfer(hal->user_ctx, false,
                                       (uint16_t)VOOC_CMD_ADAPTER_INQUIRE,
                                       &rx10, 5000u) == FASTCHG_OK && (rx10 & 0xFFu) != 0u) {
                ctx->tier_watts      = (uint16_t)((rx10 & 0xFFu) * 5u);
                ctx->auth_frame_step = 0u;
#if FASTCHG_ENABLE_CRYPTO
                if (fastchg_key_store_has(keys, FASTCHG_KEY_VOOC)) {
                    ctx->phase = VOOC_PH_SNK_AUTH;
                    return 5u;
                }
#endif
                if (ctx->tier_watts >= 50u) {
                    ctx->phase = VOOC_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                ctx->auth_ok = true;
                ctx->phase   = VOOC_PH_SNK_CLOSED_LOOP;
                return 10u;
            }
            ctx->phase = VOOC_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
            return FASTCHG_WAIT_FOREVER_MS;
        }
#if FASTCHG_ENABLE_CRYPTO
        if (ctx->phase == VOOC_PH_SNK_AUTH) {
            uint8_t mac16[16];
            uint8_t step = ctx->auth_frame_step;
            bool step_ok = false;

            if (step == 0u) {
                vendor_fill_nonce8(hal, now_ms, 0x22D922D9UL, ctx->challenge);
            }
            if (step < 4u) {
                fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VOOC],
                                    ctx->challenge, (size_t)(step + 1u), mac16);
                if (hal->twowire_vooc_xfer(hal->user_ctx, false,
                                           (uint16_t)(0x0200u | ctx->challenge[step]),
                                           &rx10, 5000u) == FASTCHG_OK) {
                    step_ok = ((uint8_t)(rx10 & 0xFFu) == mac16[step]);
                }
                fastchg_memzero_volatile(mac16, sizeof(mac16));
            }
            if (!step_ok) {
                ctx->phase = VOOC_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VOOC);
                return FASTCHG_WAIT_FOREVER_MS;
            }
            ctx->auth_frame_step = (uint8_t)(step + 1u);
            if (ctx->auth_frame_step >= 4u) {
                ctx->auth_ok = true;
                ctx->phase   = VOOC_PH_SNK_CLOSED_LOOP;
                return 10u;
            }
            return 5u;
        }
#endif
        if (ctx->phase == VOOC_PH_SNK_CLOSED_LOOP) {
            fastchg_bat_telemetry_t bat = { 4100u, 4000, 300, 50u, 1u, 4450u, 6000u };
            uint16_t vbat_code;
            if (hal->get_bat_telemetry != NULL) {
                (void)hal->get_bat_telemetry(hal->user_ctx, &bat);
            }
            vooc_tier_vi(ctx->tier_watts, (bat.cell_count == 0u) ? 1u : bat.cell_count,
                         &ctx->target_mv, &ctx->target_ma);
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            if (bat.vbat_mv + 50u >= bat.max_vbat_mv && ctx->target_ma > 1500u) {
                ctx->target_ma = (uint16_t)(ctx->target_ma - 500u);
            }
            vbat_code = (uint16_t)((bat.vbat_mv / 50u) & 0xFFu);
            (void)hal->twowire_vooc_xfer(hal->user_ctx, false,
                                         (uint16_t)(0x0100u | vbat_code),
                                         &rx10, 4000u);
            if (out_proto != NULL) { *out_proto = vooc_watts_to_proto(ctx->tier_watts); }
            if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
            if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
            return 200u;
        }
    }
#if FASTCHG_ENABLE_VENDOR_SOURCE
    else if (ctx->phase == VOOC_PH_SRC_SERVING &&
             !fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
        uint16_t rx10 = 0u;
        uint16_t tx_default = (uint16_t)((ctx->tier_watts / 5u) & 0xFFu);
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            if (ctx->target_mv > 5000u || ctx->target_ma > 3000u) {
                if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, ctx->target_mv, ctx->target_ma);
                }
            }
            if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_VOOC_20W; }
            if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
            if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
        }
        if (hal->twowire_vooc_xfer(hal->user_ctx, true, tx_default, &rx10, 4000u) == FASTCHG_OK && rx10 > 0u) {
            uint8_t op = (uint8_t)((rx10 >> 8) & 0x03u);
            if (op == 0u && (rx10 & 0xFFu) == VOOC_CMD_ADAPTER_INQUIRE) {
                ctx->auth_frame_step = 0u;
                ctx->auth_ok         = false;
            }
#if FASTCHG_ENABLE_CRYPTO
            if (op == 2u && fastchg_key_store_has(keys, FASTCHG_KEY_VOOC)) {
                uint8_t step = (ctx->auth_frame_step < 4u) ? ctx->auth_frame_step : 0u;
                uint8_t mac16[16];
                uint16_t dummy_rx = 0u;
                ctx->challenge[step] = (uint8_t)(rx10 & 0xFFu);
                fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VOOC],
                                    ctx->challenge, (size_t)(step + 1u), mac16);
                (void)hal->twowire_vooc_xfer(hal->user_ctx, true,
                                             (uint16_t)(0x0200u | mac16[step]), &dummy_rx, 4000u);
                fastchg_memzero_volatile(mac16, sizeof(mac16));
                ctx->auth_frame_step = (uint8_t)(step + 1u);
                if (ctx->auth_frame_step >= 4u) {
                    ctx->auth_ok         = true;
                    ctx->auth_frame_step = 0u;
                }
                return 5u;
            }
#endif
            if (op == 1u && (ctx->auth_ok || ctx->tier_watts < 50u)) {
                uint32_t vbat_reported = (uint32_t)(rx10 & 0xFFu) * 50u;
                if (vbat_reported >= 3000u && vbat_reported <= 10000u && hal->src_set_vbus_mv_ma != NULL) {
                    uint32_t track_mv = vbat_reported + 350u;
                    uint16_t max_mv, max_ma;
                    vooc_tier_vi(ctx->tier_watts, (vbat_reported > 5000u) ? 2u : 1u, &max_mv, &max_ma);
                    if (track_mv > max_mv) { track_mv = max_mv; }
                    if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                        if (track_mv > 5000u) { track_mv = 5000u; }
                        if (max_ma > 3000u)   { max_ma   = 3000u; }
                        fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                    } else {
                        fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                    }
                    ctx->target_mv = (uint16_t)track_mv;
                    ctx->target_ma = max_ma;
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, track_mv, max_ma);
                    if (out_proto != NULL) {
                        *out_proto = fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)
                                     ? FASTCHG_PROTO_VOOC_20W
                                     : vooc_watts_to_proto(ctx->tier_watts);
                    }
                    if (out_mv != NULL) { *out_mv = track_mv; }
                    if (out_ma != NULL) { *out_ma = max_ma; }
                }
            }
        }
        return 200u;
    }
#endif
    FASTCHG_UNUSED(keys);
    return FASTCHG_WAIT_FOREVER_MS;
}

#else
typedef int fastchg_vendor_vooc_disabled_tu;
#endif /* FASTCHG_ENABLE_VOOC */
