/**
 * @file vendor_vivo_fc.c
 * @brief Bidirectional (Sink + Source) vivo / iQOO FlashCharge & Super
 *        FlashCharge Engine:
 *        - Dual transport: 120 us 1-Wire pulse framing + USB-PD VDM (SVID 0x2D95)
 *        - All power tiers: 22.5W (10V/2.25A), 33W (11V/3A), 44W (11V/4A),
 *          55W/66W (11V/6A), 80W (20V/4A), 120W (20V/6A), 200W (20V/10A)
 *        - Immediate active Source 5V/3A clamping + `DIRECT_CHARGE` auto-clear
 *          (never re-latches `DIRECT_CHARGE` while `FASTCHG_LOCK_SHARED_5V` is set)
 *        - AES-128-CMAC challenge-response & 500ms closed-loop step regulation.
 */
#include "fastchg/vendor.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_VIVO

enum {
    VIVO_PH_IDLE = 0,
    VIVO_PH_SNK_HANDSHAKE,
    VIVO_PH_SNK_WAIT_PWR,
    VIVO_PH_SNK_AUTH,
    VIVO_PH_SNK_ACTIVE,
    VIVO_PH_SRC_SERVING
};

static void vivo_dw_to_vi(uint16_t dw, const fastchg_cable_info_t *cable,
                          const pd_pe_t *pe, bool is_snk,
                          uint16_t *mv, uint16_t *ma, fastchg_proto_t *proto)
{
    uint16_t cmax = 3000u;
    if (cable != NULL && cable->present) {
        cmax = cable->max_ibus_ma;
    } else if (is_snk) {
#if FASTCHG_ENABLE_PD
        if (pe != NULL) {
            for (uint8_t i = 0u; i < pe->peer_src_pdo_cnt; ++i) {
                uint32_t pdo = pe->peer_src_pdos[i];
                if (PD_PDO_GET_TYPE(pdo) == PD_PDO_TYPE_FIXED && PD_PDO_FIXED_MA(pdo) >= 5000u) {
                    cmax = 5000u;
                    break;
                }
            }
        } else {
            cmax = 4000u; /* Dedicated 1-Wire USB-A/C vivo cable default */
        }
#else
        FASTCHG_UNUSED(pe);
        cmax = 4000u;
#endif
    }

    if (dw >= 2000u && cmax >= 10000u) {
        *mv = 20000u; *ma = 10000u; *proto = FASTCHG_PROTO_VIVO_SFC_200W;
    } else if (dw >= 1200u && cmax >= 6000u) {
        *mv = 20000u; *ma = 6000u;  *proto = FASTCHG_PROTO_VIVO_SFC_120W;
    } else if (dw >= 800u && cmax >= 4000u) {
        *mv = 20000u; *ma = 4000u;  *proto = FASTCHG_PROTO_VIVO_SFC_80W;
    } else if (dw >= 660u && cmax >= 6000u) {
        *mv = 11000u; *ma = 6000u;  *proto = FASTCHG_PROTO_VIVO_SFC_66W;
    } else if (dw >= 440u && cmax >= 4000u) {
        *mv = 11000u; *ma = 4000u;  *proto = FASTCHG_PROTO_VIVO_FC_44W;
    } else if (dw >= 330u) {
        *mv = 11000u; *ma = 3000u;  *proto = FASTCHG_PROTO_VIVO_FC_33W;
    } else {
        *mv = 10000u; *ma = 2250u;  *proto = FASTCHG_PROTO_VIVO_FC_22P5W;
    }
}

void vendor_vivo_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, bool use_pd_vdm,
                       uint16_t max_tier_dw, uint32_t now_ms)
{
    vendor_vivo_ctx_t *ctx;
    if (!fastchg_interlock_acquire_arena(il, arena, FASTCHG_ARENA_VIVO)) {
        return;
    }
    ctx = &arena->vivo;
    ctx->role          = (uint8_t)role;
    ctx->transport     = use_pd_vdm ? 1u : 0u;
    ctx->tier_decawatt = (max_tier_dw == 0u) ? 1200u : max_tier_dw;
    ctx->auth_ok       = 0u;
    ctx->target_mv     = 5000u;
    ctx->target_ma     = 2000u;
    ctx->timer_ms      = now_ms;
    ctx->phase         = (role == FASTCHG_ROLE_SRC) ? VIVO_PH_SRC_SERVING : VIVO_PH_SNK_HANDSHAKE;
}

bool vendor_vivo_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_CRYPTO
    vendor_vivo_ctx_t *ctx;
    uint16_t svid;
    uint8_t cmd;

    if (arena == NULL || pe == NULL || prl == NULL || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    if (svid != PD_SVID_VIVO) {
        return false;
    }
    ctx = &arena->vivo;
    cmd = (uint8_t)(vdos[0] & 0xFFu);

    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        FASTCHG_UNUSED(cable);
        if (cmd == VIVO_CMD_GET_MAX_POWER && count >= 2u) {
            uint32_t auth[3];
            ctx->tier_decawatt = (uint16_t)(vdos[1] & 0xFFFFu);
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_VIVO)) {
                ctx->phase = VIVO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
                return true;
            }
            vendor_fill_nonce8(hal, now_ms, 0x2D95BEEFUL, ctx->nonce);
            auth[0] = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_AUTH_NONCE;
            auth[1] = fastchg_get_le32(&ctx->nonce[0]);
            auth[2] = fastchg_get_le32(&ctx->nonce[4]);
            ctx->phase    = VIVO_PH_SNK_AUTH;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, auth, 3u, sink_tx_ok, now_ms);
            return true;
        }
        if (cmd == VIVO_CMD_AUTH_NONCE && count >= 3u && ctx->phase == VIVO_PH_SNK_AUTH) {
            uint8_t mac16[16], rx8[8];
            fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VIVO], ctx->nonce, 8u, mac16);
            fastchg_put_le32(&rx8[0], vdos[1]);
            fastchg_put_le32(&rx8[4], vdos[2]);
            ctx->auth_ok = fastchg_ct_memeq(rx8, mac16, 8u) ? 1u : 0u;
            fastchg_memzero_volatile(mac16, sizeof(mac16));
            if (ctx->auth_ok != 0u) {
                ctx->phase    = VIVO_PH_SNK_ACTIVE;
                ctx->timer_ms = now_ms;
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
            } else {
                ctx->phase = VIVO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
            }
            return true;
        }
        if (cmd == VIVO_CMD_SET_VI_STEP || cmd == VIVO_CMD_KEEPALIVE) {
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
        if (cmd == VIVO_CMD_GET_MAX_POWER) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_GET_MAX_POWER;
            resp[1] = ctx->tier_decawatt;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (cmd == VIVO_CMD_AUTH_NONCE && count >= 3u) {
            uint8_t mac16[16];
            uint32_t resp[3];
            if (!fastchg_key_store_has(keys, FASTCHG_KEY_VIVO)) {
                ctx->phase = VIVO_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
                return false;
            }
            fastchg_put_le32(&ctx->nonce[0], vdos[1]);
            fastchg_put_le32(&ctx->nonce[4], vdos[2]);
            fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VIVO], ctx->nonce, 8u, mac16);
            resp[0] = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_AUTH_NONCE;
            resp[1] = fastchg_get_le32(&mac16[0]);
            resp[2] = fastchg_get_le32(&mac16[4]);
            ctx->auth_ok  = 1u;
            ctx->timer_ms = now_ms;
            fastchg_memzero_volatile(mac16, sizeof(mac16));
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 3u, true, now_ms);
            return true;
        }
        if (cmd == VIVO_CMD_SET_VI_STEP && count >= 2u && ctx->auth_ok != 0u) {
            fastchg_proto_t dp;
            uint16_t max_mv, max_ma;
            uint16_t req_mv = (uint16_t)(vdos[1] >> 16);
            uint16_t req_ma = (uint16_t)(vdos[1] & 0xFFFFu);
            uint32_t ack = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_SET_VI_STEP;
            vivo_dw_to_vi(ctx->tier_decawatt, cable, pe, false, &max_mv, &max_ma, &dp);
            if (req_mv > max_mv) { req_mv = max_mv; }
            if (req_ma > max_ma) { req_ma = max_ma; }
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
        if (cmd == VIVO_CMD_KEEPALIVE && ctx->auth_ok != 0u) {
            uint32_t ack = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_KEEPALIVE;
            ctx->timer_ms = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, &ack, 1u, true, now_ms);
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

uint32_t vendor_vivo_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma)
{
    vendor_vivo_ctx_t *ctx;
    fastchg_proto_t p = FASTCHG_PROTO_VIVO_FC_33W;

    if (arena == NULL || hal == NULL) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    ctx = &arena->vivo;

    if (ctx->transport == 1u) {
#if FASTCHG_ENABLE_PD
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
            if (ctx->phase == VIVO_PH_SNK_HANDSHAKE && pe != NULL && pe->explicit_contract) {
                uint32_t req = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_GET_MAX_POWER;
                if (pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                    ctx->timer_ms = now_ms;
                    ctx->phase    = VIVO_PH_SNK_WAIT_PWR;
                    return 100u;
                }
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
                    ctx->phase = VIVO_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return 25u;
            }
            if (ctx->phase == VIVO_PH_SNK_WAIT_PWR || ctx->phase == VIVO_PH_SNK_AUTH) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u)) {
                    ctx->phase = VIVO_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
            }
            if (ctx->phase == VIVO_PH_SNK_ACTIVE && ctx->auth_ok != 0u) {
                vivo_dw_to_vi(ctx->tier_decawatt, cable, pe, true, &ctx->target_mv, &ctx->target_ma, &p);
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                    if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                if (out_proto != NULL) { *out_proto = p; }
                if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
                if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }

                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u) && pe != NULL) {
                    uint32_t vi[2];
                    vi[0] = ((uint32_t)PD_SVID_VIVO << 16) | VIVO_CMD_SET_VI_STEP;
                    vi[1] = ((uint32_t)ctx->target_mv << 16) | ctx->target_ma;
                    if (pd_pe_send_uvdm(pe, prl, hal, vi, 2u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                        ctx->timer_ms = now_ms;
                    }
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
            }
        }
#if FASTCHG_ENABLE_VENDOR_SOURCE
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
            if (ctx->auth_ok == 0u) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) {
                    ctx->phase = VIVO_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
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
            if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 2000u)) {
                ctx->auth_ok = 0u;
                ctx->phase   = VIVO_PH_IDLE;
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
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
                uint16_t dmv, dma;
                vivo_dw_to_vi(ctx->tier_decawatt, cable, pe, false, &dmv, &dma, &p);
                if (out_proto != NULL) { *out_proto = p; }
                if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
                if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
            }
            return fastchg_time_remaining(now_ms, ctx->timer_ms, 2000u);
        }
#endif
#else
        FASTCHG_UNUSED(pe);
        FASTCHG_UNUSED(prl);
        FASTCHG_UNUSED(sink_tx_ok);
#endif
        FASTCHG_UNUSED(keys);
        FASTCHG_UNUSED(now_ms);
        return FASTCHG_WAIT_FOREVER_MS;
    }

    /* 120 us 1-Wire Transport Path */
    if (hal->onewire_transceive == NULL) {
        ctx->phase = VIVO_PH_IDLE;
        fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
        return FASTCHG_WAIT_FOREVER_MS;
    }
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        if (ctx->phase == VIVO_PH_SNK_HANDSHAKE) {
            uint8_t tx[4] = { VIVO_CMD_GET_MAX_POWER, 0x01u, 0x00u, 0x00u };
            uint8_t rx[16];
            uint16_t rx_len = 0u;
            tx[3] = fastchg_crc8_ufcs(tx, 3u);
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
            }
            if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                        tx, 4u, rx, sizeof(rx), &rx_len, 6000u) == FASTCHG_OK &&
                rx_len >= 4u && fastchg_crc8_ufcs(rx, 3u) == rx[3]) {
                ctx->tier_decawatt = fastchg_get_be16(&rx[1]);
#if FASTCHG_ENABLE_CRYPTO
                if (fastchg_key_store_has(keys, FASTCHG_KEY_VIVO)) {
                    ctx->phase = VIVO_PH_SNK_AUTH;
                    return 10u;
                }
#endif
                if (ctx->tier_decawatt >= 660u) {
                    ctx->phase = VIVO_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                ctx->auth_ok  = 1u;
                ctx->phase    = VIVO_PH_SNK_ACTIVE;
                ctx->timer_ms = now_ms;
                return 10u;
            }
            ctx->phase = VIVO_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
            return FASTCHG_WAIT_FOREVER_MS;
        }
#if FASTCHG_ENABLE_CRYPTO
        if (ctx->phase == VIVO_PH_SNK_AUTH) {
            uint8_t tx[10], rx[12], mac16[16];
            uint16_t rx_len = 0u;
            vendor_fill_nonce8(hal, now_ms, 0x2D951200UL, ctx->nonce);
            tx[0] = VIVO_CMD_AUTH_NONCE;
            for (unsigned i = 0u; i < 8u; ++i) { tx[1u + i] = ctx->nonce[i]; }
            tx[9] = fastchg_crc8_ufcs(tx, 9u);
            fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VIVO], ctx->nonce, 8u, mac16);
            if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                        tx, 10u, rx, sizeof(rx), &rx_len, 8000u) == FASTCHG_OK &&
                rx_len >= 10u && rx[0] == VIVO_CMD_AUTH_NONCE &&
                fastchg_crc8_ufcs(rx, 9u) == rx[9] &&
                fastchg_ct_memeq(&rx[1], mac16, 8u)) {
                ctx->auth_ok  = 1u;
                ctx->phase    = VIVO_PH_SNK_ACTIVE;
                ctx->timer_ms = now_ms;
                fastchg_memzero_volatile(mac16, sizeof(mac16));
                return 10u;
            }
            fastchg_memzero_volatile(mac16, sizeof(mac16));
            ctx->phase = VIVO_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_VIVO);
            return FASTCHG_WAIT_FOREVER_MS;
        }
#endif
        if (ctx->phase == VIVO_PH_SNK_ACTIVE) {
            uint8_t tx[6], rx[8];
            uint16_t rx_len = 0u;
            vivo_dw_to_vi(ctx->tier_decawatt, cable, NULL, true, &ctx->target_mv, &ctx->target_ma, &p);
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            tx[0] = VIVO_CMD_SET_VI_STEP;
            fastchg_put_be16(&tx[1], ctx->target_mv);
            fastchg_put_be16(&tx[3], ctx->target_ma);
            tx[5] = fastchg_crc8_ufcs(tx, 5u);
            (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                          tx, 6u, rx, sizeof(rx), &rx_len, 5000u);
            if (out_proto != NULL) { *out_proto = p; }
            if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
            if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
            return 500u;
        }
    }
#if FASTCHG_ENABLE_VENDOR_SOURCE
    else if (ctx->phase == VIVO_PH_SRC_SERVING &&
             !fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
        uint8_t rx[16], tx[12];
        uint16_t rx_len = 0u;
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            if (ctx->target_mv > 5000u || ctx->target_ma > 3000u) {
                if (ctx->target_mv > 5000u) { ctx->target_mv = 5000u; }
                if (ctx->target_ma > 3000u) { ctx->target_ma = 3000u; }
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, ctx->target_mv, ctx->target_ma);
                }
            }
            if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_VIVO_FC_22P5W; }
            if (out_mv    != NULL) { *out_mv    = ctx->target_mv; }
            if (out_ma    != NULL) { *out_ma    = ctx->target_ma; }
        }
        if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                    NULL, 0u, rx, sizeof(rx), &rx_len, 2000u) == FASTCHG_OK &&
            rx_len >= 4u && fastchg_crc8_ufcs(rx, (size_t)(rx_len - 1u)) == rx[rx_len - 1u]) {
            if (rx[0] == VIVO_CMD_GET_MAX_POWER) {
                tx[0] = VIVO_CMD_GET_MAX_POWER;
                fastchg_put_be16(&tx[1], ctx->tier_decawatt);
                tx[3] = fastchg_crc8_ufcs(tx, 3u);
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                              tx, 4u, NULL, 0u, NULL, 2000u);
            }
#if FASTCHG_ENABLE_CRYPTO
            else if (rx[0] == VIVO_CMD_AUTH_NONCE && rx_len >= 10u &&
                     fastchg_key_store_has(keys, FASTCHG_KEY_VIVO)) {
                uint8_t mac16[16];
                fastchg_aes128_cmac(hal, keys->keys[FASTCHG_KEY_VIVO], &rx[1], 8u, mac16);
                tx[0] = VIVO_CMD_AUTH_NONCE;
                for (unsigned i = 0u; i < 8u; ++i) { tx[1u + i] = mac16[i]; }
                tx[9] = fastchg_crc8_ufcs(tx, 9u);
                fastchg_memzero_volatile(mac16, sizeof(mac16));
                ctx->auth_ok = 1u;
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                              tx, 10u, NULL, 0u, NULL, 2000u);
            }
#endif
            else if (rx[0] == VIVO_CMD_SET_VI_STEP && rx_len >= 6u &&
                     (ctx->auth_ok != 0u || ctx->tier_decawatt < 660u)) {
                uint16_t max_mv, max_ma;
                uint16_t req_mv = fastchg_get_be16(&rx[1]);
                uint16_t req_ma = fastchg_get_be16(&rx[3]);
                vivo_dw_to_vi(ctx->tier_decawatt, cable, NULL, false, &max_mv, &max_ma, &p);
                if (req_mv > max_mv) { req_mv = max_mv; }
                if (req_ma > max_ma) { req_ma = max_ma; }
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    if (req_mv > 5000u) { req_mv = 5000u; }
                    if (req_ma > 3000u) { req_ma = 3000u; }
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                ctx->target_mv = req_mv;
                ctx->target_ma = req_ma;
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, req_mv, req_ma);
                }
                tx[0] = VIVO_CMD_SET_VI_STEP;
                tx[1] = 0x00u;
                tx[2] = 0x00u;
                tx[3] = fastchg_crc8_ufcs(tx, 3u);
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_VIVO,
                                              tx, 4u, NULL, 0u, NULL, 1500u);
                if (out_proto != NULL) {
                    *out_proto = fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)
                                 ? FASTCHG_PROTO_VIVO_FC_22P5W : p;
                }
                if (out_mv != NULL) { *out_mv = req_mv; }
                if (out_ma != NULL) { *out_ma = req_ma; }
            }
        }
        return 25u;
    }
#endif
    FASTCHG_UNUSED(keys);
    FASTCHG_UNUSED(cable);
    FASTCHG_UNUSED(now_ms);
    return FASTCHG_WAIT_FOREVER_MS;
}

#else
typedef int fastchg_vendor_vivo_disabled_tu;
#endif /* FASTCHG_ENABLE_VIVO */
