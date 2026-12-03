/**
 * @file vendor_huawei_scp.c
 * @brief Bidirectional (Sink + Source) Huawei / Honor SuperCharge Protocol (SCP):
 *        - 1-Wire SBRRD(0x0B)/SBRWR(0x0C) & MBRRD(0x1B)/MBRWR(0x1C) with CRC-8(0x9C)
 *        - USB-PD UVDM (SVID 0x12D1) dual transport with cable rating enforcement,
 *          dynamic `SCP_REG_VOUT_SET_H` updates, and 2s Source watchdog
 *        - Immediate active Source & Sink 5V/3A clamping + `DIRECT_CHARGE` auto-clear
 *          (never re-latches `DIRECT_CHARGE` while `FASTCHG_LOCK_SHARED_5V` is set)
 *        - LV-SCP (4.5V/5A 22.5W & 5V/5A 25W) and HV-SCP (10V/4A 40W, 11V/6A 66W,
 *          20V/5A 100W, 20V/6.75A 135W)
 *        - Automatic `SCP_REG_CABLE_R` IR-drop compensation & `SCP_REG_INSIDE_TEMP` OTP.
 */
#include "fastchg/vendor.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_SCP

enum {
    SCP_PH_IDLE = 0,
    SCP_PH_SNK_READ_TYPE,
    SCP_PH_SNK_WAIT_VDM,
    SCP_PH_SNK_CONFIG_OUT,
    SCP_PH_SNK_MONITOR,
    SCP_PH_SRC_SERVING
};

static bool scp_sbr_read(const fastchg_hal_t *hal, uint8_t reg, uint8_t *out_val)
{
    uint8_t tx[3];
    uint8_t rx[4];
    uint16_t rx_len = 0u;
    if (hal == NULL || hal->onewire_transceive == NULL || out_val == NULL) {
        return false;
    }
    tx[0] = SCP_CMD_SBRRD;
    tx[1] = reg;
    tx[2] = fastchg_crc8_scp(tx, 2u);
    if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                tx, 3u, rx, sizeof(rx), &rx_len, 5000u) != FASTCHG_OK ||
        rx_len < 3u || rx[0] != SCP_ACK_OK) {
        return false;
    }
    if (fastchg_crc8_scp(rx, 2u) != rx[2]) {
        return false;
    }
    *out_val = rx[1];
    return true;
}

static bool scp_mbr_write(const fastchg_hal_t *hal, uint8_t start_reg,
                          const uint8_t *vals, uint8_t count)
{
    uint8_t tx[16];
    uint8_t rx[4];
    uint16_t rx_len = 0u;
    if (hal == NULL || hal->onewire_transceive == NULL || vals == NULL ||
        count == 0u || count > 10u) {
        return false;
    }
    tx[0] = SCP_CMD_MBRWR;
    tx[1] = start_reg;
    tx[2] = count;
    for (uint8_t i = 0u; i < count; ++i) {
        tx[3u + i] = vals[i];
    }
    tx[3u + count] = fastchg_crc8_scp(tx, (size_t)(3u + count));
    if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                tx, (uint16_t)(4u + count), rx, sizeof(rx),
                                &rx_len, 6000u) != FASTCHG_OK ||
        rx_len < 2u || rx[0] != SCP_ACK_OK) {
        return false;
    }
    return fastchg_crc8_scp(rx, 1u) == rx[1];
}

static void scp_select_vi(uint16_t tier_w, const fastchg_cable_info_t *cable,
                          const pd_pe_t *pe, bool is_snk, bool is_pd_vdm,
                          uint16_t *mv, uint16_t *ma, uint8_t *is_hv)
{
    uint16_t cmax = 3000u;
    if (cable != NULL && cable->present) {
        cmax = cable->max_ibus_ma;
    } else if (!is_pd_vdm) {
        cmax = 5000u; /* Dedicated USB-A/C purple/orange SCP cable baseline */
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
        }
#else
        FASTCHG_UNUSED(pe);
#endif
    }

    if      (tier_w >= 135u && cmax >= 6750u) { *mv = 20000u; *ma = 6750u; *is_hv = 1u; }
    else if (tier_w >= 100u && cmax >= 5000u) { *mv = 20000u; *ma = 5000u; *is_hv = 1u; }
    else if (tier_w >= 66u  && cmax >= 6000u) { *mv = 11000u; *ma = 6000u; *is_hv = 1u; }
    else if (tier_w >= 40u)                   { *mv = 10000u; *ma = (cmax < 4000u) ? cmax : 4000u; *is_hv = 1u; }
    else if (tier_w >= 25u)                   { *mv = 5000u;  *ma = (cmax < 5000u) ? cmax : 5000u; *is_hv = 0u; }
    else                                      { *mv = 4500u;  *ma = (cmax < 5000u) ? cmax : 5000u; *is_hv = 0u; }
}

static uint32_t scp_calc_comp_mv(uint16_t set_mv, uint16_t set_ma,
                                 uint16_t cable_mohm, const fastchg_interlock_t *il,
                                 uint8_t *io_is_hv)
{
    if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
        if (io_is_hv != NULL) {
            *io_is_hv = 0u;
        }
        return (set_mv < 5000u) ? set_mv : 5000u;
    }
    return fastchg_math_cable_comp_mv(set_mv, set_ma, cable_mohm, 450u);
}

void vendor_scp_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                      fastchg_role_t role, bool use_pd_vdm,
                      uint16_t max_tier_watts, uint32_t now_ms)
{
    vendor_scp_ctx_t *ctx;
    if (!fastchg_interlock_acquire_arena(il, arena, FASTCHG_ARENA_SCP)) {
        return;
    }
    ctx = &arena->scp;
    ctx->role       = (uint8_t)role;
    ctx->transport  = use_pd_vdm ? 1u : 0u;
    ctx->tier_watts = (max_tier_watts == 0u) ? 66u : max_tier_watts;
    ctx->cable_mohm = 100u;
    ctx->adp_temp_c = 30u;
    ctx->applied_mv = 0u;
    ctx->auth_ok    = 0u;
    ctx->timer_ms   = now_ms;
    scp_select_vi(ctx->tier_watts, NULL, NULL, role == FASTCHG_ROLE_SNK, use_pd_vdm,
                  &ctx->set_mv, &ctx->set_ma, &ctx->is_hv_scp);
    ctx->phase      = (role == FASTCHG_ROLE_SRC) ? SCP_PH_SRC_SERVING : SCP_PH_SNK_READ_TYPE;
}

bool vendor_scp_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                        const fastchg_hal_t *hal, fastchg_interlock_t *il,
                        const fastchg_key_store_t *keys,
                        const fastchg_cable_info_t *cable, bool sink_tx_ok,
                        const uint32_t *vdos, uint8_t count, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD
    vendor_scp_ctx_t *ctx;
    uint16_t svid;
    uint8_t op;

    FASTCHG_UNUSED(keys);
    if (arena == NULL || pe == NULL || prl == NULL || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    if (svid != PD_SVID_HUAWEI) {
        return false;
    }
    ctx = &arena->scp;
    op  = (uint8_t)(vdos[0] & 0xFFu);

    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        if (op == SCP_REG_MAX_PWR && count >= 2u) {
            uint32_t set_cmd[2];
            uint32_t comp_mv;
            ctx->tier_watts = (uint16_t)(vdos[1] & 0xFFFFu);
            ctx->cable_mohm = (uint16_t)(vdos[1] >> 16);
            scp_select_vi(ctx->tier_watts, cable, pe, true, true,
                          &ctx->set_mv, &ctx->set_ma, &ctx->is_hv_scp);
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (ctx->set_ma > 3000u) { ctx->set_ma = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            comp_mv = scp_calc_comp_mv(ctx->set_mv, ctx->set_ma, ctx->cable_mohm, il, &ctx->is_hv_scp);
            set_cmd[0] = ((uint32_t)PD_SVID_HUAWEI << 16) | SCP_REG_VOUT_SET_H;
            set_cmd[1] = (comp_mv << 16) | ctx->set_ma;
            ctx->applied_mv = (uint16_t)comp_mv;
            ctx->auth_ok    = 1u;
            ctx->phase      = SCP_PH_SNK_MONITOR;
            ctx->timer_ms   = now_ms;
            (void)pd_pe_send_uvdm(pe, prl, hal, set_cmd, 2u, sink_tx_ok, now_ms);
            return true;
        }
        if (op == SCP_REG_VOUT_SET_H) {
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
        if (op == SCP_REG_MAX_PWR) {
            uint32_t resp[2];
            ctx->timer_ms = now_ms;
            resp[0] = ((uint32_t)PD_SVID_HUAWEI << 16) | SCP_REG_MAX_PWR;
            resp[1] = ((uint32_t)ctx->cable_mohm << 16) | ctx->tier_watts;
            (void)pd_pe_send_uvdm(pe, prl, hal, resp, 2u, true, now_ms);
            return true;
        }
        if (op == SCP_REG_VOUT_SET_H && count >= 2u) {
            uint16_t max_mv, max_ma;
            uint8_t dummy_hv;
            uint16_t vset = (uint16_t)(vdos[1] >> 16);
            uint16_t iset = (uint16_t)(vdos[1] & 0xFFFFu);
            uint32_t ack = ((uint32_t)PD_SVID_HUAWEI << 16) | SCP_REG_VOUT_SET_H;
            scp_select_vi(ctx->tier_watts, cable, pe, false, true, &max_mv, &max_ma, &dummy_hv);
            if (vset > (uint16_t)(max_mv + 450u)) { vset = (uint16_t)(max_mv + 450u); }
            if (iset > max_ma)                    { iset = max_ma; }
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (vset > 5000u) { vset = 5000u; }
                if (iset > 3000u) { iset = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            ctx->set_mv     = vset;
            ctx->set_ma     = iset;
            ctx->applied_mv = vset;
            ctx->is_hv_scp  = (vset >= 8000u) ? 1u : 0u;
            ctx->auth_ok    = 1u;
            ctx->timer_ms   = now_ms;
            if (hal != NULL && hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, vset, iset);
            }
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

uint32_t vendor_scp_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         fastchg_cable_info_t *cable, bool sink_tx_ok,
                         int16_t local_temp_deci_c, uint32_t now_ms,
                         fastchg_proto_t *out_proto, uint32_t *out_mv, uint32_t *out_ma)
{
    vendor_scp_ctx_t *ctx;
    FASTCHG_UNUSED(keys);

    if (arena == NULL || hal == NULL) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    ctx = &arena->scp;

    /* PD VDM 0x12D1 Transport */
    if (ctx->transport == 1u) {
#if FASTCHG_ENABLE_PD
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
            if (ctx->phase == SCP_PH_SNK_READ_TYPE && pe != NULL && pe->explicit_contract) {
                uint32_t req = ((uint32_t)PD_SVID_HUAWEI << 16) | SCP_REG_MAX_PWR;
                if (pd_pe_send_uvdm(pe, prl, hal, &req, 1u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                    ctx->timer_ms = now_ms;
                    ctx->phase    = SCP_PH_SNK_WAIT_VDM;
                    return 100u;
                }
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
                    ctx->phase = SCP_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return 25u;
            }
            if (ctx->phase == SCP_PH_SNK_WAIT_VDM) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 250u)) {
                    ctx->phase = SCP_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 250u);
            }
            if (ctx->phase == SCP_PH_SNK_MONITOR) {
                uint32_t comp_mv;
                scp_select_vi(ctx->tier_watts, cable, pe, true, true,
                              &ctx->set_mv, &ctx->set_ma, &ctx->is_hv_scp);
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    if (ctx->set_ma > 3000u) { ctx->set_ma = 3000u; }
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                comp_mv = scp_calc_comp_mv(ctx->set_mv, ctx->set_ma, ctx->cable_mohm, il, &ctx->is_hv_scp);
                if ((ctx->applied_mv != (uint16_t)comp_mv ||
                     fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) && pe != NULL) {
                    uint32_t set_cmd[2];
                    set_cmd[0] = ((uint32_t)PD_SVID_HUAWEI << 16) | SCP_REG_VOUT_SET_H;
                    set_cmd[1] = (comp_mv << 16) | ctx->set_ma;
                    if (pd_pe_send_uvdm(pe, prl, hal, set_cmd, 2u, sink_tx_ok, now_ms) == FASTCHG_OK) {
                        ctx->applied_mv = (uint16_t)comp_mv;
                        ctx->timer_ms   = now_ms;
                    }
                }
                if (out_proto != NULL) {
                    *out_proto = ctx->is_hv_scp ? FASTCHG_PROTO_SCP_HV : FASTCHG_PROTO_SCP_LV;
                }
                if (out_mv != NULL) { *out_mv = comp_mv; }
                if (out_ma != NULL) { *out_ma = ctx->set_ma; }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
            }
        }
#if FASTCHG_ENABLE_VENDOR_SOURCE
        if (ctx->role == (uint8_t)FASTCHG_ROLE_SRC) {
            if (ctx->auth_ok == 0u) {
                if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 500u)) {
                    ctx->phase = SCP_PH_IDLE;
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
                return fastchg_time_remaining(now_ms, ctx->timer_ms, 500u);
            }
            /* Immediate active VBUS step-down + DIRECT_CHARGE clear on Shared-5V */
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                if (ctx->set_mv > 5000u || ctx->set_ma > 3000u) {
                    if (ctx->set_mv > 5000u) { ctx->set_mv = 5000u; }
                    if (ctx->set_ma > 3000u) { ctx->set_ma = 3000u; }
                    ctx->applied_mv = ctx->set_mv;
                    ctx->is_hv_scp  = 0u;
                    if (hal->src_set_vbus_mv_ma != NULL) {
                        (void)hal->src_set_vbus_mv_ma(hal->user_ctx, ctx->set_mv, ctx->set_ma);
                    }
                }
            }
            if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 2000u)) {
                ctx->auth_ok = 0u;
                ctx->phase   = SCP_PH_IDLE;
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 3000u);
                }
                if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_PD_SPR; }
            } else if (out_proto != NULL) {
                *out_proto = ctx->is_hv_scp ? FASTCHG_PROTO_SCP_HV : FASTCHG_PROTO_SCP_LV;
            }
            if (out_mv != NULL) { *out_mv = ctx->set_mv; }
            if (out_ma != NULL) { *out_ma = ctx->set_ma; }
            return fastchg_time_remaining(now_ms, ctx->timer_ms, 2000u);
        }
#endif
#else
        FASTCHG_UNUSED(pe);
        FASTCHG_UNUSED(prl);
        FASTCHG_UNUSED(sink_tx_ok);
#endif
        return FASTCHG_WAIT_FOREVER_MS;
    }

    /* 1-Wire SBR/MBR Transport */
    if (ctx->role == (uint8_t)FASTCHG_ROLE_SNK) {
        if (ctx->phase == SCP_PH_SNK_READ_TYPE) {
            uint8_t type0 = 0u, max_pwr = 0u, cr_half = 50u;
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
            }
            if (!scp_sbr_read(hal, SCP_REG_ADP_TYPE0, &type0) || (type0 & 0x10u) == 0u) {
                ctx->phase = SCP_PH_IDLE;
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                return FASTCHG_WAIT_FOREVER_MS;
            }
            (void)scp_sbr_read(hal, SCP_REG_MAX_PWR, &max_pwr);
            if (scp_sbr_read(hal, SCP_REG_CABLE_R, &cr_half)) {
                ctx->cable_mohm = (uint16_t)((uint16_t)cr_half * 2u);
                if (cable != NULL) {
                    cable->present         = true;
                    cable->resistance_mohm = ctx->cable_mohm;
                    cable->max_ibus_ma     = (ctx->cable_mohm <= 100u) ? 7000u :
                                             (ctx->cable_mohm <= 160u) ? 6000u : 5000u;
                }
            }
            if (max_pwr > 0u) {
                ctx->tier_watts = max_pwr;
            }
            scp_select_vi(ctx->tier_watts, cable, NULL, true, false,
                          &ctx->set_mv, &ctx->set_ma, &ctx->is_hv_scp);
            ctx->phase = SCP_PH_SNK_CONFIG_OUT;
            return 10u;
        }

        if (ctx->phase == SCP_PH_SNK_CONFIG_OUT) {
            uint8_t vi_be[4];
            uint32_t comp_mv;
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V) && ctx->set_ma > 3000u) {
                ctx->set_ma = 3000u;
            }
            comp_mv = scp_calc_comp_mv(ctx->set_mv, ctx->set_ma,
                                       ctx->cable_mohm, il, &ctx->is_hv_scp);
            fastchg_put_be16(&vi_be[0], (uint16_t)comp_mv);
            fastchg_put_be16(&vi_be[2], ctx->set_ma);
            if (scp_mbr_write(hal, SCP_REG_VOUT_SET_H, vi_be, 4u)) {
                ctx->applied_mv = (uint16_t)comp_mv;
                ctx->phase      = SCP_PH_SNK_MONITOR;
                ctx->timer_ms   = now_ms;
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                if (out_proto != NULL) {
                    *out_proto = ctx->is_hv_scp ? FASTCHG_PROTO_SCP_HV : FASTCHG_PROTO_SCP_LV;
                }
                if (out_mv != NULL) { *out_mv = comp_mv; }
                if (out_ma != NULL) { *out_ma = ctx->set_ma; }
                return 300u;
            }
            ctx->phase = SCP_PH_IDLE;
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
            return FASTCHG_WAIT_FOREVER_MS;
        }

        if (ctx->phase == SCP_PH_SNK_MONITOR) {
            uint32_t comp_mv;
            scp_select_vi(ctx->tier_watts, cable, NULL, true, false,
                          &ctx->set_mv, &ctx->set_ma, &ctx->is_hv_scp);
            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (ctx->set_ma > 3000u) { ctx->set_ma = 3000u; }
                fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            } else {
                fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
            }
            comp_mv = scp_calc_comp_mv(ctx->set_mv, ctx->set_ma,
                                       ctx->cable_mohm, il, &ctx->is_hv_scp);
            if (ctx->applied_mv != (uint16_t)comp_mv) {
                uint8_t vi_be[4];
                fastchg_put_be16(&vi_be[0], (uint16_t)comp_mv);
                fastchg_put_be16(&vi_be[2], ctx->set_ma);
                if (scp_mbr_write(hal, SCP_REG_VOUT_SET_H, vi_be, 4u)) {
                    ctx->applied_mv = (uint16_t)comp_mv;
                }
            }
            if (out_proto != NULL) {
                *out_proto = ctx->is_hv_scp ? FASTCHG_PROTO_SCP_HV : FASTCHG_PROTO_SCP_LV;
            }
            if (out_mv != NULL) { *out_mv = comp_mv; }
            if (out_ma != NULL) { *out_ma = ctx->set_ma; }

            if (fastchg_time_elapsed(now_ms, ctx->timer_ms, 300u)) {
                uint8_t t_adp = 35u;
                ctx->timer_ms = now_ms;
                if (scp_sbr_read(hal, SCP_REG_INSIDE_TEMP, &t_adp)) {
                    ctx->adp_temp_c = t_adp;
                    if (t_adp >= 85u) {
                        fastchg_interlock_set(il, FASTCHG_LOCK_OTP_SHUTDOWN);
                        ctx->phase = SCP_PH_IDLE;
                        fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_SCP);
                        return FASTCHG_WAIT_FOREVER_MS;
                    }
                }
            }
            return fastchg_time_remaining(now_ms, ctx->timer_ms, 300u);
        }
    }
#if FASTCHG_ENABLE_VENDOR_SOURCE
    else if (ctx->phase == SCP_PH_SRC_SERVING && hal->onewire_transceive != NULL &&
             !fastchg_interlock_has(il, FASTCHG_LOCK_FAULT_MASK | FASTCHG_LOCK_HARD_RESET)) {
        uint8_t rx[16], tx[8];
        uint16_t rx_len = 0u;
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
            if (ctx->applied_mv > 5000u || ctx->set_mv > 5000u ||
                (ctx->applied_mv > 0u && ctx->set_ma > 3000u)) {
                if (ctx->set_mv > 5000u) { ctx->set_mv = 5000u; }
                if (ctx->set_ma > 3000u) { ctx->set_ma = 3000u; }
                if (ctx->applied_mv > 0u) {
                    ctx->applied_mv = ctx->set_mv;
                    if (hal->src_set_vbus_mv_ma != NULL) {
                        (void)hal->src_set_vbus_mv_ma(hal->user_ctx, ctx->set_mv, ctx->set_ma);
                    }
                }
                ctx->is_hv_scp = 0u;
            }
            if (ctx->applied_mv > 0u) {
                if (out_proto != NULL) { *out_proto = FASTCHG_PROTO_SCP_LV; }
                if (out_mv    != NULL) { *out_mv    = ctx->set_mv; }
                if (out_ma    != NULL) { *out_ma    = ctx->set_ma; }
            }
        }
        if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                    NULL, 0u, rx, sizeof(rx), &rx_len, 2000u) == FASTCHG_OK &&
            rx_len >= 3u) {
            if (rx[0] == SCP_CMD_SBRRD && fastchg_crc8_scp(rx, 2u) == rx[2]) {
                uint8_t val = 0u;
                int16_t clamped_c = (local_temp_deci_c < 0) ? 0 : (int16_t)(local_temp_deci_c / 10);
                if (clamped_c > 125) { clamped_c = 125; }
                switch (rx[1]) {
                    case SCP_REG_ADP_TYPE0:   val = 0x10u; break;
                    case SCP_REG_MAX_PWR:     val = (uint8_t)((ctx->tier_watts > 255u) ? 255u : ctx->tier_watts); break;
                    case SCP_REG_CABLE_R:     val = (uint8_t)(ctx->cable_mohm / 2u); break;
                    case SCP_REG_INSIDE_TEMP: val = (uint8_t)clamped_c; break;
                    default:                  val = 0x00u; break;
                }
                tx[0] = SCP_ACK_OK;
                tx[1] = val;
                tx[2] = fastchg_crc8_scp(tx, 2u);
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                              tx, 3u, NULL, 0u, NULL, 1500u);
            } else if (rx[0] == SCP_CMD_MBRWR && rx_len >= 8u &&
                       rx[1] == SCP_REG_VOUT_SET_H && rx[2] == 4u &&
                       fastchg_crc8_scp(rx, 7u) == rx[7]) {
                uint16_t max_mv, max_ma;
                uint8_t dummy_hv;
                uint16_t vset = fastchg_get_be16(&rx[3]);
                uint16_t iset = fastchg_get_be16(&rx[5]);
                scp_select_vi(ctx->tier_watts, cable, NULL, false, false, &max_mv, &max_ma, &dummy_hv);
                if (vset > (uint16_t)(max_mv + 450u)) { vset = (uint16_t)(max_mv + 450u); }
                if (iset > max_ma)                    { iset = max_ma; }
                if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                    if (vset > 5000u) { vset = 5000u; }
                    if (iset > 3000u) { iset = 3000u; }
                    fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE);
                } else {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DIRECT_CHARGE);
                }
                ctx->set_mv     = vset;
                ctx->set_ma     = iset;
                ctx->applied_mv = vset;
                ctx->is_hv_scp  = (vset >= 8000u) ? 1u : 0u;
                tx[0] = SCP_ACK_OK;
                tx[1] = fastchg_crc8_scp(tx, 1u);
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                              tx, 2u, NULL, 0u, NULL, 1500u);
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, vset, iset);
                }
                if (out_proto != NULL) {
                    *out_proto = (vset >= 8000u) ? FASTCHG_PROTO_SCP_HV : FASTCHG_PROTO_SCP_LV;
                }
                if (out_mv != NULL) { *out_mv = vset; }
                if (out_ma != NULL) { *out_ma = iset; }
            }
        }
        return 25u;
    }
#else
    FASTCHG_UNUSED(local_temp_deci_c);
#endif
    return FASTCHG_WAIT_FOREVER_MS;
}

#else
typedef int fastchg_vendor_scp_disabled_tu;
#endif /* FASTCHG_ENABLE_SCP */
