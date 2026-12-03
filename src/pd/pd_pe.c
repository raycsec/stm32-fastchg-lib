/**
 * @file pd_pe.c
 * @brief Complete USB-PD 2.0 - 3.3 Policy Engine (Sink + Source + DRP Swaps):
 *        - Symmetric Staged Request (`req_*`): Sink commits on `PS_RDY`; Source
 *          commits in `PE_SRC_TRANSITION_SUPPLY` right when VBUS is updated!
 *        - Full USB-PD 3.1 CTS EPR Compliance: RDO B22 check (`SRC3.3`), cross-mode
 *          illegal `Source_Cap`/`Request`/`EPR_Request` Hard Reset (`SNK3.8`,
 *          `SRC3.8/3.10/3.12`), invalid `EPR_Mode` action Soft Reset (`SRC3.5`),
 *          7-slot EPR Make-Before-Break + `EPR_Mode(EXIT)` -> immediate SPR
 *          `Source_Capabilities` transition (`SNK3.10#6`)
 *        - `vSafe0V`-edge-gated Sink `PE_SNK_TRANSITION_TO_DEFAULT` recovery +
 *          default `500mA` `snk_set_ilim_ma` reset + Source `tPSHardReset` (30ms)
 *        - `SinkTxOK` + `phy_idle` gated `snk_renegotiate_pending` / `src_renegotiate_pending`
 *        - Compliant `PR_Swap` (`vSafe0V`, `Rp + vSafe5V`, `ErrorRecovery`).
 */
#include "fastchg/pd_pe.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_PD

static void pe_clear_contract_state(pd_pe_t *pe, pd_ext_ctx_t *ext)
{
    pe->explicit_contract       = false;
    pe->epr_mode_active         = false;
    pe->epr_entry_blocked       = false;
    pe->snk_renegotiate_pending = false;
    pe->src_renegotiate_pending = false;
    pe->pps_active              = false;
    pe->avs_active              = false;
    pe->wait_retry_pending      = false;
    pe->caps_counter            = 0u;
    pe->req_mv                  = 0u;
    pe->req_ma                  = 0u;
    pe->req_rdo                 = 0u;
    pe->req_obj_pos             = 0u;
    pe->req_pps                 = false;
    pe->req_avs                 = false;
    if (ext != NULL) {
        ext->pending_svdm_tx = false;
    }
}

void pd_pe_init(pd_pe_t *pe, fastchg_role_t role, fastchg_data_role_t data_role)
{
    if (pe == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*pe); ++i) {
        ((uint8_t *)pe)[i] = 0u;
    }
    pe->state              = PE_STATE_DISABLED;
    pe->pwr_role           = role;
    pe->data_role          = data_role;
    pe->active_cc_pin      = 1u;
    pe->snk_tx_ok_cached   = true;
    pe->snk_target_mv      = 20000u;
    pe->snk_target_ma      = 3000u;
    pe->snk_prefer_pps_avs = true;
    pe->snk_allow_epr      = true;

    pe->local_src_pdos[0]  = PD_PDO_FIXED_MAKE(5000u,  3000u, (1UL << 29) | (1UL << 26) | (1UL << 24));
    pe->local_src_pdos[1]  = PD_PDO_FIXED_MAKE(9000u,  3000u, 0u);
    pe->local_src_pdos[2]  = PD_PDO_FIXED_MAKE(15000u, 3000u, 0u);
    pe->local_src_pdos[3]  = PD_PDO_FIXED_MAKE(20000u, 3000u, 0u);
    pe->local_src_pdos[4]  = PD_APDO_PPS_MAKE(3300u, 20000u, 3000u, false);
    pe->local_src_spr_cnt  = 5u;
    pe->local_src_pdo_cnt  = 5u;
    pe->src_pdp_watts      = 60u;

    pe->local_snk_pdos[0]  = PD_PDO_FIXED_MAKE(5000u,  3000u, (1UL << 29) | (1UL << 26));
    pe->local_snk_pdos[1]  = PD_PDO_FIXED_MAKE(9000u,  3000u, 0u);
    pe->local_snk_pdos[2]  = PD_PDO_FIXED_MAKE(20000u, 5000u, 0u);
    pe->local_snk_pdo_cnt  = 3u;
}

void pd_pe_on_attach(pd_pe_t *pe, pd_prl_t *prl, const fastchg_hal_t *hal,
                     fastchg_role_t role, fastchg_data_role_t data_role,
                     uint8_t active_cc_pin, bool vconn_source, uint32_t now_ms)
{
    if (pe == NULL || prl == NULL) {
        return;
    }
    pe->pwr_role           = role;
    pe->data_role          = data_role;
    pe->active_cc_pin      = (active_cc_pin == 2u) ? 2u : 1u;
    pe->vconn_source       = vconn_source;
    pe->error_recovery_req = false;
    pe->hr_seen_vsafe0v    = false;
    pe->snk_tx_ok_cached   = true;
    pe_clear_contract_state(pe, NULL);
    pe->cable_probed       = !vconn_source;
    pe->svdm_id_probed     = false;
    pe->svdm_probed        = false;
    pe->svdm_id_retries    = 0u;
    pe->contract_mv        = 5000u;
    pe->contract_ma        = 500u;
    pe->hard_reset_counter = 0u;
    pe->state_timer_ms     = now_ms;

    pd_prl_reset_counters(prl);
    pd_prl_set_roles(prl, role, data_role, PD_SPEC_REV_3_0);
    if (hal != NULL && hal->pd_phy_set_rx_roles != NULL) {
        hal->pd_phy_set_rx_roles(hal->user_ctx, role, data_role, pe->active_cc_pin, vconn_source);
    }

    pe->state = (role == FASTCHG_ROLE_SRC) ? PE_SRC_STARTUP : PE_SNK_STARTUP;
}

void pd_pe_on_detach(pd_pe_t *pe, pd_prl_t *prl)
{
    if (pe == NULL) {
        return;
    }
    pe->state              = PE_STATE_DISABLED;
    pe->error_recovery_req = false;
    pe->hr_seen_vsafe0v    = false;
    pe_clear_contract_state(pe, NULL);
    if (prl != NULL) {
        pd_prl_reset_counters(prl);
    }
}

static void pe_trigger_hard_reset(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                                  const fastchg_hal_t *hal,
                                  fastchg_interlock_t *il, fastchg_vendor_arena_t *arena,
                                  uint32_t now_ms)
{
    /* USB-PD R3.2 Sec 6.3.9: Hard Reset restores default Data Role (SRC->DFP, SNK->UFP) */
    pe->data_role = (pe->pwr_role == FASTCHG_ROLE_SRC) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;
    pd_prl_reset_counters(prl);
    pd_prl_set_roles(prl, pe->pwr_role, pe->data_role, PD_SPEC_REV_3_0);
    pe_clear_contract_state(pe, ext);
    pe->hr_seen_vsafe0v = false;
    pe->contract_mv     = 5000u;
    pe->contract_ma     = 500u;
    pe->state_timer_ms  = now_ms;

    if (il != NULL) {
        if (arena != NULL) {
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
        }
        fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE |
                                    FASTCHG_LOCK_PR_SWAP_BUSY);
        fastchg_interlock_set(il, FASTCHG_LOCK_HARD_RESET);
    }
    if (hal != NULL) {
        if (hal->pd_phy_bist_cm2 != NULL) {
            hal->pd_phy_bist_cm2(hal->user_ctx, false);
        }
        if (pe->pwr_role == FASTCHG_ROLE_SNK && hal->snk_set_ilim_ma != NULL) {
            hal->snk_set_ilim_ma(hal->user_ctx, 500u);
        }
        if (hal->pd_phy_set_rx_roles != NULL) {
            hal->pd_phy_set_rx_roles(hal->user_ctx, pe->pwr_role, pe->data_role,
                                     pe->active_cc_pin, pe->vconn_source);
        }
    }
    /* Source waits tPSHardReset (30ms) in PE_SRC_HARD_RESET before shutting down VBUS */
    pe->state = (pe->pwr_role == FASTCHG_ROLE_SRC)
              ? PE_SRC_HARD_RESET
              : PE_SNK_TRANSITION_TO_DEFAULT;
}

static void pe_send_hard_reset_and_trigger(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                                           const fastchg_hal_t *hal,
                                           fastchg_interlock_t *il, fastchg_vendor_arena_t *arena,
                                           uint32_t now_ms)
{
    if (hal != NULL && hal->pd_phy_send_ordered_set != NULL) {
        (void)hal->pd_phy_send_ordered_set(hal->user_ctx, FASTCHG_ORD_HARD_RESET);
    }
    pe_trigger_hard_reset(pe, prl, ext, hal, il, arena, now_ms);
}

static void pe_initiate_soft_reset(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                                   const fastchg_hal_t *hal,
                                   fastchg_interlock_t *il, fastchg_vendor_arena_t *arena,
                                   uint32_t now_ms)
{
    pe_clear_contract_state(pe, ext);
    if (il != NULL) {
        if (arena != NULL) {
            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
        }
        fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE);
    }
    (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_SOFT_RESET, now_ms);
    pe->state          = (pe->pwr_role == FASTCHG_ROLE_SRC) ? PE_SRC_SOFT_RESET : PE_SNK_SOFT_RESET;
    pe->state_timer_ms = now_ms;
}

void pd_pe_on_hard_reset_rx(pd_pe_t *pe, pd_prl_t *prl, const fastchg_hal_t *hal,
                            fastchg_interlock_t *il, fastchg_vendor_arena_t *arena,
                            uint32_t now_ms)
{
    if (pe == NULL || prl == NULL) {
        return;
    }
    pe_trigger_hard_reset(pe, prl, NULL, hal, il, arena, now_ms);
}

void pd_pe_set_sink_target(pd_pe_t *pe, uint32_t target_mv, uint32_t target_ma,
                           bool prefer_pps_avs, bool allow_epr)
{
    if (pe == NULL) {
        return;
    }
    pe->snk_target_mv      = target_mv;
    pe->snk_target_ma      = target_ma;
    pe->snk_prefer_pps_avs = prefer_pps_avs;
    pe->snk_allow_epr      = allow_epr;
}

/* Direct 1-to-1 slot storage: [0..6] = SPR Pos 1..7, [7..10] = EPR Pos 8..11.
 * Preserves epr_mode_active when shrunk to <=100W so Source sends 7-PDO EPR_Source_Cap first! */
void pd_pe_set_source_caps(pd_pe_t *pe, const uint32_t *spr_pdos, uint8_t spr_cnt,
                           const uint32_t *epr_pdos, uint8_t epr_cnt,
                           uint8_t pdp_watts)
{
    if (pe == NULL || spr_pdos == NULL || spr_cnt == 0u || spr_cnt > 7u) {
        return;
    }
    for (uint8_t i = 0u; i < FASTCHG_MAX_PDOS; ++i) {
        pe->local_src_pdos[i] = 0u;
    }
    for (uint8_t i = 0u; i < spr_cnt; ++i) {
        pe->local_src_pdos[i] = spr_pdos[i];
    }
    pe->local_src_spr_cnt = spr_cnt;
    pe->local_src_pdo_cnt = spr_cnt;

#if FASTCHG_ENABLE_PD_EPR
    if (epr_pdos != NULL && epr_cnt > 0u) {
        uint8_t capped_epr = (epr_cnt > 4u) ? 4u : epr_cnt;
        for (uint8_t i = 0u; i < capped_epr && (uint8_t)(7u + i) < FASTCHG_MAX_PDOS; ++i) {
            pe->local_src_pdos[7u + i] = epr_pdos[i];
            pe->local_src_pdo_cnt      = (uint8_t)(8u + i);
        }
        pe->local_src_pdos[0] |= (1UL << 23); /* EPR Mode Capable */
    } else {
        pe->local_src_pdos[0] &= ~(1UL << 23);
    }
#else
    FASTCHG_UNUSED(epr_pdos);
    FASTCHG_UNUSED(epr_cnt);
    pe->local_src_pdos[0] &= ~(1UL << 23);
    pe->epr_mode_active    = false;
#endif
    pe->src_pdp_watts = pdp_watts;
}

static bool pe_snk_select_best_pdo(const pd_pe_t *pe, const fastchg_interlock_t *il,
                                   const fastchg_cable_info_t *cable,
                                   uint8_t *out_pos, uint32_t *out_rdo,
                                   uint32_t *out_copy_pdo, uint32_t *out_mv,
                                   uint32_t *out_ma, bool *out_pps, bool *out_avs)
{
    uint8_t  best_pos  = 1u;
    uint32_t best_pdo  = pe->peer_src_pdos[0];
    uint32_t best_mv   = 5000u;
    uint32_t best_ma   = 500u;
    uint64_t best_mw   = 0ULL;
    bool     best_pps  = false;
    bool     best_avs  = false;
    bool     epr_cap   = (pe->snk_allow_epr && !pe->epr_entry_blocked &&
                          ((pe->peer_src_pdos[0] & (1UL << 23)) != 0u || pe->epr_mode_active));
    fastchg_cable_info_t src_gated_cable;
    const fastchg_cable_info_t *eff_cable = cable;

    if (cable == NULL || !cable->present) {
        src_gated_cable.present         = true;
        src_gated_cable.active_cable    = false;
        src_gated_cable.epr_capable     = epr_cap;
        src_gated_cable.vooc_special_id = false;
        src_gated_cable.max_vbus_mv     = epr_cap ? 50000u : 21000u;
        src_gated_cable.max_ibus_ma     = 5000u;
        src_gated_cable.resistance_mohm = 100u;
        src_gated_cable.vendor_id       = 0u;
        eff_cable = &src_gated_cable;
    }

    for (uint8_t i = 0u; i < pe->peer_src_pdo_cnt; ++i) {
        uint32_t pdo = pe->peer_src_pdos[i];
        uint32_t ptype;
        uint8_t pos = (uint8_t)(i + 1u);
        if (pdo == 0u || (!pe->epr_mode_active && pos > 7u)) {
            continue;
        }
        ptype = PD_PDO_GET_TYPE(pdo);

        if (ptype == PD_PDO_TYPE_FIXED) {
            uint32_t mv = PD_PDO_FIXED_MV(pdo);
            uint32_t ma = PD_PDO_FIXED_MA(pdo);
            uint32_t req_ma = (pe->snk_target_ma < ma) ? pe->snk_target_ma : ma;
            if (mv <= pe->snk_target_mv &&
                fastchg_interlock_check_request(il, eff_cable,
                                                (mv > 20000u) ? FASTCHG_PROTO_PD_EPR : FASTCHG_PROTO_PD_SPR,
                                                mv, req_ma) == FASTCHG_OK) {
                uint64_t mw = (uint64_t)mv * (uint64_t)req_ma / 1000ULL;
                if (mw > best_mw || (mw == best_mw && !pe->snk_prefer_pps_avs)) {
                    best_mw  = mw;
                    best_pos = pos;
                    best_pdo = pdo;
                    best_mv  = mv;
                    best_ma  = req_ma;
                    best_pps = false;
                    best_avs = false;
                }
            }
        }
#if FASTCHG_ENABLE_PD_PPS_AVS
        else if (ptype == PD_PDO_TYPE_APDO && pe->snk_prefer_pps_avs) {
            uint32_t sub = PD_PDO_GET_APDO_SUB(pdo);
            if (sub == PD_APDO_SUBTYPE_SPR_PPS) {
                uint32_t min_mv = PD_APDO_PPS_MIN_MV(pdo);
                uint32_t max_mv = PD_APDO_PPS_MAX_MV(pdo);
                uint32_t max_ma = PD_APDO_PPS_MAX_MA(pdo);
                uint32_t v      = pe->snk_target_mv;
                if (v < min_mv) { v = min_mv; }
                if (v > max_mv) { v = max_mv; }
                v = (v / 20u) * 20u;

                if (PD_APDO_PPS_PWR_LIM(pdo) && pe->peer_src_pdp_watts > 0u && v > 0u) {
                    uint32_t pdp_ma = (uint32_t)(((uint64_t)pe->peer_src_pdp_watts * 1000000ULL) / v);
                    if (pdp_ma < max_ma) { max_ma = pdp_ma; }
                }
                {
                    uint32_t i_req = (pe->snk_target_ma < max_ma) ? pe->snk_target_ma : max_ma;
                    i_req = (i_req / 50u) * 50u;
                    if (i_req >= 1000u &&
                        fastchg_interlock_check_request(il, eff_cable, FASTCHG_PROTO_PD_PPS, v, i_req) == FASTCHG_OK) {
                        uint64_t mw = (uint64_t)v * (uint64_t)i_req / 1000ULL;
                        if (mw >= best_mw) {
                            best_mw  = mw;
                            best_pos = pos;
                            best_pdo = pdo;
                            best_mv  = v;
                            best_ma  = i_req;
                            best_pps = true;
                            best_avs = false;
                        }
                    }
                }
            } else if (sub == PD_APDO_SUBTYPE_SPR_AVS) {
                uint32_t v = pe->snk_target_mv;
                if (v < 9000u)  { v = 9000u;  }
                if (v > 20000u) { v = 20000u; }
                v = (v / 100u) * 100u;
                {
                    uint32_t max_ma = (v <= 15000u) ? PD_APDO_SPR_AVS_MA_15V(pdo) : PD_APDO_SPR_AVS_MA_20V(pdo);
                    uint32_t i_req  = (pe->snk_target_ma < max_ma) ? pe->snk_target_ma : max_ma;
                    i_req = (i_req / 50u) * 50u;
                    if (i_req >= 1000u &&
                        fastchg_interlock_check_request(il, eff_cable, FASTCHG_PROTO_PD_SPR, v, i_req) == FASTCHG_OK) {
                        uint64_t mw = (uint64_t)v * (uint64_t)i_req / 1000ULL;
                        if (mw >= best_mw) {
                            best_mw  = mw;
                            best_pos = pos;
                            best_pdo = pdo;
                            best_mv  = v;
                            best_ma  = i_req;
                            best_pps = false;
                            best_avs = true;
                        }
                    }
                }
            }
#if FASTCHG_ENABLE_PD_EPR
            else if (sub == PD_APDO_SUBTYPE_EPR_AVS && pe->epr_mode_active) {
                uint32_t min_mv = PD_APDO_EPR_AVS_MIN_MV(pdo);
                uint32_t max_mv = PD_APDO_EPR_AVS_MAX_MV(pdo);
                uint32_t pdp_w  = PD_APDO_EPR_AVS_PDP_W(pdo);
                uint32_t v      = pe->snk_target_mv;
                if (v < min_mv) { v = min_mv; }
                if (v > max_mv) { v = max_mv; }
                v = (v / 100u) * 100u;
                if (v > 0u) {
                    uint32_t max_ma = (uint32_t)(((uint64_t)pdp_w * 1000000ULL) / v);
                    if (max_ma > 5000u) { max_ma = 5000u; }
                    {
                        uint32_t i_req = (pe->snk_target_ma < max_ma) ? pe->snk_target_ma : max_ma;
                        i_req = (i_req / 50u) * 50u;
                        if (fastchg_interlock_check_request(il, eff_cable, FASTCHG_PROTO_PD_AVS, v, i_req) == FASTCHG_OK) {
                            uint64_t mw = (uint64_t)v * (uint64_t)i_req / 1000ULL;
                            if (mw >= best_mw) {
                                best_mw  = mw;
                                best_pos = pos;
                                best_pdo = pdo;
                                best_mv  = v;
                                best_ma  = i_req;
                                best_pps = false;
                                best_avs = true;
                            }
                        }
                    }
                }
            }
#endif
        }
#endif
    }

    if (best_pps) {
        uint32_t rdo_ma = (best_ma > 6350u) ? 6350u : best_ma;
        *out_rdo = PD_RDO_PPS_MAKE(best_pos, best_mv, rdo_ma, epr_cap, false);
    } else if (best_avs) {
        *out_rdo = PD_RDO_AVS_MAKE(best_pos, best_mv, best_ma, epr_cap, false);
    } else {
        bool mismatch = (best_mv < pe->snk_target_mv);
        *out_rdo = PD_RDO_FIXED_MAKE(best_pos, best_ma, best_ma, mismatch, epr_cap, false);
    }
    *out_pos      = best_pos;
    *out_copy_pdo = best_pdo;
    *out_mv       = best_mv;
    *out_ma       = best_ma;
    *out_pps      = best_pps;
    *out_avs      = best_avs;
    return true;
}

static fastchg_status_t pe_snk_send_request(pd_pe_t *pe, pd_prl_t *prl,
                                            const fastchg_hal_t *hal,
                                            const fastchg_interlock_t *il,
                                            const fastchg_cable_info_t *cable,
                                            uint32_t now_ms)
{
    uint32_t rdo, copy_pdo, mv, ma;
    uint8_t pos;
    bool is_pps, is_avs;
    fastchg_status_t st;

    (void)pe_snk_select_best_pdo(pe, il, cable, &pos, &rdo, &copy_pdo, &mv, &ma, &is_pps, &is_avs);

    if (pe->epr_mode_active) {
        uint32_t epr_req[2];
        epr_req[0] = rdo;
        epr_req[1] = copy_pdo;
        st = pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_REQUEST, epr_req, 2u, now_ms);
    } else {
        st = pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_REQUEST, &rdo, 1u, now_ms);
    }
    if (st == FASTCHG_OK) {
        pe->snk_renegotiate_pending = false;
        pe->req_mv                  = mv;
        pe->req_ma                  = ma;
        pe->req_rdo                 = rdo;
        pe->req_obj_pos             = pos;
        pe->req_pps                 = is_pps;
        pe->req_avs                 = is_avs;
        pe->state                   = PE_SNK_SELECT_CAPABILITY;
        pe->state_timer_ms          = now_ms;
    }
    return st;
}

static fastchg_status_t pe_snk_try_enter_epr(pd_pe_t *pe, pd_prl_t *prl,
                                             const fastchg_hal_t *hal, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD_EPR
    uint32_t pdp_w = (uint32_t)(((uint64_t)pe->snk_target_mv * (uint64_t)pe->snk_target_ma + 999999ULL) / 1000000ULL);
    uint32_t epr_do;
    if (pdp_w < 100u) { pdp_w = 140u; }
    if (pdp_w > 240u) { pdp_w = 240u; }
    epr_do = ((uint32_t)PD_EPR_ACTION_ENTER << 24) | (pdp_w & 0xFFUL);
    if (pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &epr_do, 1u, now_ms) == FASTCHG_OK) {
        pe->state          = PE_SNK_EPR_WAIT_ENTER_ACK;
        pe->state_timer_ms = now_ms;
        return FASTCHG_OK;
    }
#else
    FASTCHG_UNUSED(pe);
    FASTCHG_UNUSED(prl);
    FASTCHG_UNUSED(hal);
    FASTCHG_UNUSED(now_ms);
#endif
    return FASTCHG_ERR_BUSY;
}

static fastchg_status_t pe_src_send_epr_caps(const pd_pe_t *pe, pd_prl_t *prl,
                                             const fastchg_hal_t *hal, uint32_t now_ms)
{
    uint8_t buf[44] = {0};
    uint8_t total_slots = (pe->local_src_pdo_cnt > 7u) ? pe->local_src_pdo_cnt : 7u;
    if (total_slots > 11u) { total_slots = 11u; }
    for (uint8_t i = 0u; i < total_slots; ++i) {
        fastchg_put_le32(&buf[(uint16_t)i * 4u], pe->local_src_pdos[i]);
    }
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_EPR_SOURCE_CAP,
                                   buf, (uint16_t)(total_slots * 4u), now_ms);
}

static fastchg_status_t pe_snk_send_epr_sink_caps(const pd_pe_t *pe, pd_prl_t *prl,
                                                  const fastchg_hal_t *hal, uint32_t now_ms)
{
    uint8_t buf[32] = {0};
    uint32_t epr_mv = (pe->snk_target_mv > 20000u) ? pe->snk_target_mv : 28000u;
    uint32_t epr_ma = (pe->snk_target_ma > 5000u)  ? 5000u : pe->snk_target_ma;
    for (uint8_t i = 0u; i < pe->local_snk_pdo_cnt && i < 7u; ++i) {
        fastchg_put_le32(&buf[(uint16_t)i * 4u], pe->local_snk_pdos[i]);
    }
    fastchg_put_le32(&buf[28u], PD_PDO_FIXED_MAKE(epr_mv, epr_ma, 0u));
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_EPR_SINK_CAP,
                                   buf, sizeof(buf), now_ms);
}

fastchg_status_t pd_pe_trigger_renegotiate(pd_pe_t *pe, pd_prl_t *prl,
                                           const fastchg_hal_t *hal,
                                           const fastchg_interlock_t *il,
                                           const fastchg_cable_info_t *cable,
                                           uint32_t now_ms)
{
    bool phy_idle;
    if (pe == NULL || prl == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    phy_idle = (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active);

    if (pe->pwr_role == FASTCHG_ROLE_SNK) {
        bool can_ams = (prl->spec_rev < PD_SPEC_REV_3_0 || pe->snk_tx_ok_cached);
        if (pe->state == PE_SNK_READY && can_ams && phy_idle) {
            fastchg_status_t st = pe_snk_send_request(pe, prl, hal, il, cable, now_ms);
            if (st == FASTCHG_OK) {
                return FASTCHG_OK;
            }
        }
        if (pe->explicit_contract) {
            pe->snk_renegotiate_pending = true;
            return FASTCHG_ERR_BUSY;
        }
        return FASTCHG_ERR_STATE;
    }

    if (pe->pwr_role == FASTCHG_ROLE_SRC) {
        if (pe->state == PE_SRC_READY && phy_idle) {
            pe->src_renegotiate_pending = false;
            pe->caps_counter            = 0u;
            /* USB-PD R3.2 Sec 8.3.3.26: In EPR mode, always send EPR_Source_Capabilities first */
            pe->state          = pe->epr_mode_active ? PE_SRC_EPR_SEND_SOURCE_CAP : PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return FASTCHG_OK;
        }
        /* Budget changes arriving while the Source is mid-handshake (or the PHY is
           busy) must be deferred, not silently dropped: a dropped request leaves the
           contract at the old PDO set (e.g. 5V/15W instead of 20V/40W). */
        pe->src_renegotiate_pending = true;
        return FASTCHG_ERR_BUSY;
    }
    return FASTCHG_ERR_STATE;
}

fastchg_status_t pd_pe_request_pr_swap(pd_pe_t *pe, pd_prl_t *prl,
                                       const fastchg_hal_t *hal,
                                       bool sink_tx_ok, uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD_DRP
    fastchg_status_t st;
    if (pe == NULL || prl == NULL || !pe->explicit_contract || pe->epr_mode_active) {
        return FASTCHG_ERR_STATE;
    }
    if (pe->pwr_role == FASTCHG_ROLE_SNK && prl->spec_rev >= PD_SPEC_REV_3_0 && !sink_tx_ok) {
        return FASTCHG_ERR_BUSY;
    }
    st = pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_PR_SWAP, now_ms);
    if (st == FASTCHG_OK) {
        pe->state          = PE_PRS_WAIT_ACCEPT;
        pe->state_timer_ms = now_ms;
    }
    return st;
#else
    FASTCHG_UNUSED(pe);
    FASTCHG_UNUSED(prl);
    FASTCHG_UNUSED(hal);
    FASTCHG_UNUSED(sink_tx_ok);
    FASTCHG_UNUSED(now_ms);
    return FASTCHG_ERR_UNSUPPORTED;
#endif
}

fastchg_status_t pd_pe_send_uvdm(pd_pe_t *pe, pd_prl_t *prl,
                                 const fastchg_hal_t *hal,
                                 const uint32_t *vdos, uint8_t count,
                                 bool sink_tx_ok, uint32_t now_ms)
{
    if (pe == NULL || prl == NULL || vdos == NULL || count == 0u || count > 7u) {
        return FASTCHG_ERR_PARAM;
    }
    if (!pe->explicit_contract) {
        return FASTCHG_ERR_STATE;
    }
    if (pe->pwr_role == FASTCHG_ROLE_SNK && prl->spec_rev >= PD_SPEC_REV_3_0 && !sink_tx_ok) {
        return FASTCHG_ERR_BUSY;
    }
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_VENDOR_DEFINED,
                            vdos, count, now_ms);
}

static void pe_reply_unsupported(const pd_pe_t *pe, pd_prl_t *prl,
                                 const fastchg_hal_t *hal,
                                 fastchg_ordered_set_t sop, uint32_t now_ms)
{
    if (sop != FASTCHG_ORD_SOP || !pe->explicit_contract) {
        return;
    }
    (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP,
                           (prl->spec_rev >= PD_SPEC_REV_3_0) ? PD_CTRL_NOT_SUPPORTED : PD_CTRL_REJECT,
                           now_ms);
}

void pd_pe_handle_rx(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                     const fastchg_hal_t *hal, fastchg_interlock_t *il,
                     fastchg_vendor_arena_t *arena,
                     fastchg_cable_info_t *cable, const pd_rx_msg_t *msg,
                     int16_t temp_deci_c, uint32_t now_ms)
{
    uint8_t msg_type, peer_rev;

    if (pe == NULL || prl == NULL || msg == NULL || pe->state == PE_STATE_DISABLED) {
        return;
    }
    if (pe->state == PE_BIST_TEST_DATA) {
        return;
    }

    msg_type = PD_HDR_GET_TYPE(msg->hdr);
    peer_rev = PD_HDR_GET_SPEC_REV(msg->hdr);
    if (msg->sop == FASTCHG_ORD_SOP && peer_rev == PD_SPEC_REV_2_0 && prl->spec_rev > PD_SPEC_REV_2_0) {
        pd_prl_set_roles(prl, pe->pwr_role, pe->data_role, PD_SPEC_REV_2_0);
    }

    /* Inbound Soft_Reset */
    if (!msg->is_ext && msg->ndo == 0u && msg_type == PD_CTRL_SOFT_RESET && msg->sop == FASTCHG_ORD_SOP) {
        if (il != NULL) {
            if (arena != NULL) {
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
            }
            fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE);
        }
        pe_clear_contract_state(pe, ext);
        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
        pe->state = (pe->pwr_role == FASTCHG_ROLE_SRC)
                  ? PE_SRC_SEND_CAPABILITIES : PE_SNK_WAIT_FOR_CAPABILITIES;
        pe->state_timer_ms = now_ms;
        return;
    }

    /* Soft_Reset Initiator Accept */
    if ((pe->state == PE_SNK_SOFT_RESET || pe->state == PE_SRC_SOFT_RESET) &&
        !msg->is_ext && msg->ndo == 0u && msg_type == PD_CTRL_ACCEPT && msg->sop == FASTCHG_ORD_SOP) {
        if (il != NULL) {
            if (arena != NULL) {
                fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
            }
            fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE);
        }
        pe_clear_contract_state(pe, ext);
        pe->state = (pe->pwr_role == FASTCHG_ROLE_SRC)
                  ? PE_SRC_SEND_CAPABILITIES : PE_SNK_WAIT_FOR_CAPABILITIES;
        pe->state_timer_ms = now_ms;
        return;
    }

    /* Route UVDM to proprietary hook */
    if (!msg->is_ext && msg->ndo > 0u && msg_type == PD_DATA_VENDOR_DEFINED &&
        (msg->dos[0] & PD_VDM_STRUCTURED) == 0u) {
        if (pe->vdm_hook != NULL &&
            pe->vdm_hook(pe->vdm_hook_ctx, msg->sop, msg->dos, msg->ndo, now_ms)) {
            if (pe->pps_active) {
                pe->keepalive_timer_ms = now_ms;
            }
            return;
        }
        pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
        return;
    }

    /* Route Extended / Info / SVDM messages */
    {
        uint32_t vbus_mv = (hal != NULL && hal->vbus_get_mv != NULL) ? hal->vbus_get_mv(hal->user_ctx) : pe->contract_mv;
        int32_t  ibus_ma = (hal != NULL && hal->ibus_get_ma != NULL) ? hal->ibus_get_ma(hal->user_ctx) : (int32_t)pe->contract_ma;
        if (pd_ext_handle_rx(ext, prl, hal, msg, cable, temp_deci_c, vbus_mv, ibus_ma, now_ms)) {
            if (ext != NULL && ext->peer_sido != 0u) {
                pe->peer_src_pdp_watts = (uint8_t)((ext->peer_sido >> 8) & 0xFFu);
            }
            return;
        }
    }

    /* Extended Control Messages (EPR Keep-Alive & EPR_Get_Source/Sink_Cap) */
    if (msg->is_ext && msg_type == PD_EXT_EXTENDED_CONTROL && msg->ext_len >= 2u && msg->ext_data != NULL) {
        uint8_t ect = msg->ext_data[0];
        if (ect == PD_EXT_CTRL_EPR_KEEP_ALIVE && pe->pwr_role == FASTCHG_ROLE_SRC && pe->epr_mode_active) {
            uint8_t ack[2] = { PD_EXT_CTRL_EPR_KEEP_ACK, 0u };
            pe->keepalive_timer_ms = now_ms;
            (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_EXTENDED_CONTROL, ack, 2u, now_ms);
            return;
        }
        if (ect == PD_EXT_CTRL_EPR_KEEP_ACK && pe->pwr_role == FASTCHG_ROLE_SNK) {
            pe->keepalive_timer_ms = now_ms;
            return;
        }
        if (ect == PD_EXT_CTRL_EPR_GET_SRC_CAP && pe->pwr_role == FASTCHG_ROLE_SRC) {
            (void)pe_src_send_epr_caps(pe, prl, hal, now_ms);
            return;
        }
        if (ect == PD_EXT_CTRL_EPR_GET_SNK_CAP && pe->pwr_role == FASTCHG_ROLE_SNK) {
            (void)pe_snk_send_epr_sink_caps(pe, prl, hal, now_ms);
            return;
        }
    }

    /* EPR_Source_Capabilities arrival on Sink */
    if (msg->is_ext && msg_type == PD_EXT_EPR_SOURCE_CAP && pe->pwr_role == FASTCHG_ROLE_SNK &&
        (pe->state == PE_SNK_EPR_WAIT_SRC_CAP || pe->epr_mode_active) &&
        msg->ext_data != NULL && msg->ext_len >= 28u) {
        uint8_t cnt = (uint8_t)(msg->ext_len / 4u);
        if (cnt > FASTCHG_MAX_PDOS) { cnt = FASTCHG_MAX_PDOS; }
        for (uint8_t i = 0u; i < cnt; ++i) {
            pe->peer_src_pdos[i] = fastchg_get_le32(&msg->ext_data[(uint16_t)i * 4u]);
        }
        pe->peer_src_pdo_cnt   = cnt;
        pe->epr_mode_active    = true;
        pe->keepalive_timer_ms = now_ms;
        (void)pe_snk_send_request(pe, prl, hal, il, cable, now_ms);
        return;
    }

    /* BIST Handling at vSafe5V */
    if (!msg->is_ext && msg->ndo >= 1u && msg_type == PD_DATA_BIST && pe->contract_mv <= 5500u) {
        uint8_t bdo_mode = (uint8_t)(msg->dos[0] >> 28);
        if (bdo_mode == PD_BDO_MODE_CARRIER_2) {
            pe->state          = PE_BIST_CARRIER_MODE_2;
            pe->state_timer_ms = now_ms;
            if (hal != NULL && hal->pd_phy_bist_cm2 != NULL) {
                hal->pd_phy_bist_cm2(hal->user_ctx, true);
            }
            return;
        }
        if (bdo_mode == PD_BDO_MODE_TEST_DATA) {
            pe->state = PE_BIST_TEST_DATA;
            return;
        }
    }

    /* Sink Role Message Processing */
    if (pe->pwr_role == FASTCHG_ROLE_SNK) {
        if (!msg->is_ext && msg->ndo > 0u) {
            if (msg_type == PD_DATA_SOURCE_CAP) {
                /* USB-PD 3.1 CTS TEST.PD.EPR.SNK3.8/3.9: Legacy Source_Capabilities in EPR mode -> Hard Reset */
                if (pe->epr_mode_active) {
                    pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                    return;
                }
                if (il != NULL) {
                    fastchg_interlock_clear(il, FASTCHG_LOCK_HARD_RESET);
                }
                for (uint8_t i = 0u; i < msg->ndo; ++i) {
                    pe->peer_src_pdos[i] = msg->dos[i];
                }
                pe->peer_src_pdo_cnt  = msg->ndo;
                pe->epr_entry_blocked = false;
                pe->wait_retry_pending= false;
                (void)pe_snk_send_request(pe, prl, hal, il, cable, now_ms);
                return;
            }
            if (msg_type == PD_DATA_EPR_MODE) {
                uint8_t act = (uint8_t)(msg->dos[0] >> 24);
                if (act < PD_EPR_ACTION_ENTER_ACK || act > PD_EPR_ACTION_EXIT) {
                    pe_initiate_soft_reset(pe, prl, ext, hal, il, arena, now_ms);
                    return;
                }
                if (pe->state == PE_SNK_EPR_WAIT_ENTER_ACK) {
                    if (act == PD_EPR_ACTION_ENTER_ACK) {
                        pe->state_timer_ms = now_ms;
                        return;
                    }
                    if (act == PD_EPR_ACTION_ENTER_OK) {
                        pe->epr_mode_active = true;
                        pe->state           = PE_SNK_EPR_WAIT_SRC_CAP;
                        pe->state_timer_ms  = now_ms;
                        return;
                    }
                    if (act == PD_EPR_ACTION_ENTER_FAILED) {
                        /* Latch epr_entry_blocked to prevent infinite ENTER livelock */
                        pe->epr_entry_blocked = true;
                        pe->state             = PE_SNK_READY;
                        return;
                    }
                }
                if (act == PD_EPR_ACTION_EXIT && pe->epr_mode_active) {
                    if (pe->contract_mv > 20000u) {
                        pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                    } else {
                        pe->epr_mode_active   = false;
                        pe->epr_entry_blocked = true;
                        pe->state             = PE_SNK_WAIT_FOR_CAPABILITIES;
                        pe->state_timer_ms    = now_ms;
                    }
                    return;
                }
                pe_initiate_soft_reset(pe, prl, ext, hal, il, arena, now_ms);
                return;
            }
        } else if (!msg->is_ext && msg->ndo == 0u) {
            switch (msg_type) {
            case PD_CTRL_ACCEPT:
                if (pe->state == PE_SNK_SELECT_CAPABILITY) {
                    pe->state          = PE_SNK_TRANSITION_SINK;
                    pe->state_timer_ms = now_ms;
                    return;
                }
                if (pe->state == PE_PRS_WAIT_ACCEPT) {
                    if (il != NULL) { fastchg_interlock_set(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                    if (hal != NULL && hal->snk_enable_path != NULL) {
                        hal->snk_enable_path(hal->user_ctx, false);
                    }
                    pe->state          = PE_PRS_SNK_TO_SRC_WAIT_PS_RDY;
                    pe->state_timer_ms = now_ms;
                    return;
                }
                return;

            case PD_CTRL_WAIT:
                pe->req_mv = 0u;
                pe->req_ma = 0u;
                if (pe->state == PE_PRS_WAIT_ACCEPT) {
                    if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                    pe->state = PE_SNK_READY;
                    return;
                }
                if (pe->state == PE_SNK_SELECT_CAPABILITY) {
                    pe->state              = pe->explicit_contract ? PE_SNK_READY : PE_SNK_WAIT_FOR_CAPABILITIES;
                    pe->wait_retry_pending = pe->explicit_contract;
                    pe->wait_retry_ms      = now_ms;
                    pe->state_timer_ms     = now_ms;
                    return;
                }
                pe->state = PE_SNK_READY;
                return;

            case PD_CTRL_REJECT:
                pe->req_mv = 0u;
                pe->req_ma = 0u;
                if (pe->state == PE_PRS_WAIT_ACCEPT) {
                    if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                    pe->state = PE_SNK_READY;
                    return;
                }
                pe->state          = pe->explicit_contract ? PE_SNK_READY : PE_SNK_WAIT_FOR_CAPABILITIES;
                pe->state_timer_ms = now_ms;
                return;

            case PD_CTRL_NOT_SUPPORTED:
                if (pe->state == PE_PRS_WAIT_ACCEPT) {
                    if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                    pe->state = PE_SNK_READY;
                }
                return;

            case PD_CTRL_PS_RDY:
                if (pe->state == PE_SNK_TRANSITION_SINK) {
                    pe->contract_mv        = pe->req_mv;
                    pe->contract_ma        = pe->req_ma;
                    pe->active_rdo         = pe->req_rdo;
                    pe->selected_obj_pos   = pe->req_obj_pos;
                    pe->pps_active         = pe->req_pps;
                    pe->avs_active         = pe->req_avs;
                    pe->req_mv             = 0u;
                    pe->req_ma             = 0u;
                    pe->explicit_contract  = true;
                    pe->hard_reset_counter = 0u;
                    pe->keepalive_timer_ms = now_ms;
                    if (il != NULL) {
                        fastchg_interlock_clear(il, FASTCHG_LOCK_HARD_RESET);
                        fastchg_interlock_set(il, FASTCHG_LOCK_PD_EXPLICIT);
                    }
                    if (hal != NULL && hal->snk_set_ilim_ma != NULL) {
                        hal->snk_set_ilim_ma(hal->user_ctx, pe->contract_ma);
                    }
                    if (!pe->epr_mode_active && !pe->epr_entry_blocked &&
                        pe->snk_allow_epr && pe->snk_target_mv > 20000u &&
                        (pe->peer_src_pdos[0] & (1UL << 23)) != 0u &&
                        (cable == NULL || !cable->present || cable->epr_capable)) {
                        if (pe_snk_try_enter_epr(pe, prl, hal, now_ms) == FASTCHG_OK) {
                            return;
                        }
                    }
                    pe->state = PE_SNK_READY;
                    return;
                }
                if (pe->state == PE_PRS_SNK_TO_SRC_WAIT_PS_RDY) {
                    pe_clear_contract_state(pe, ext);
                    pe->contract_mv     = 5000u;
                    pe->contract_ma     = 1500u;
                    pe->svdm_id_probed  = false;
                    pe->svdm_probed     = false;
                    pe->svdm_id_retries = 0u;
                    pe->pwr_role        = FASTCHG_ROLE_SRC;
                    pd_prl_set_roles(prl, FASTCHG_ROLE_SRC, pe->data_role, prl->spec_rev);
                    if (il != NULL) {
                        if (arena != NULL) {
                            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
                        }
                        fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE);
                    }
                    if (hal != NULL) {
                        if (hal->pd_phy_set_rx_roles != NULL) {
                            hal->pd_phy_set_rx_roles(hal->user_ctx, FASTCHG_ROLE_SRC, pe->data_role,
                                                     pe->active_cc_pin, pe->vconn_source);
                        }
                        if (hal->cc_set_rp_level != NULL) { hal->cc_set_rp_level(hal->user_ctx, FASTCHG_RP_3P0A); }
                        if (hal->cc_set_pull != NULL)     { hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RP); }
                        if (hal->src_set_vbus_mv_ma != NULL) { (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 1500u); }
                        if (hal->src_enable_vbus != NULL)    { hal->src_enable_vbus(hal->user_ctx, true); }
                    }
                    /* Wait for VBUS >= vSafe5VMin (4750 mV) before sending PS_RDY */
                    pe->state          = PE_PRS_SNK_TO_SRC_TURN_ON_VBUS;
                    pe->state_timer_ms = now_ms;
                    return;
                }
                if (pe->state == PE_PRS_SRC_TO_SNK_WAIT_PS_RDY) {
                    if (il != NULL) {
                        if (arena != NULL) {
                            fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
                        }
                        fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY |
                                                    FASTCHG_LOCK_PD_EXPLICIT  |
                                                    FASTCHG_LOCK_DIRECT_CHARGE);
                    }
                    if (hal != NULL && hal->snk_enable_path != NULL) {
                        hal->snk_enable_path(hal->user_ctx, true);
                    }
                    pe_clear_contract_state(pe, ext);
                    pe->contract_mv     = 5000u;
                    pe->contract_ma     = 500u;
                    pe->svdm_id_probed  = false;
                    pe->svdm_probed     = false;
                    pe->svdm_id_retries = 0u;
                    pe->state           = PE_SNK_WAIT_FOR_CAPABILITIES;
                    pe->state_timer_ms  = now_ms;
                    return;
                }
                return;

            case PD_CTRL_GET_SINK_CAP:
                (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_SINK_CAP,
                                       pe->local_snk_pdos, pe->local_snk_pdo_cnt, now_ms);
                return;

            case PD_CTRL_GET_SOURCE_CAP:
                if (pe->local_src_spr_cnt > 0u) {
                    (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_SOURCE_CAP,
                                           pe->local_src_pdos, pe->local_src_spr_cnt, now_ms);
                } else {
                    pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
                }
                return;

            case PD_CTRL_PR_SWAP:
#if FASTCHG_ENABLE_PD_DRP
                if (!pe->epr_mode_active) {
                    if (il != NULL) { fastchg_interlock_set(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                    if (hal != NULL && hal->snk_enable_path != NULL) {
                        hal->snk_enable_path(hal->user_ctx, false);
                    }
                    (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
                    pe->state          = PE_PRS_SNK_TO_SRC_WAIT_PS_RDY;
                    pe->state_timer_ms = now_ms;
                    return;
                }
#endif
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                return;

            case PD_CTRL_DR_SWAP:
                pe->data_role = (pe->data_role == FASTCHG_DATA_UFP) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;
                pd_prl_set_roles(prl, pe->pwr_role, pe->data_role, prl->spec_rev);
                if (hal != NULL && hal->pd_phy_set_rx_roles != NULL) {
                    hal->pd_phy_set_rx_roles(hal->user_ctx, pe->pwr_role, pe->data_role, pe->active_cc_pin, pe->vconn_source);
                }
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
                return;

            case PD_CTRL_PING:
                return;

            default:
                pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
                return;
            }
        }
        pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
        return;
    }

    /* Source Role Message Processing */
#if FASTCHG_ENABLE_PD_SOURCE
    if (!msg->is_ext && msg->ndo > 0u) {
        if (msg_type == PD_DATA_REQUEST || msg_type == PD_DATA_EPR_REQUEST) {
            uint32_t rdo = msg->dos[0];
            uint8_t  pos = (uint8_t)((rdo >> 28) & 0x0Fu);
            uint8_t  max_valid_pos = (pe->local_src_pdo_cnt > 7u) ? pe->local_src_pdo_cnt :
                                     (pe->epr_mode_active ? 7u : pe->local_src_spr_cnt);
            uint32_t pdo;
            uint32_t ptype;
            uint32_t req_mv = 5000u, req_ma = 500u;
            bool req_pps = false, req_avs = false;
            fastchg_proto_t req_proto = FASTCHG_PROTO_PD_SPR;

            /* USB-PD 3.1 CTS TEST.PD.EPR.SRC3.8/3.10/3.12: Cross-mode Request/EPR_Request -> Hard Reset */
            if ((pe->epr_mode_active && msg_type != PD_DATA_EPR_REQUEST) ||
                (!pe->epr_mode_active && msg_type == PD_DATA_EPR_REQUEST)) {
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return;
            }
            if (pe->epr_mode_active && msg->ndo < 2u) {
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return;
            }
            if (pos == 0u || pos > 11u || pos > max_valid_pos || (!pe->epr_mode_active && pos > 7u)) {
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                if (pe->state == PE_SRC_EPR_WAIT_REQUEST) { pe->state = PE_SRC_READY; }
                return;
            }

            pdo = pe->local_src_pdos[pos - 1u];
            if (pdo == 0u || (pe->epr_mode_active && msg->dos[1] != pdo)) {
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                if (pe->state == PE_SRC_EPR_WAIT_REQUEST) { pe->state = PE_SRC_READY; }
                return;
            }

            ptype = PD_PDO_GET_TYPE(pdo);
            if (ptype == PD_PDO_TYPE_FIXED) {
                uint32_t max_ma_field = (rdo & 0x3FFu) * 10u;
                bool giveback = ((rdo & (1UL << 27)) != 0u);
                bool mismatch = ((rdo & (1UL << 26)) != 0u);
                req_mv = PD_PDO_FIXED_MV(pdo);
                req_ma = ((rdo >> 10) & 0x3FFu) * 10u;
                if (req_ma > PD_PDO_FIXED_MA(pdo) ||
                    (!giveback && !mismatch && max_ma_field > PD_PDO_FIXED_MA(pdo))) {
                    (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                    if (pe->state == PE_SRC_EPR_WAIT_REQUEST) { pe->state = PE_SRC_READY; }
                    return;
                }
                req_pps   = false;
                req_avs   = false;
                req_proto = (req_mv > 20000u) ? FASTCHG_PROTO_PD_EPR : FASTCHG_PROTO_PD_SPR;
            } else if (ptype == PD_PDO_TYPE_APDO) {
                uint32_t sub = PD_PDO_GET_APDO_SUB(pdo);
                if (sub == PD_APDO_SUBTYPE_SPR_PPS) {
                    req_mv = ((rdo >> 9) & 0xFFFu) * 20u;
                    req_ma = (rdo & 0x7Fu) * 50u;
                    if (req_mv < PD_APDO_PPS_MIN_MV(pdo) || req_mv > PD_APDO_PPS_MAX_MV(pdo) ||
                        req_ma > PD_APDO_PPS_MAX_MA(pdo)) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    if (PD_APDO_PPS_PWR_LIM(pdo) &&
                        (uint64_t)req_mv * (uint64_t)req_ma > (uint64_t)pe->src_pdp_watts * 1000000ULL) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    req_pps   = true;
                    req_avs   = false;
                    req_proto = FASTCHG_PROTO_PD_PPS;
                } else if (sub == PD_APDO_SUBTYPE_SPR_AVS) {
                    uint32_t lim_ma;
                    if (((rdo >> 9) & 0x03u) != 0u) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    req_mv = ((rdo >> 9) & 0xFFFu) * 25u;
                    req_ma = (rdo & 0x7Fu) * 50u;
                    lim_ma = (req_mv <= 15000u) ? PD_APDO_SPR_AVS_MA_15V(pdo) : PD_APDO_SPR_AVS_MA_20V(pdo);
                    if (req_mv < 9000u || req_mv > 20000u || req_ma > lim_ma) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    req_pps   = false;
                    req_avs   = true;
                    req_proto = FASTCHG_PROTO_PD_SPR;
                } else if (sub == PD_APDO_SUBTYPE_EPR_AVS && pe->epr_mode_active) {
                    uint32_t pdp_w = PD_APDO_EPR_AVS_PDP_W(pdo);
                    if (((rdo >> 9) & 0x03u) != 0u) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    req_mv = ((rdo >> 9) & 0xFFFu) * 25u;
                    req_ma = (rdo & 0x7Fu) * 50u;
                    if (req_mv < PD_APDO_EPR_AVS_MIN_MV(pdo) || req_mv > PD_APDO_EPR_AVS_MAX_MV(pdo) ||
                        req_ma > 5000u ||
                        (uint64_t)req_mv * (uint64_t)req_ma > (uint64_t)pdp_w * 1000000ULL) {
                        (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                        return;
                    }
                    req_pps   = false;
                    req_avs   = true;
                    req_proto = FASTCHG_PROTO_PD_AVS;
                } else {
                    (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                    return;
                }
            } else {
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                return;
            }

            if (fastchg_interlock_check_request(il, cable, req_proto, req_mv, req_ma) != FASTCHG_OK) {
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
                if (pe->state == PE_SRC_EPR_WAIT_REQUEST) { pe->state = PE_SRC_READY; }
                return;
            }

            /* Stage Source transition in req_*; keep contract_mv at actual VBUS until 25ms transition! */
            pe->req_mv             = req_mv;
            pe->req_ma             = req_ma;
            pe->req_rdo            = rdo;
            pe->req_obj_pos        = pos;
            pe->req_pps            = req_pps;
            pe->req_avs            = req_avs;
            pe->keepalive_timer_ms = now_ms;
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
            pe->state          = PE_SRC_TRANSITION_SUPPLY;
            pe->state_timer_ms = now_ms;
            return;
        }
        if (msg_type == PD_DATA_EPR_MODE) {
            uint8_t act = (uint8_t)(msg->dos[0] >> 24);
            if (act == PD_EPR_ACTION_ENTER) {
                uint32_t resp;
                /* USB-PD 3.1 CTS TEST.PD.EPR.SRC3.3: Verify RDO B22 EPR Mode Capable + E-Marker */
                if (!pe->explicit_contract || ((pe->active_rdo & (1UL << 22)) == 0u)) {
                    resp = ((uint32_t)PD_EPR_ACTION_ENTER_FAILED << 24) | 0x03UL;
                    (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &resp, 1u, now_ms);
                } else if (pe->local_src_pdo_cnt > 7u && cable != NULL && cable->epr_capable) {
                    resp = ((uint32_t)PD_EPR_ACTION_ENTER_ACK << 24);
                    (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &resp, 1u, now_ms);
                    pe->state          = PE_SRC_EPR_SEND_ENTER_OK;
                    pe->state_timer_ms = now_ms;
                } else {
                    resp = ((uint32_t)PD_EPR_ACTION_ENTER_FAILED << 24) | 0x01UL;
                    (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &resp, 1u, now_ms);
                }
                return;
            }
            if (act == PD_EPR_ACTION_EXIT) {
                if (pe->contract_mv > 20000u) {
                    pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                } else {
                    pe->epr_mode_active = false;
                    pe->caps_counter    = 0u;
                    pe->state           = PE_SRC_SEND_CAPABILITIES;
                    pe->state_timer_ms  = now_ms;
                }
                return;
            }
            /* USB-PD 3.1 CTS TEST.PD.EPR.SRC3.5: Unknown/unexpected EPR_Mode action -> Soft Reset */
            pe_initiate_soft_reset(pe, prl, ext, hal, il, arena, now_ms);
            return;
        }
    } else if (!msg->is_ext && msg->ndo == 0u) {
        switch (msg_type) {
        case PD_CTRL_ACCEPT:
            if (pe->state == PE_PRS_WAIT_ACCEPT) {
                if (il != NULL) { fastchg_interlock_set(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                pe->state          = PE_PRS_SRC_TO_SNK_PS_OFF;
                pe->state_timer_ms = now_ms;
            }
            return;
        case PD_CTRL_REJECT:
        case PD_CTRL_WAIT:
        case PD_CTRL_NOT_SUPPORTED:
            if (pe->state == PE_PRS_WAIT_ACCEPT) {
                if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                pe->state = PE_SRC_READY;
            }
            return;
        case PD_CTRL_PR_SWAP:
#if FASTCHG_ENABLE_PD_DRP
            if (!pe->epr_mode_active) {
                if (il != NULL) { fastchg_interlock_set(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
                (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
                pe->state          = PE_PRS_SRC_TO_SNK_PS_OFF;
                pe->state_timer_ms = now_ms;
                return;
            }
#endif
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_REJECT, now_ms);
            return;
        case PD_CTRL_GET_SOURCE_CAP:
            pe->caps_counter   = 0u;
            pe->state          = pe->epr_mode_active ? PE_SRC_EPR_SEND_SOURCE_CAP : PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return;
        case PD_CTRL_GET_SINK_CAP:
            (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_SINK_CAP,
                                   pe->local_snk_pdos, pe->local_snk_pdo_cnt, now_ms);
            return;
        case PD_CTRL_DR_SWAP:
            pe->data_role = (pe->data_role == FASTCHG_DATA_UFP) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;
            pd_prl_set_roles(prl, pe->pwr_role, pe->data_role, prl->spec_rev);
            if (hal != NULL && hal->pd_phy_set_rx_roles != NULL) {
                hal->pd_phy_set_rx_roles(hal->user_ctx, pe->pwr_role, pe->data_role, pe->active_cc_pin, pe->vconn_source);
            }
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_ACCEPT, now_ms);
            return;
        case PD_CTRL_PING:
            return;
        default:
            pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
            return;
        }
    }
#endif
    pe_reply_unsupported(pe, prl, hal, msg->sop, now_ms);
}

uint32_t pd_pe_step(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                    const fastchg_hal_t *hal, fastchg_interlock_t *il,
                    fastchg_vendor_arena_t *arena,
                    fastchg_cable_info_t *cable, bool sink_tx_ok,
                    bool prl_tx_failed, uint32_t now_ms)
{
    bool can_snk_init_ams;

    if (pe == NULL || prl == NULL || pe->state == PE_STATE_DISABLED) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    pe->snk_tx_ok_cached = sink_tx_ok;
    can_snk_init_ams     = (prl->spec_rev < PD_SPEC_REV_3_0 || sink_tx_ok);

    if (prl_tx_failed && pe->explicit_contract &&
        pe->state != PE_SNK_SOFT_RESET && pe->state != PE_SRC_SOFT_RESET) {
        pe_initiate_soft_reset(pe, prl, ext, hal, il, arena, now_ms);
        return PD_T_SENDER_RESPONSE_MS;
    }

    switch (pe->state) {
    case PE_SNK_STARTUP:
    case PE_SNK_DISCOVERY:
        pe->state          = PE_SNK_WAIT_FOR_CAPABILITIES;
        pe->state_timer_ms = now_ms;
        return PD_T_TYPEC_SINK_WAIT_CAP_MS;

    case PE_SNK_WAIT_FOR_CAPABILITIES:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_TYPEC_SINK_WAIT_CAP_MS)) {
            if (pe->hard_reset_counter < PD_N_HARD_RESET_COUNT) {
                pe->hard_reset_counter++;
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return PD_T_PS_SOURCE_OFF_MS;
            }
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_TYPEC_SINK_WAIT_CAP_MS);

    case PE_SNK_SELECT_CAPABILITY:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS)) {
            if (pe->hard_reset_counter < PD_N_HARD_RESET_COUNT) {
                pe->hard_reset_counter++;
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return PD_T_PS_SOURCE_OFF_MS;
            }
            pe->req_mv         = 0u;
            pe->req_ma         = 0u;
            pe->state          = PE_SNK_WAIT_FOR_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return PD_T_TYPEC_SINK_WAIT_CAP_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS);

    case PE_SNK_TRANSITION_SINK: {
        uint32_t t_ps = pe->epr_mode_active ? PD_T_PS_TRANSITION_EPR_MS : PD_T_PS_TRANSITION_MS;
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, t_ps)) {
            if (pe->hard_reset_counter < PD_N_HARD_RESET_COUNT) {
                pe->hard_reset_counter++;
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return PD_T_PS_SOURCE_OFF_MS;
            }
            pe->req_mv         = 0u;
            pe->req_ma         = 0u;
            pe->state          = PE_SNK_WAIT_FOR_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return PD_T_TYPEC_SINK_WAIT_CAP_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, t_ps);
    }

    case PE_SNK_READY: {
        uint32_t next_w = FASTCHG_WAIT_FOREVER_MS;
        bool phy_idle = (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active);

        if (pe->snk_renegotiate_pending) {
            if (can_snk_init_ams && phy_idle) {
                if (pe_snk_send_request(pe, prl, hal, il, cable, now_ms) == FASTCHG_OK) {
                    return PD_T_SENDER_RESPONSE_MS;
                }
            }
            next_w = fastchg_wakeup_min(next_w, 5u);
        }
        if (!pe->epr_mode_active && !pe->epr_entry_blocked &&
            pe->snk_allow_epr && pe->snk_target_mv > 20000u &&
            (pe->peer_src_pdos[0] & (1UL << 23)) != 0u &&
            (cable == NULL || !cable->present || cable->epr_capable) &&
            can_snk_init_ams && phy_idle) {
            if (pe_snk_try_enter_epr(pe, prl, hal, now_ms) == FASTCHG_OK) {
                return PD_T_SENDER_RESPONSE_MS;
            }
        }
        if (pe->wait_retry_pending) {
            if (fastchg_time_elapsed(now_ms, pe->wait_retry_ms, PD_T_SINK_REQUEST_MS) &&
                can_snk_init_ams && phy_idle) {
                pe->wait_retry_pending = false;
                (void)pe_snk_send_request(pe, prl, hal, il, cable, now_ms);
                return PD_T_SENDER_RESPONSE_MS;
            }
            next_w = fastchg_wakeup_min(next_w, fastchg_time_remaining(now_ms, pe->wait_retry_ms, PD_T_SINK_REQUEST_MS));
        }
        if (pe->epr_mode_active) {
            if (fastchg_time_elapsed(now_ms, pe->keepalive_timer_ms, PD_T_EPR_KEEP_ALIVE_MS) &&
                can_snk_init_ams && phy_idle) {
                uint8_t ka[2] = { PD_EXT_CTRL_EPR_KEEP_ALIVE, 0u };
                pe->keepalive_timer_ms = now_ms;
                (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_EXTENDED_CONTROL, ka, 2u, now_ms);
            }
            next_w = fastchg_wakeup_min(next_w, fastchg_time_remaining(now_ms, pe->keepalive_timer_ms, PD_T_EPR_KEEP_ALIVE_MS));
        } else if (pe->pps_active) {
            if (fastchg_interlock_has(il, FASTCHG_LOCK_DIRECT_CHARGE)) {
                pe->keepalive_timer_ms = now_ms;
            } else {
                if (fastchg_time_elapsed(now_ms, pe->keepalive_timer_ms, PD_T_PPS_REQUEST_MS) &&
                    can_snk_init_ams && phy_idle) {
                    pe->keepalive_timer_ms = now_ms;
                    (void)pe_snk_send_request(pe, prl, hal, il, cable, now_ms);
                }
                next_w = fastchg_wakeup_min(next_w, fastchg_time_remaining(now_ms, pe->keepalive_timer_ms, PD_T_PPS_REQUEST_MS));
            }
        }
        return next_w;
    }

    case PE_SNK_EPR_WAIT_ENTER_ACK:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS)) {
            pe->epr_mode_active   = false;
            pe->epr_entry_blocked = true;
            pe->state             = PE_SNK_READY;
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS);

    case PE_SNK_EPR_WAIT_SRC_CAP:
        /* USB-PD R3.2 Sec 8.3.3.26.1: Missing EPR_Source_Capabilities after ENTER_OK triggers Hard Reset */
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS)) {
            pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
            return PD_T_PS_SOURCE_OFF_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS);

    case PE_SNK_SOFT_RESET:
    case PE_SRC_SOFT_RESET:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS)) {
            pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
            return PD_T_PS_SOURCE_OFF_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS);

    case PE_SNK_TRANSITION_TO_DEFAULT: {
        bool has_vbus_adc = (hal != NULL && hal->vbus_get_mv != NULL);
        uint32_t vbus_mv  = has_vbus_adc ? hal->vbus_get_mv(hal->user_ctx) : 0u;
        uint32_t max_hr_wait = PD_T_PS_SOURCE_OFF_MS + PD_T_SRC_RECOVER_MS + 200u; /* 1750 ms */
        /* Latch vSafe0V falling edge first so slow 20V/48V RC bleed never unmasks false detach */
        if (!has_vbus_adc && fastchg_time_elapsed(now_ms, pe->state_timer_ms, 50u)) {
            pe->hr_seen_vsafe0v = true;
        } else if (vbus_mv <= PD_T_VSAFE0V_MAX_MV) {
            pe->hr_seen_vsafe0v = true;
        }
        if ((pe->hr_seen_vsafe0v && has_vbus_adc && vbus_mv >= PD_T_VSAFE5V_MIN_MV) ||
            (!has_vbus_adc && fastchg_time_elapsed(now_ms, pe->state_timer_ms, 120u)) ||
            fastchg_time_elapsed(now_ms, pe->state_timer_ms, max_hr_wait)) {
            if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_HARD_RESET); }
            pe->state          = PE_SNK_WAIT_FOR_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return PD_T_TYPEC_SINK_WAIT_CAP_MS;
        }
        return 10u;
    }

    case PE_PRS_WAIT_ACCEPT:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS)) {
            if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY); }
            pe->state = (pe->pwr_role == FASTCHG_ROLE_SRC) ? PE_SRC_READY : PE_SNK_READY;
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS);

    case PE_PRS_SRC_TO_SNK_PS_OFF:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, 35u) && !prl->tx_awaiting_gcrc) {
            if (hal != NULL) {
                if (hal->src_enable_vbus != NULL) { hal->src_enable_vbus(hal->user_ctx, false); }
                if (hal->vbus_discharge != NULL)  { hal->vbus_discharge(hal->user_ctx, true);   }
            }
            pe->state          = PE_PRS_SRC_TO_SNK_WAIT_VSAFE0V;
            pe->state_timer_ms = now_ms;
            return 5u;
        }
        return 10u;

    case PE_PRS_SRC_TO_SNK_WAIT_VSAFE0V: {
        uint32_t vbus_mv = (hal != NULL && hal->vbus_get_mv != NULL) ? hal->vbus_get_mv(hal->user_ctx) : 0u;
        if (vbus_mv <= PD_T_VSAFE0V_MAX_MV && !prl->tx_awaiting_gcrc) {
            pe_clear_contract_state(pe, ext);
            pe->contract_mv     = 5000u;
            pe->contract_ma     = 500u;
            pe->svdm_id_probed  = false;
            pe->svdm_probed     = false;
            pe->svdm_id_retries = 0u;
            pe->pwr_role        = FASTCHG_ROLE_SNK;
            pd_prl_set_roles(prl, FASTCHG_ROLE_SNK, pe->data_role, prl->spec_rev);
            if (il != NULL) {
                if (arena != NULL) {
                    fastchg_interlock_release_arena(il, arena, FASTCHG_ARENA_FREE);
                }
                fastchg_interlock_clear(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE);
            }
            if (hal != NULL) {
                if (hal->vbus_discharge != NULL) { hal->vbus_discharge(hal->user_ctx, false); }
                if (hal->cc_set_pull != NULL)    { hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RD); }
                if (hal->pd_phy_set_rx_roles != NULL) {
                    hal->pd_phy_set_rx_roles(hal->user_ctx, FASTCHG_ROLE_SNK, pe->data_role,
                                             pe->active_cc_pin, pe->vconn_source);
                }
            }
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_PS_RDY, now_ms);
            pe->state          = PE_PRS_SRC_TO_SNK_WAIT_PS_RDY;
            pe->state_timer_ms = now_ms;
            return PD_T_PS_SOURCE_ON_MS;
        }
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SAFE_0V_MS)) {
            if (hal != NULL && hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, false);
            }
            pe->error_recovery_req = true;
            pe->state              = PE_STATE_DISABLED;
            return 0u;
        }
        return 5u;
    }

    case PE_PRS_SNK_TO_SRC_TURN_ON_VBUS: {
        uint32_t vbus_mv = (hal != NULL && hal->vbus_get_mv != NULL) ? hal->vbus_get_mv(hal->user_ctx) : 5000u;
        if (vbus_mv >= PD_T_VSAFE5V_MIN_MV && !prl->tx_awaiting_gcrc) {
            if (il != NULL) {
                fastchg_interlock_clear(il, FASTCHG_LOCK_PR_SWAP_BUSY);
            }
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_PS_RDY, now_ms);
            pe->state          = PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return 20u;
        }
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, 275u)) {
            pe->error_recovery_req = true;
            pe->state              = PE_STATE_DISABLED;
            return 0u;
        }
        return 5u;
    }

    case PE_PRS_SNK_TO_SRC_WAIT_PS_RDY:
    case PE_PRS_SRC_TO_SNK_WAIT_PS_RDY: {
        uint32_t limit_ms = (pe->state == PE_PRS_SNK_TO_SRC_WAIT_PS_RDY)
                          ? PD_T_PS_SOURCE_OFF_MS : PD_T_PS_SOURCE_ON_MS;
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, limit_ms)) {
            /* USB-PD R3.2 Sec 8.3.3.18: PR_Swap PS_RDY timeout MUST enter Type-C ErrorRecovery */
            pe->error_recovery_req = true;
            pe->state              = PE_STATE_DISABLED;
            return 0u;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, limit_ms);
    }

    case PE_SRC_STARTUP:
        if (!pe->cable_probed) {
            pe->cable_probed   = true;
            pe->state          = PE_SRC_CABLE_DISCOVERY;
            pe->state_timer_ms = now_ms;
            (void)pd_svdm_discover_cable(prl, hal, now_ms);
            return 30u;
        }
        pe->state          = PE_SRC_SEND_CAPABILITIES;
        pe->state_timer_ms = now_ms;
        return 0u;

    case PE_SRC_CABLE_DISCOVERY:
        if ((cable != NULL && cable->present) ||
            fastchg_time_elapsed(now_ms, pe->state_timer_ms, 40u)) {
            pe->state          = PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return 0u;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, 40u);

    case PE_SRC_SEND_CAPABILITIES:
        if (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active) {
            if (pe->caps_counter < PD_N_CAPS_COUNT) {
                pe->caps_counter++;
                (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_SOURCE_CAP,
                                       pe->local_src_pdos, pe->local_src_spr_cnt, now_ms);
                pe->state          = PE_SRC_NEGOTIATE_CAPABILITY;
                pe->state_timer_ms = now_ms;
                return PD_T_TYPEC_SEND_SRC_CAP_MS;
            }
        }
        return PD_T_TYPEC_SEND_SRC_CAP_MS;

    case PE_SRC_NEGOTIATE_CAPABILITY:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_TYPEC_SEND_SRC_CAP_MS)) {
            pe->state          = PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms = now_ms;
            return 0u;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_TYPEC_SEND_SRC_CAP_MS);

    case PE_SRC_TRANSITION_SUPPLY:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, 25u)) {
            /* Commit Source staged request right as physical VBUS setpoint updates! */
            pe->contract_mv      = pe->req_mv;
            pe->contract_ma      = pe->req_ma;
            pe->active_rdo       = pe->req_rdo;
            pe->selected_obj_pos = pe->req_obj_pos;
            pe->pps_active       = pe->req_pps;
            pe->avs_active       = pe->req_avs;
            pe->req_mv           = 0u;
            pe->req_ma           = 0u;
            if (hal != NULL && hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, pe->contract_mv, pe->contract_ma);
            }
            pe->state          = PE_SRC_SEND_PS_RDY;
            pe->state_timer_ms = now_ms;
            return 5u;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, 25u);

    case PE_SRC_SEND_PS_RDY:
        if (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active) {
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_PS_RDY, now_ms);
            pe->explicit_contract  = true;
            pe->caps_counter       = 0u;
            pe->keepalive_timer_ms = now_ms;
            if (il != NULL) {
                fastchg_interlock_clear(il, FASTCHG_LOCK_HARD_RESET);
                fastchg_interlock_set(il, FASTCHG_LOCK_PD_EXPLICIT);
            }
            pe->state = PE_SRC_READY;
        }
        return 10u;

    case PE_SRC_EPR_SEND_ENTER_OK:
        if (!prl->tx_awaiting_gcrc) {
            uint32_t resp = ((uint32_t)PD_EPR_ACTION_ENTER_OK << 24);
            pe->epr_mode_active    = true;
            pe->keepalive_timer_ms = now_ms;
            (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &resp, 1u, now_ms);
            pe->state          = PE_SRC_EPR_SEND_SOURCE_CAP;
            pe->state_timer_ms = now_ms;
            return 5u;
        }
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS)) {
            pe->state = PE_SRC_READY;
        }
        return 2u;

    case PE_SRC_EPR_SEND_SOURCE_CAP:
        if (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active) {
            if (pe_src_send_epr_caps(pe, prl, hal, now_ms) == FASTCHG_OK) {
                pe->state          = PE_SRC_EPR_WAIT_REQUEST;
                pe->state_timer_ms = now_ms;
                return 15u;
            }
        }
        return 5u;

    case PE_SRC_EPR_WAIT_REQUEST:
        /* Wait until multi-chunk EPR_Source_Capabilities finishes + tSenderResponse */
        if (prl->tx_awaiting_gcrc || prl->ext_tx_active) {
            pe->state_timer_ms = now_ms;
            return 5u;
        }
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS)) {
            pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
            return PD_T_PS_HARD_RESET_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_SENDER_RESPONSE_MS);

    case PE_SRC_READY: {
        bool phy_idle = (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active);
        if (pe->src_renegotiate_pending && phy_idle) {
            pe->src_renegotiate_pending = false;
            pe->caps_counter            = 0u;
            pe->state                   = pe->epr_mode_active ? PE_SRC_EPR_SEND_SOURCE_CAP : PE_SRC_SEND_CAPABILITIES;
            pe->state_timer_ms          = now_ms;
            return 0u;
        }
        if (pe->epr_mode_active) {
            /* USB-PD R3.2 Sec 8.3.3.26 / CTS SNK3.10#6: Send EPR_Mode(EXIT), then immediately
             * transition to PE_SRC_SEND_CAPABILITIES so Sink receives SPR Source_Capabilities! */
            if (pe->local_src_pdo_cnt <= 7u && pe->contract_mv <= 20000u && phy_idle) {
                uint32_t exit_do = ((uint32_t)PD_EPR_ACTION_EXIT << 24);
                if (pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_EPR_MODE, &exit_do, 1u, now_ms) == FASTCHG_OK) {
                    pe->epr_mode_active = false;
                    pe->caps_counter    = 0u;
                    pe->state           = PE_SRC_SEND_CAPABILITIES;
                    pe->state_timer_ms  = now_ms;
                    return PD_T_RETRY_TIMEOUT_MS;
                }
                return 2u;
            }
            if (fastchg_time_elapsed(now_ms, pe->keepalive_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS)) {
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return PD_T_PS_HARD_RESET_MS;
            }
            return fastchg_time_remaining(now_ms, pe->keepalive_timer_ms, PD_T_EPR_SOURCE_TIMEOUT_MS);
        }
        if (pe->pps_active) {
            if (fastchg_interlock_has(il, FASTCHG_LOCK_DIRECT_CHARGE)) {
                pe->keepalive_timer_ms = now_ms;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (fastchg_time_elapsed(now_ms, pe->keepalive_timer_ms, PD_T_PPS_TIMEOUT_MS)) {
                pe_send_hard_reset_and_trigger(pe, prl, ext, hal, il, arena, now_ms);
                return PD_T_PS_HARD_RESET_MS;
            }
            return fastchg_time_remaining(now_ms, pe->keepalive_timer_ms, PD_T_PPS_TIMEOUT_MS);
        }
        return FASTCHG_WAIT_FOREVER_MS;
    }

    case PE_SRC_HARD_RESET:
        /* USB-PD R3.2 Sec 8.3.3.2.12: Wait tPSHardReset (30ms) before turning VBUS off */
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_PS_HARD_RESET_MS)) {
            if (hal != NULL) {
                if (hal->src_enable_vbus != NULL) { hal->src_enable_vbus(hal->user_ctx, false); }
                if (hal->vbus_discharge != NULL)  { hal->vbus_discharge(hal->user_ctx, true);   }
            }
            pe->state          = PE_SRC_TRANSITION_TO_DEFAULT;
            pe->state_timer_ms = now_ms;
            return PD_T_SRC_RECOVER_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_PS_HARD_RESET_MS);

    case PE_SRC_TRANSITION_TO_DEFAULT:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_SRC_RECOVER_MS)) {
            if (hal != NULL) {
                if (hal->vbus_discharge != NULL)     { hal->vbus_discharge(hal->user_ctx, false); }
                if (hal->src_set_vbus_mv_ma != NULL) { (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 1500u); }
                if (hal->src_enable_vbus != NULL)    { hal->src_enable_vbus(hal->user_ctx, true); }
            }
            if (il != NULL) { fastchg_interlock_clear(il, FASTCHG_LOCK_HARD_RESET); }
            pe->state          = PE_SRC_STARTUP;
            pe->state_timer_ms = now_ms;
            return 0u;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_SRC_RECOVER_MS);

    case PE_BIST_CARRIER_MODE_2:
        if (fastchg_time_elapsed(now_ms, pe->state_timer_ms, PD_T_BIST_CONT_MODE_MS)) {
            if (hal != NULL && hal->pd_phy_bist_cm2 != NULL) {
                hal->pd_phy_bist_cm2(hal->user_ctx, false);
            }
            pe->state = (pe->pwr_role == FASTCHG_ROLE_SRC) ? PE_SRC_READY : PE_SNK_READY;
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return fastchg_time_remaining(now_ms, pe->state_timer_ms, PD_T_BIST_CONT_MODE_MS);

    case PE_BIST_TEST_DATA:
        return FASTCHG_WAIT_FOREVER_MS;

    default:
        return 50u;
    }
}

#else
typedef int fastchg_pd_pe_disabled_tu;
#endif /* FASTCHG_ENABLE_PD */
