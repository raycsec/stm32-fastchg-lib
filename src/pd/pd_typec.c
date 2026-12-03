/**
 * @file pd_typec.c
 * @brief Complete USB Type-C Rev 2.4 State Machine:
 *        - Edge-latched Ra VCONN (zero oscillation)
 *        - Dynamic vSinkDisconnectPD (supports 3.3V PPS without false detach)
 *        - Hard_Reset & PR_Swap VBUS-drop detach suppression
 *        - DRP toggle wakeup preservation (35ms half-period => 70ms full tDRP)
 *        - Separate Rp (`debounce_start_ms`) and Open (`detach_start_ms`) timers
 *          across AttachWait.SNK, Try.SNK, and TryWait.SNK.
 */
#include "fastchg/pd_typec.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_PD

static bool cc_is_snk_rp(fastchg_cc_level_t lvl)
{
    return (lvl == FASTCHG_CC_SNK_DEF ||
            lvl == FASTCHG_CC_SNK_1P5 ||
            lvl == FASTCHG_CC_SNK_3P0);
}

static uint32_t typec_unattached_wakeup(const pd_typec_t *tc)
{
    return (tc->cfg_role == FASTCHG_ROLE_DRP) ? PD_T_DRP_TOGGLE_MS : FASTCHG_WAIT_FOREVER_MS;
}

static void typec_enter_unattached_snk(pd_typec_t *tc, const fastchg_hal_t *hal, uint32_t now_ms)
{
    tc->state                 = TYPEC_UNATTACHED_SNK;
    tc->state_enter_ms        = now_ms;
    tc->active_cc_pin         = 0u;
    tc->vconn_on              = false;
    tc->ra_detected           = false;
    tc->sink_tx_ok            = false;
    tc->pd_explicit_contract  = false;
    tc->in_hard_reset_or_prs  = false;
    tc->vbus_disc_thresh_mv   = 3670u;
    tc->detach_debouncing     = false;

    if (hal != NULL) {
        if (hal->vconn_enable != NULL) {
            hal->vconn_enable(hal->user_ctx, 1u, false);
            hal->vconn_enable(hal->user_ctx, 2u, false);
        }
        if (hal->src_enable_vbus != NULL) {
            hal->src_enable_vbus(hal->user_ctx, false);
        }
        if (hal->cc_set_pull != NULL) {
            hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RD);
        }
    }
}

static void typec_enter_unattached_src(pd_typec_t *tc, const fastchg_hal_t *hal, uint32_t now_ms)
{
    tc->state                 = TYPEC_UNATTACHED_SRC;
    tc->state_enter_ms        = now_ms;
    tc->active_cc_pin         = 0u;
    tc->vconn_on              = false;
    tc->ra_detected           = false;
    tc->sink_tx_ok            = false;
    tc->pd_explicit_contract  = false;
    tc->in_hard_reset_or_prs  = false;
    tc->vbus_disc_thresh_mv   = 3670u;
    tc->detach_debouncing     = false;

    if (hal != NULL) {
        if (hal->vconn_enable != NULL) {
            hal->vconn_enable(hal->user_ctx, 1u, false);
            hal->vconn_enable(hal->user_ctx, 2u, false);
        }
        if (hal->src_enable_vbus != NULL) {
            hal->src_enable_vbus(hal->user_ctx, false);
        }
        if (hal->cc_set_rp_level != NULL) {
            hal->cc_set_rp_level(hal->user_ctx, tc->src_rp_level);
        }
        if (hal->cc_set_pull != NULL) {
            hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RP);
        }
    }
}

static void typec_enter_attached_src(pd_typec_t *tc, const fastchg_hal_t *hal,
                                     fastchg_cc_level_t cc1, fastchg_cc_level_t cc2,
                                     uint32_t now_ms)
{
    fastchg_cc_level_t other_cc;
    uint8_t vconn_pin;

    if (cc1 == FASTCHG_CC_SRC_RD) {
        tc->active_cc_pin = 1u;
        other_cc          = cc2;
        vconn_pin         = 2u;
    } else {
        tc->active_cc_pin = 2u;
        other_cc          = cc1;
        vconn_pin         = 1u;
    }

    tc->state                = TYPEC_ATTACHED_SRC;
    tc->state_enter_ms       = now_ms;
    tc->detach_debouncing    = false;
    tc->in_hard_reset_or_prs = false;
    tc->ra_detected          = (other_cc == FASTCHG_CC_SRC_RA);
    tc->vconn_on             = tc->ra_detected;

    if (hal != NULL) {
        if (hal->vbus_discharge != NULL) {
            hal->vbus_discharge(hal->user_ctx, false);
        }
        if (tc->vconn_on && hal->vconn_enable != NULL) {
            hal->vconn_enable(hal->user_ctx, vconn_pin, true);
        }
        if (hal->src_set_vbus_mv_ma != NULL) {
            (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u,
                                          (tc->src_rp_level == FASTCHG_RP_3P0A) ? 3000u :
                                          (tc->src_rp_level == FASTCHG_RP_1P5A) ? 1500u : 500u);
        }
        if (hal->src_enable_vbus != NULL) {
            hal->src_enable_vbus(hal->user_ctx, true);
        }
    }
}

static void typec_enter_attached_snk(pd_typec_t *tc, const fastchg_hal_t *hal,
                                     fastchg_cc_level_t cc1, fastchg_cc_level_t cc2,
                                     uint32_t now_ms)
{
    if (cc_is_snk_rp(cc1) && (!cc_is_snk_rp(cc2) || cc1 >= cc2)) {
        tc->active_cc_pin   = 1u;
        tc->snk_rp_detected = cc1;
    } else {
        tc->active_cc_pin   = 2u;
        tc->snk_rp_detected = cc2;
    }
    tc->sink_tx_ok           = (tc->snk_rp_detected == FASTCHG_CC_SNK_3P0);
    tc->state                = TYPEC_ATTACHED_SNK;
    tc->state_enter_ms       = now_ms;
    tc->detach_debouncing    = false;
    tc->in_hard_reset_or_prs = false;
    tc->vbus_disc_thresh_mv  = 3670u;

    if (hal != NULL && hal->snk_enable_path != NULL) {
        hal->snk_enable_path(hal->user_ctx, true);
    }
}

void pd_typec_init(pd_typec_t *tc, fastchg_role_t role,
                   pd_typec_try_pref_t try_pref, fastchg_rp_level_t src_rp)
{
    if (tc == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*tc); ++i) {
        ((uint8_t *)tc)[i] = 0u;
    }
    tc->cfg_role            = role;
    tc->try_pref            = try_pref;
    tc->src_rp_level        = src_rp;
    tc->state               = TYPEC_DISABLED;
    tc->vbus_disc_thresh_mv = 3670u;
}

void pd_typec_error_recovery(pd_typec_t *tc, const fastchg_hal_t *hal, uint32_t now_ms)
{
    if (tc == NULL) {
        return;
    }
    tc->state          = TYPEC_ERROR_RECOVERY;
    tc->state_enter_ms = now_ms;
    tc->vconn_on       = false;
    if (hal != NULL) {
        if (hal->vconn_enable != NULL) {
            hal->vconn_enable(hal->user_ctx, 1u, false);
            hal->vconn_enable(hal->user_ctx, 2u, false);
        }
        if (hal->src_enable_vbus != NULL) {
            hal->src_enable_vbus(hal->user_ctx, false);
        }
        if (hal->snk_enable_path != NULL) {
            hal->snk_enable_path(hal->user_ctx, false);
        }
        if (hal->cc_set_pull != NULL) {
            hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_OPEN);
        }
    }
}

void pd_typec_force_role_after_pr_swap(pd_typec_t *tc, const fastchg_hal_t *hal,
                                       fastchg_role_t new_role, uint32_t now_ms)
{
    if (tc == NULL) {
        return;
    }
    tc->detach_debouncing    = false;
    tc->in_hard_reset_or_prs = false;
    tc->state_enter_ms       = now_ms;
    tc->vbus_disc_thresh_mv  = 3670u;
    if (new_role == FASTCHG_ROLE_SRC) {
        tc->state      = TYPEC_ATTACHED_SRC;
        tc->sink_tx_ok = false;
    } else {
        fastchg_cc_level_t cc1 = FASTCHG_CC_OPEN, cc2 = FASTCHG_CC_OPEN;
        tc->state = TYPEC_ATTACHED_SNK;
        if (hal != NULL && hal->cc_get_state != NULL) {
            hal->cc_get_state(hal->user_ctx, &cc1, &cc2);
        }
        tc->snk_rp_detected = (tc->active_cc_pin == 2u) ? cc2 : cc1;
        tc->sink_tx_ok      = (tc->snk_rp_detected == FASTCHG_CC_SNK_3P0);
    }
}

void pd_typec_update_sink_contract_mv(pd_typec_t *tc, uint32_t contract_mv)
{
    if (tc == NULL) {
        return;
    }
    if (contract_mv < 5000u && contract_mv >= 3000u) {
        uint32_t dyn = (contract_mv * 8u) / 10u;
        tc->vbus_disc_thresh_mv = (uint16_t)((dyn < 2400u) ? 2400u : dyn);
    } else {
        tc->vbus_disc_thresh_mv = 3670u;
    }
}

uint32_t pd_typec_get_default_current_ma(const pd_typec_t *tc)
{
    if (tc == NULL) {
        return 500u;
    }
    if (tc->state == TYPEC_ATTACHED_SRC) {
        return (tc->src_rp_level == FASTCHG_RP_3P0A) ? 3000u :
               (tc->src_rp_level == FASTCHG_RP_1P5A) ? 1500u : 500u;
    }
    if (tc->state != TYPEC_ATTACHED_SNK) {
        return 0u;
    }
    switch (tc->snk_rp_detected) {
    case FASTCHG_CC_SNK_3P0: return 3000u;
    case FASTCHG_CC_SNK_1P5: return 1500u;
    default:                 return 500u;
    }
}

pd_typec_event_t pd_typec_step(pd_typec_t *tc, const fastchg_hal_t *hal,
                               uint32_t now_ms, uint32_t *out_next_wakeup_ms)
{
    fastchg_cc_level_t cc1 = FASTCHG_CC_OPEN;
    fastchg_cc_level_t cc2 = FASTCHG_CC_OPEN;
    uint32_t vbus_mv = 0u;
    uint32_t wakeup = FASTCHG_WAIT_FOREVER_MS;
    pd_typec_event_t evt = TYPEC_EVT_NONE;

    if (tc == NULL || hal == NULL) {
        if (out_next_wakeup_ms != NULL) {
            *out_next_wakeup_ms = wakeup;
        }
        return TYPEC_EVT_NONE;
    }

    if (hal->cc_get_state != NULL) {
        hal->cc_get_state(hal->user_ctx, &cc1, &cc2);
    }
    if (hal->vbus_get_mv != NULL) {
        vbus_mv = hal->vbus_get_mv(hal->user_ctx);
    }

    switch (tc->state) {
    case TYPEC_DISABLED:
        if (tc->cfg_role == FASTCHG_ROLE_SRC) {
            typec_enter_unattached_src(tc, hal, now_ms);
        } else {
            typec_enter_unattached_snk(tc, hal, now_ms);
        }
        wakeup = typec_unattached_wakeup(tc);
        break;

    case TYPEC_ERROR_RECOVERY:
        if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_SRC_RECOVER_MS)) {
            if (tc->cfg_role == FASTCHG_ROLE_SRC) {
                typec_enter_unattached_src(tc, hal, now_ms);
            } else {
                typec_enter_unattached_snk(tc, hal, now_ms);
            }
            wakeup = typec_unattached_wakeup(tc);
        } else {
            wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_SRC_RECOVER_MS);
        }
        break;

    case TYPEC_UNATTACHED_SNK:
        if (cc_is_snk_rp(cc1) || cc_is_snk_rp(cc2)) {
            tc->state             = TYPEC_ATTACH_WAIT_SNK;
            tc->state_enter_ms    = now_ms;
            tc->debounce_start_ms = now_ms;
            tc->detach_debouncing = false;
            wakeup                = PD_T_CC_DEBOUNCE_MS;
        } else if (tc->cfg_role == FASTCHG_ROLE_DRP) {
            if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_DRP_TOGGLE_MS)) {
                typec_enter_unattached_src(tc, hal, now_ms);
                wakeup = PD_T_DRP_TOGGLE_MS;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_DRP_TOGGLE_MS);
            }
        }
        break;

    case TYPEC_ATTACH_WAIT_SNK:
        /* Type-C R2.4 Sec 4.5.2.2.3.2: Require tPDDebounce Open before exiting AttachWait.SNK */
        if (!cc_is_snk_rp(cc1) && !cc_is_snk_rp(cc2)) {
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                typec_enter_unattached_snk(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        } else {
            tc->detach_debouncing = false;
            if (fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS)) {
                if (vbus_mv >= 4000u) {
                    if (tc->cfg_role == FASTCHG_ROLE_DRP && tc->try_pref == TYPEC_TRY_PREFER_SRC) {
                        tc->state             = TYPEC_TRY_SRC;
                        tc->state_enter_ms    = now_ms;
                        tc->debounce_start_ms = now_ms;
                        if (hal->cc_set_rp_level != NULL) {
                            hal->cc_set_rp_level(hal->user_ctx, tc->src_rp_level);
                        }
                        if (hal->cc_set_pull != NULL) {
                            hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RP);
                        }
                        wakeup = PD_T_PD_DEBOUNCE_MS;
                    } else {
                        typec_enter_attached_snk(tc, hal, cc1, cc2, now_ms);
                        evt = TYPEC_EVT_ATTACHED_SNK;
                    }
                } else if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, 800u)) {
                    typec_enter_unattached_snk(tc, hal, now_ms);
                    wakeup = typec_unattached_wakeup(tc);
                } else {
                    wakeup = 10u;
                }
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS);
            }
        }
        break;

    case TYPEC_ATTACHED_SNK: {
        /* Suppress VBUS-drop detach during Hard Reset or PR_Swap */
        if (!tc->in_hard_reset_or_prs && vbus_mv < (uint32_t)tc->vbus_disc_thresh_mv) {
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                if (hal->snk_enable_path != NULL) {
                    hal->snk_enable_path(hal->user_ctx, false);
                }
                typec_enter_unattached_snk(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
                evt    = TYPEC_EVT_DETACHED;
                break;
            }
            wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
        } else {
            fastchg_cc_level_t active_lvl = (tc->active_cc_pin == 1u) ? cc1 : cc2;
            tc->detach_debouncing = false;
            if (cc_is_snk_rp(active_lvl) && active_lvl != tc->snk_rp_detected) {
                tc->snk_rp_detected = active_lvl;
                tc->sink_tx_ok      = (active_lvl == FASTCHG_CC_SNK_3P0);
                evt = TYPEC_EVT_RP_CHANGED;
            }
        }
        break;
    }

    case TYPEC_UNATTACHED_SRC: {
        bool has_rd  = (cc1 == FASTCHG_CC_SRC_RD || cc2 == FASTCHG_CC_SRC_RD);
        bool both_ra = (cc1 == FASTCHG_CC_SRC_RA && cc2 == FASTCHG_CC_SRC_RA);
        if (has_rd || both_ra) {
            tc->state             = TYPEC_ATTACH_WAIT_SRC;
            tc->state_enter_ms    = now_ms;
            tc->debounce_start_ms = now_ms;
            tc->prev_cc1          = cc1;
            tc->prev_cc2          = cc2;
            if (vbus_mv > PD_T_VSAFE0V_MAX_MV && hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, true);
            }
            wakeup = PD_T_CC_DEBOUNCE_MS;
        } else if (tc->cfg_role == FASTCHG_ROLE_DRP) {
            if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_DRP_TOGGLE_MS)) {
                typec_enter_unattached_snk(tc, hal, now_ms);
                wakeup = PD_T_DRP_TOGGLE_MS;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_DRP_TOGGLE_MS);
            }
        }
        break;
    }

    case TYPEC_ATTACH_WAIT_SRC: {
        bool rd1     = (cc1 == FASTCHG_CC_SRC_RD);
        bool rd2     = (cc2 == FASTCHG_CC_SRC_RD);
        bool both_ra = (cc1 == FASTCHG_CC_SRC_RA && cc2 == FASTCHG_CC_SRC_RA);

        if (!rd1 && !rd2 && !both_ra) {
            if (hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, false);
            }
            typec_enter_unattached_src(tc, hal, now_ms);
            wakeup = typec_unattached_wakeup(tc);
            break;
        }

        /* Reset tCCDebounce if CC tuple changed (e.g. single Rd <-> Rd+Rd <-> Ra+Ra) */
        if (cc1 != tc->prev_cc1 || cc2 != tc->prev_cc2) {
            tc->prev_cc1          = cc1;
            tc->prev_cc2          = cc2;
            tc->debounce_start_ms = now_ms;
        }

        if (!fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS)) {
            wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS);
            break;
        }

        if (both_ra) {
            tc->state             = TYPEC_AUDIO_ACCESSORY;
            tc->state_enter_ms    = now_ms;
            tc->detach_debouncing = false;
            evt = TYPEC_EVT_AUDIO_ACC;
            break;
        }

        if (vbus_mv > PD_T_VSAFE0V_MAX_MV) {
            if (hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, true);
            }
            wakeup = 10u;
            break;
        }

        if (rd1 && rd2) {
            tc->state             = TYPEC_DEBUG_ACCESSORY_SRC;
            tc->state_enter_ms    = now_ms;
            tc->detach_debouncing = false;
            tc->vconn_on          = false;
            if (hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, false);
            }
            if (hal->src_set_vbus_mv_ma != NULL) {
                (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 500u);
            }
            if (hal->src_enable_vbus != NULL) {
                hal->src_enable_vbus(hal->user_ctx, true);
            }
            evt = TYPEC_EVT_DEBUG_ACC;
            break;
        }

        if (tc->cfg_role == FASTCHG_ROLE_DRP && tc->try_pref == TYPEC_TRY_PREFER_SNK) {
            tc->state             = TYPEC_TRY_SNK;
            tc->state_enter_ms    = now_ms;
            tc->debounce_start_ms = now_ms;
            tc->detach_debouncing = false;
            if (hal->vbus_discharge != NULL) {
                hal->vbus_discharge(hal->user_ctx, false);
            }
            if (hal->cc_set_pull != NULL) {
                hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RD);
            }
            wakeup = PD_T_DRP_TRY_MS;
        } else {
            typec_enter_attached_src(tc, hal, cc1, cc2, now_ms);
            evt = TYPEC_EVT_ATTACHED_SRC;
        }
        break;
    }

    case TYPEC_ATTACHED_SRC: {
        fastchg_cc_level_t active_lvl = (tc->active_cc_pin == 1u) ? cc1 : cc2;
        if (!tc->in_hard_reset_or_prs && active_lvl != FASTCHG_CC_SRC_RD) {
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                if (tc->cfg_role == FASTCHG_ROLE_DRP) {
                    typec_enter_unattached_snk(tc, hal, now_ms);
                } else {
                    typec_enter_unattached_src(tc, hal, now_ms);
                }
                wakeup = typec_unattached_wakeup(tc);
                evt    = TYPEC_EVT_DETACHED;
                break;
            }
            wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
        } else {
            tc->detach_debouncing = false;
        }
        break;
    }

    case TYPEC_TRY_SRC: {
        bool single_rd = ((cc1 == FASTCHG_CC_SRC_RD) != (cc2 == FASTCHG_CC_SRC_RD));
        if (single_rd) {
            if (fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                if (vbus_mv <= PD_T_VSAFE0V_MAX_MV) {
                    typec_enter_attached_src(tc, hal, cc1, cc2, now_ms);
                    evt = TYPEC_EVT_ATTACHED_SRC;
                } else {
                    if (hal->vbus_discharge != NULL) {
                        hal->vbus_discharge(hal->user_ctx, true);
                    }
                    wakeup = 10u;
                }
                break;
            }
            wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS);
        } else {
            tc->debounce_start_ms = now_ms;
            if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_MS)) {
                tc->state             = TYPEC_TRY_WAIT_SNK;
                tc->state_enter_ms    = now_ms;
                tc->debounce_start_ms = now_ms;
                tc->detach_debouncing = false;
                if (hal->cc_set_pull != NULL) {
                    hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RD);
                }
                wakeup = PD_T_CC_DEBOUNCE_MS;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_MS);
            }
        }
        break;
    }

    case TYPEC_TRY_WAIT_SNK:
        /* Type-C R2.4 Sec 4.5.2.2.9.2: Rp for tCCDebounce + VBUS -> Attached.SNK; Open for tPDDebounce -> Unattached.SNK */
        if (cc_is_snk_rp(cc1) || cc_is_snk_rp(cc2)) {
            tc->detach_debouncing = false;
            if (fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS)) {
                if (vbus_mv >= 4000u) {
                    typec_enter_attached_snk(tc, hal, cc1, cc2, now_ms);
                    evt = TYPEC_EVT_ATTACHED_SNK;
                } else if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, 800u)) {
                    typec_enter_unattached_snk(tc, hal, now_ms);
                    wakeup = typec_unattached_wakeup(tc);
                } else {
                    wakeup = 10u;
                }
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_CC_DEBOUNCE_MS);
            }
        } else {
            tc->debounce_start_ms = now_ms;
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                typec_enter_unattached_snk(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        }
        break;

    case TYPEC_TRY_SNK:
        if (!fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_MS)) {
            wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_MS);
            tc->debounce_start_ms = now_ms;
            tc->detach_debouncing = false;
            break;
        }
        if (cc_is_snk_rp(cc1) || cc_is_snk_rp(cc2)) {
            tc->detach_debouncing = false;
            if (fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                if (vbus_mv >= 4000u) {
                    typec_enter_attached_snk(tc, hal, cc1, cc2, now_ms);
                    evt = TYPEC_EVT_ATTACHED_SNK;
                } else if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, 800u)) {
                    typec_enter_unattached_snk(tc, hal, now_ms);
                    wakeup = typec_unattached_wakeup(tc);
                } else {
                    wakeup = 10u;
                }
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        } else {
            tc->debounce_start_ms = now_ms;
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                tc->state             = TYPEC_TRY_WAIT_SRC;
                tc->state_enter_ms    = now_ms;
                tc->debounce_start_ms = now_ms;
                tc->detach_debouncing = false;
                if (hal->cc_set_rp_level != NULL) {
                    hal->cc_set_rp_level(hal->user_ctx, tc->src_rp_level);
                }
                if (hal->cc_set_pull != NULL) {
                    hal->cc_set_pull(hal->user_ctx, FASTCHG_CC_PULL_RP);
                }
                wakeup = PD_T_PD_DEBOUNCE_MS;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        }
        break;

    case TYPEC_TRY_WAIT_SRC: {
        bool single_rd = ((cc1 == FASTCHG_CC_SRC_RD) != (cc2 == FASTCHG_CC_SRC_RD));
        if (single_rd) {
            if (fastchg_time_elapsed(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                if (vbus_mv <= PD_T_VSAFE0V_MAX_MV) {
                    typec_enter_attached_src(tc, hal, cc1, cc2, now_ms);
                    evt = TYPEC_EVT_ATTACHED_SRC;
                } else {
                    if (hal->vbus_discharge != NULL) {
                        hal->vbus_discharge(hal->user_ctx, true);
                    }
                    wakeup = 10u;
                }
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->debounce_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        } else {
            tc->debounce_start_ms = now_ms;
            if (fastchg_time_elapsed(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_WAIT_MS)) {
                typec_enter_unattached_snk(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->state_enter_ms, PD_T_DRP_TRY_WAIT_MS);
            }
        }
        break;
    }

    case TYPEC_AUDIO_ACCESSORY:
        if (cc1 == FASTCHG_CC_OPEN || cc2 == FASTCHG_CC_OPEN) {
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_CC_DEBOUNCE_MS)) {
                typec_enter_unattached_src(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
                evt    = TYPEC_EVT_DETACHED;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_CC_DEBOUNCE_MS);
            }
        } else {
            tc->detach_debouncing = false;
        }
        break;

    case TYPEC_DEBUG_ACCESSORY_SRC:
        if (cc1 == FASTCHG_CC_OPEN && cc2 == FASTCHG_CC_OPEN) {
            if (!tc->detach_debouncing) {
                tc->detach_debouncing = true;
                tc->detach_start_ms   = now_ms;
            }
            if (fastchg_time_elapsed(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS)) {
                typec_enter_unattached_src(tc, hal, now_ms);
                wakeup = typec_unattached_wakeup(tc);
                evt    = TYPEC_EVT_DETACHED;
            } else {
                wakeup = fastchg_time_remaining(now_ms, tc->detach_start_ms, PD_T_PD_DEBOUNCE_MS);
            }
        } else {
            tc->detach_debouncing = false;
        }
        break;
    }

    if (out_next_wakeup_ms != NULL) {
        *out_next_wakeup_ms = wakeup;
    }
    return evt;
}

#else
typedef int fastchg_pd_typec_disabled_tu;
#endif /* FASTCHG_ENABLE_PD */
