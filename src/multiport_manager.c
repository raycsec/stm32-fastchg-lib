/**
 * @file multiport_manager.c
 * @brief Multi-Port Fast-Charging Input & Output Coordinator (1..8 ports):
 *        - Pre-step & Post-step shared DC-DC buck rail 5V lock (prevents 20V
 *          hot-switch during AttachWait.SRC tCCDebounce BEFORE VBUS closes!)
 *        - Zero-reset Make-Before-Break two-phase output re-budgeting with
 *          safe 15W pre-clamping on newly attached Source ports during Phase A
 *        - PROPORTIONAL / PRIORITY / FIXED_TABLE / EQUAL output power sharing
 *        - Automatic SVDM XID cross-port C-to-C self-loopback guard
 *        - Priority-sorted Multi-Input failover & dual-input combining
 *        - Charge-Through simultaneous Sink + Source power accounting.
 */
#include "fastchg/multiport.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_MULTIPORT

void fastchg_mp_init(fastchg_multiport_t *mp,
                     uint32_t base_supply_mw,
                     fastchg_mp_policy_t out_policy,
                     fastchg_mp_input_mode_t in_mode)
{
    if (mp == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*mp); ++i) {
        ((uint8_t *)mp)[i] = 0u;
    }
    mp->base_supply_mw         = base_supply_mw;
    mp->out_policy             = out_policy;
    mp->in_mode                = in_mode;
    mp->max_combined_in_mw     = 240000u;
    mp->charge_through_loss_mw = 5000u;
    mp->charge_through_en      = false;
    mp->sys_temp_deci_c        = 250;
    mp->sys_t_warn_deci_c      = 650;
    mp->sys_t_crit_deci_c      = 850;
    mp->primary_input_idx      = -1;
    mp->loopback_token         = 0x53544D33UL;

    /* Default 140W GaN Fixed Table: 1P=140W, 2P=100+40W, 3P=65+45+30W, 4P=65+30+25+20W */
    mp->fixed_tbl.watts_by_active_cnt[0][0] = 140u;
    mp->fixed_tbl.watts_by_active_cnt[1][0] = 100u;
    mp->fixed_tbl.watts_by_active_cnt[1][1] = 40u;
    mp->fixed_tbl.watts_by_active_cnt[2][0] = 65u;
    mp->fixed_tbl.watts_by_active_cnt[2][1] = 45u;
    mp->fixed_tbl.watts_by_active_cnt[2][2] = 30u;
    mp->fixed_tbl.watts_by_active_cnt[3][0] = 65u;
    mp->fixed_tbl.watts_by_active_cnt[3][1] = 30u;
    mp->fixed_tbl.watts_by_active_cnt[3][2] = 25u;
    mp->fixed_tbl.watts_by_active_cnt[3][3] = 20u;
}

fastchg_status_t fastchg_mp_register_port(fastchg_multiport_t *mp,
                                          fastchg_port_t *port,
                                          uint8_t rail_group_id,
                                          bool independent_buck,
                                          uint8_t priority_rank,
                                          uint32_t port_max_mw,
                                          uint32_t min_guaranteed_mw)
{
    uint8_t idx;
    if (mp == NULL || port == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    if (mp->port_count >= FASTCHG_MAX_PORTS) {
        return FASTCHG_ERR_NOMEM;
    }
    idx = mp->port_count++;
    mp->slots[idx].port               = port;
    mp->slots[idx].rail_group_id      = rail_group_id;
    mp->slots[idx].independent_buck   = independent_buck;
    mp->slots[idx].priority_rank      = priority_rank;
    mp->slots[idx].port_max_mw        = (port_max_mw == 0u) ? 100000u : port_max_mw;
    mp->slots[idx].min_guaranteed_mw  = (min_guaranteed_mw == 0u) ? 7500u : min_guaranteed_mw;
    mp->slots[idx].allocated_out_mw   = 0u;
    mp->slots[idx].pending_target_mw  = mp->slots[idx].port_max_mw;
    mp->slots[idx].allocated_in_mw    = 0u;
    mp->slots[idx].waiting_shrink_ack = false;

    /* Assign deterministic unique local XID for C-to-C self-loopback detection */
    port->local_xid = mp->loopback_token ^ ((uint32_t)(idx + 1u) * 0x01010101UL);
#if FASTCHG_ENABLE_PD
    port->pd_ext.local_id.xid = port->local_xid;
#endif
    return FASTCHG_OK;
}

void fastchg_mp_set_fixed_table(fastchg_multiport_t *mp,
                                const fastchg_mp_fixed_table_t *tbl)
{
    if (mp != NULL && tbl != NULL) {
        mp->fixed_tbl = *tbl;
    }
}

void fastchg_mp_set_thermal(fastchg_multiport_t *mp,
                            int16_t sys_temp_deci_c,
                            int16_t t_warn_deci_c,
                            int16_t t_crit_deci_c)
{
    if (mp != NULL) {
        mp->sys_temp_deci_c   = sys_temp_deci_c;
        mp->sys_t_warn_deci_c = t_warn_deci_c;
        mp->sys_t_crit_deci_c = t_crit_deci_c;
    }
}

void fastchg_mp_enable_charge_through(fastchg_multiport_t *mp,
                                      bool enable,
                                      uint32_t loss_reserve_mw,
                                      uint32_t max_combined_in_mw)
{
    if (mp != NULL) {
        mp->charge_through_en      = enable;
        mp->charge_through_loss_mw = loss_reserve_mw;
        mp->max_combined_in_mw     = max_combined_in_mw;
    }
}

fastchg_status_t fastchg_mp_flag_loopback(fastchg_multiport_t *mp,
                                          uint8_t port_a,
                                          uint8_t port_b,
                                          bool latched)
{
    if (mp == NULL || port_a >= mp->port_count || port_b >= mp->port_count || port_a == port_b) {
        return FASTCHG_ERR_PARAM;
    }
    if (latched) {
        fastchg_interlock_set(&mp->slots[port_a].port->interlock, FASTCHG_LOCK_LOOPBACK);
        fastchg_interlock_set(&mp->slots[port_b].port->interlock, FASTCHG_LOCK_LOOPBACK);
        if (mp->slots[port_a].port->hal.src_enable_vbus != NULL) {
            mp->slots[port_a].port->hal.src_enable_vbus(mp->slots[port_a].port->hal.user_ctx, false);
        }
        if (mp->slots[port_b].port->hal.src_enable_vbus != NULL) {
            mp->slots[port_b].port->hal.src_enable_vbus(mp->slots[port_b].port->hal.user_ctx, false);
        }
        if (mp->slots[port_a].port->hal.snk_enable_path != NULL) {
            mp->slots[port_a].port->hal.snk_enable_path(mp->slots[port_a].port->hal.user_ctx, false);
        }
        if (mp->slots[port_b].port->hal.snk_enable_path != NULL) {
            mp->slots[port_b].port->hal.snk_enable_path(mp->slots[port_b].port->hal.user_ctx, false);
        }
    } else {
        fastchg_interlock_clear(&mp->slots[port_a].port->interlock, FASTCHG_LOCK_LOOPBACK);
        fastchg_interlock_clear(&mp->slots[port_b].port->interlock, FASTCHG_LOCK_LOOPBACK);
    }
    return FASTCHG_OK;
}

/* Automatic SVDM Discover Identity XID cross-correlation for C-to-C self-loopback */
static void mp_detect_xid_loopback(fastchg_multiport_t *mp)
{
#if FASTCHG_ENABLE_PD
    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        fastchg_port_t *pi = mp->slots[i].port;
        if (pi == NULL) {
            continue;
        }
        /* LOCK_LOOPBACK is latched and intentionally not auto-cleared on detach. */

        if (pi->attached && pi->pd_ext.peer_id_valid && pi->pd_ext.peer_xid != 0u) {
            for (uint8_t j = 0u; j < mp->port_count; ++j) {
                if (j != i && mp->slots[j].port != NULL &&
                    mp->slots[j].port->local_xid == pi->pd_ext.peer_xid) {
                    (void)fastchg_mp_flag_loopback(mp, i, j, true);
                }
            }
        }
    }
#else
    FASTCHG_UNUSED(mp);
#endif
}

static bool slot_is_active_src(const fastchg_mp_slot_t *s)
{
    if (s->port == NULL || !s->port->attached) {
        return false;
    }
    if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_LOOPBACK)) {
        return false;
    }
#if FASTCHG_ENABLE_PD
    return s->port->pe.pwr_role == FASTCHG_ROLE_SRC;
#else
    return s->port->contract.role == FASTCHG_ROLE_SRC;
#endif
}

static bool slot_is_active_snk(const fastchg_mp_slot_t *s)
{
    if (s->port == NULL || !s->port->attached) {
        return false;
    }
    if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_LOOPBACK)) {
        return false;
    }
#if FASTCHG_ENABLE_PD
    return s->port->pe.pwr_role == FASTCHG_ROLE_SNK;
#else
    return s->port->contract.role == FASTCHG_ROLE_SNK;
#endif
}

/* Includes AttachWait.SRC/Try.* so shared buck rail drops to 5V BEFORE VBUS switch closes! */
static bool slot_occupies_shared_rail(const fastchg_mp_slot_t *s)
{
    if (s->port == NULL) {
        return false;
    }
    if (s->port->attached) {
        return true;
    }
#if FASTCHG_ENABLE_PD
    switch (s->port->typec.state) {
    case TYPEC_ATTACH_WAIT_SRC:
    case TYPEC_ATTACH_WAIT_SNK:
    case TYPEC_TRY_SRC:
    case TYPEC_TRY_WAIT_SNK:
    case TYPEC_TRY_SNK:
    case TYPEC_TRY_WAIT_SRC:
        return true;
    default:
        break;
    }
#endif
    return false;
}

/* Evaluate shared DC-DC rail groups: >=2 occupied ports on a non-independent rail lock @ 5V */
static void mp_update_shared_rail_locks(fastchg_multiport_t *mp, uint32_t now_ms)
{
    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        fastchg_mp_slot_t *si = &mp->slots[i];
        bool lock_5v = false;
        bool was_locked;

        if (si->port == NULL) {
            continue;
        }
        if (!si->independent_buck && slot_occupies_shared_rail(si)) {
            uint8_t peers_on_rail = 0u;
            for (uint8_t j = 0u; j < mp->port_count; ++j) {
                if (mp->slots[j].port != NULL &&
                    mp->slots[j].rail_group_id == si->rail_group_id &&
                    slot_occupies_shared_rail(&mp->slots[j])) {
                    peers_on_rail++;
                }
            }
            if (peers_on_rail >= 2u) {
                lock_5v = true;
            }
        }

        was_locked = fastchg_interlock_has(&si->port->interlock, FASTCHG_LOCK_SHARED_5V);
        if (lock_5v != was_locked) {
            if (lock_5v) {
                fastchg_interlock_set(&si->port->interlock, FASTCHG_LOCK_SHARED_5V);
                si->allocated_out_mw = 15000u;
                (void)fastchg_port_set_source_budget(si->port, 15000u, true, now_ms);
            } else {
                fastchg_interlock_clear(&si->port->interlock, FASTCHG_LOCK_SHARED_5V);
                si->allocated_out_mw = 0u;
                si->port->arbiter.mp_budget_mw = si->port->arbiter.base_mp_budget_mw;
            }
        }
    }
}

/* Multi-Input Priority / Failover & Priority-Sorted Dual-Input Combining */
static void mp_evaluate_inputs(fastchg_multiport_t *mp)
{
    int8_t best_idx = -1;
    uint8_t best_prio = 0xFFu;
    uint32_t best_mw = 0u;
    uint32_t sum_in_mw = 0u;
    uint8_t snk_idx[FASTCHG_MAX_PORTS];
    uint8_t snk_cnt = 0u;

    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        fastchg_mp_slot_t *s = &mp->slots[i];
        uint32_t avail_mw;
        if (!slot_is_active_snk(s)) {
            s->allocated_in_mw = 0u;
            continue;
        }
        snk_idx[snk_cnt++] = i;
        avail_mw = s->port->contract.max_power_mw;
        if (avail_mw == 0u) {
            avail_mw = 7500u;
        }
        if (avail_mw > best_mw || (avail_mw == best_mw && s->priority_rank < best_prio)) {
            best_mw   = avail_mw;
            best_prio = s->priority_rank;
            best_idx  = (int8_t)i;
        }
    }

    mp->primary_input_idx = best_idx;

    if (mp->in_mode == MP_INPUT_SINGLE_PRIO) {
        for (uint8_t i = 0u; i < mp->port_count; ++i) {
            fastchg_mp_slot_t *s = &mp->slots[i];
            if ((int8_t)i == best_idx) {
                s->allocated_in_mw = (best_mw > mp->max_combined_in_mw)
                                   ? mp->max_combined_in_mw : best_mw;
                sum_in_mw = s->allocated_in_mw;
                if (s->port->hal.snk_enable_path != NULL) {
                    s->port->hal.snk_enable_path(s->port->hal.user_ctx, true);
                }
            } else if (slot_is_active_snk(s)) {
                s->allocated_in_mw = 0u;
                if (s->port->hal.snk_enable_path != NULL) {
                    s->port->hal.snk_enable_path(s->port->hal.user_ctx, false);
                }
            }
        }
    } else {
        uint32_t rem_cap = mp->max_combined_in_mw;
        /* Sort active Sink inputs by priority_rank ascending before deducting rem_cap */
        for (uint8_t a = 0u; a + 1u < snk_cnt; ++a) {
            for (uint8_t b = (uint8_t)(a + 1u); b < snk_cnt; ++b) {
                if (mp->slots[snk_idx[b]].priority_rank < mp->slots[snk_idx[a]].priority_rank) {
                    uint8_t tmp = snk_idx[a];
                    snk_idx[a]  = snk_idx[b];
                    snk_idx[b]  = tmp;
                }
            }
        }
        for (uint8_t k = 0u; k < snk_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[snk_idx[k]];
            uint32_t avail = s->port->contract.max_power_mw;
            uint32_t grant = (avail < rem_cap) ? avail : rem_cap;
            s->allocated_in_mw = grant;
            rem_cap   -= grant;
            sum_in_mw += grant;
            if (s->port->hal.snk_enable_path != NULL) {
                s->port->hal.snk_enable_path(s->port->hal.user_ctx, grant > 0u);
            }
        }
    }

    mp->total_active_in_mw = sum_in_mw;
}

/* Compute target output allocations across all active Source ports */
static void mp_compute_output_targets(fastchg_multiport_t *mp)
{
    uint8_t active_idx[FASTCHG_MAX_PORTS];
    uint8_t active_cnt = 0u;
    uint32_t raw_budget = mp->base_supply_mw;
    uint16_t therm_pm;

    if (mp->charge_through_en && mp->total_active_in_mw > 0u) {
        if (mp->total_active_in_mw > mp->charge_through_loss_mw) {
            uint32_t passthru = mp->total_active_in_mw - mp->charge_through_loss_mw;
            if (passthru > raw_budget || mp->base_supply_mw == 0u) {
                raw_budget = passthru;
            }
        } else if (mp->base_supply_mw == 0u) {
            raw_budget = 0u;
        }
    }

    therm_pm = fastchg_math_thermal_scale_permil(
        (mp->port_count > 0u && mp->slots[0].port != NULL) ? &mp->slots[0].port->hal : NULL,
        mp->sys_temp_deci_c, mp->sys_t_warn_deci_c, mp->sys_t_crit_deci_c);

    mp->effective_out_budget_mw = (uint32_t)(((uint64_t)raw_budget * (uint64_t)therm_pm) / 1000ULL);

    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        if (slot_is_active_src(&mp->slots[i])) {
            active_idx[active_cnt++] = i;
        } else {
            mp->slots[i].pending_target_mw  = mp->slots[i].port_max_mw;
            mp->slots[i].allocated_out_mw   = 0u;
            mp->slots[i].waiting_shrink_ack = false;
        }
    }

    if (active_cnt == 0u) {
        mp->total_allocated_out_mw = 0u;
        mp->rebalance_in_progress  = false;
        return;
    }

    /* Sort active_idx by priority_rank ascending */
    for (uint8_t a = 0u; a + 1u < active_cnt; ++a) {
        for (uint8_t b = (uint8_t)(a + 1u); b < active_cnt; ++b) {
            if (mp->slots[active_idx[b]].priority_rank < mp->slots[active_idx[a]].priority_rank) {
                uint8_t tmp   = active_idx[a];
                active_idx[a] = active_idx[b];
                active_idx[b] = tmp;
            }
        }
    }

    if (mp->out_policy == MP_POLICY_EQUAL) {
        uint32_t share = mp->effective_out_budget_mw / active_cnt;
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t g = (share > s->port_max_mw) ? s->port_max_mw : share;
            if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V) && g > 15000u) {
                g = 15000u;
            }
            s->pending_target_mw = g;
        }
    } else if (mp->out_policy == MP_POLICY_PRIORITY) {
        uint32_t rem = mp->effective_out_budget_mw;
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t floor_mw = (s->min_guaranteed_mw < rem) ? s->min_guaranteed_mw : rem;
            s->pending_target_mw = floor_mw;
            rem -= floor_mw;
        }
        for (uint8_t k = 0u; k < active_cnt && rem > 0u; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t cap = s->port_max_mw;
            if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V) && cap > 15000u) {
                cap = 15000u;
            }
            if (cap > s->pending_target_mw) {
                uint32_t extra = cap - s->pending_target_mw;
                if (extra > rem) {
                    extra = rem;
                }
                s->pending_target_mw += extra;
                rem -= extra;
            }
        }
    } else if (mp->out_policy == MP_POLICY_FIXED_TABLE && active_cnt <= 4u) {
        uint32_t tbl_sum_w = 0u;
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            tbl_sum_w += mp->fixed_tbl.watts_by_active_cnt[active_cnt - 1u][k];
        }
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t entry_mw = (uint32_t)mp->fixed_tbl.watts_by_active_cnt[active_cnt - 1u][k] * 1000u;
            if (tbl_sum_w * 1000u > mp->effective_out_budget_mw && tbl_sum_w > 0u) {
                entry_mw = (uint32_t)(((uint64_t)entry_mw * (uint64_t)mp->effective_out_budget_mw) /
                                      ((uint64_t)tbl_sum_w * 1000ULL));
            }
            if (entry_mw > s->port_max_mw) {
                entry_mw = s->port_max_mw;
            }
            if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V) && entry_mw > 15000u) {
                entry_mw = 15000u;
            }
            s->pending_target_mw = entry_mw;
        }
    } else {
        uint64_t weight_sum = 0ULL;
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t w = (s->port->contract.max_power_mw > s->min_guaranteed_mw)
                       ? s->port->contract.max_power_mw : s->port_max_mw;
            weight_sum += w;
        }
        for (uint8_t k = 0u; k < active_cnt; ++k) {
            fastchg_mp_slot_t *s = &mp->slots[active_idx[k]];
            uint32_t w = (s->port->contract.max_power_mw > s->min_guaranteed_mw)
                       ? s->port->contract.max_power_mw : s->port_max_mw;
            uint32_t g = (weight_sum > 0ULL)
                       ? (uint32_t)(((uint64_t)mp->effective_out_budget_mw * (uint64_t)w) / weight_sum)
                       : (mp->effective_out_budget_mw / active_cnt);
            if (g > s->port_max_mw) {
                g = s->port_max_mw;
            }
            if (fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V) && g > 15000u) {
                g = 15000u;
            }
            s->pending_target_mw = g;
        }
    }
}

/* Make-Before-Break Two-Phase Execution */
static uint32_t mp_apply_make_before_break(fastchg_multiport_t *mp, uint32_t now_ms)
{
    bool any_shrinking = false;
    uint32_t next_w = FASTCHG_WAIT_FOREVER_MS;
    uint32_t total_alloc = 0u;

    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        fastchg_mp_slot_t *s = &mp->slots[i];
        if (!slot_is_active_src(s)) {
            continue;
        }
        if (s->allocated_out_mw > 0u && s->pending_target_mw + 500u < s->allocated_out_mw) {
            if (!s->waiting_shrink_ack) {
                s->waiting_shrink_ack = true;
                s->shrink_deadline_ms = now_ms;
                s->allocated_out_mw   = s->pending_target_mw;
                (void)fastchg_port_set_source_budget(
                    s->port, s->pending_target_mw,
                    fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V),
                    now_ms);
            }
        }
        if (s->waiting_shrink_ack) {
            bool settled = (s->port->contract.max_power_mw <= s->pending_target_mw + 1000u) ||
                           fastchg_time_elapsed(now_ms, s->shrink_deadline_ms, 550u);
#if FASTCHG_ENABLE_PD
            if (s->port->pe.state == PE_SRC_TRANSITION_SUPPLY ||
                s->port->pe.state == PE_SRC_SEND_PS_RDY       ||
                s->port->pe.state == PE_SRC_SEND_CAPABILITIES ||
                s->port->pe.state == PE_SRC_NEGOTIATE_CAPABILITY ||
                s->port->pe.state == PE_SRC_EPR_SEND_SOURCE_CAP  ||
                s->port->pe.state == PE_SRC_EPR_WAIT_REQUEST) {
                if (!fastchg_time_elapsed(now_ms, s->shrink_deadline_ms, 550u)) {
                    settled = false;
                }
            }
#endif
            if (settled) {
                s->waiting_shrink_ack = false;
                s->allocated_out_mw   = s->pending_target_mw;
            } else {
                any_shrinking = true;
                next_w = fastchg_wakeup_min(
                    next_w, fastchg_time_remaining(now_ms, s->shrink_deadline_ms, 550u));
            }
        }
    }

    mp->rebalance_in_progress = any_shrinking;

    if (any_shrinking) {
        for (uint8_t i = 0u; i < mp->port_count; ++i) {
            fastchg_mp_slot_t *s = &mp->slots[i];
            if (slot_is_active_src(s) && s->allocated_out_mw == 0u) {
                uint32_t safe_init = (s->min_guaranteed_mw < 15000u) ? s->min_guaranteed_mw : 15000u;
                s->allocated_out_mw = safe_init;
                (void)fastchg_port_set_source_budget(s->port, safe_init, true, now_ms);
            }
        }
    } else {
        for (uint8_t i = 0u; i < mp->port_count; ++i) {
            fastchg_mp_slot_t *s = &mp->slots[i];
            if (!slot_is_active_src(s)) {
                continue;
            }
            if (s->allocated_out_mw != s->pending_target_mw) {
                s->allocated_out_mw = s->pending_target_mw;
                (void)fastchg_port_set_source_budget(
                    s->port, s->allocated_out_mw,
                    fastchg_interlock_has(&s->port->interlock, FASTCHG_LOCK_SHARED_5V),
                    now_ms);
                next_w = fastchg_wakeup_min(next_w, 10u);
            }
        }
    }

    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        if (slot_is_active_src(&mp->slots[i])) {
            total_alloc += mp->slots[i].allocated_out_mw;
        }
    }
    mp->total_allocated_out_mw = total_alloc;
    return next_w;
}

uint32_t fastchg_mp_step(fastchg_multiport_t *mp, uint32_t now_ms)
{
    uint32_t min_wakeup = FASTCHG_WAIT_FOREVER_MS;

    if (mp == NULL) {
        return min_wakeup;
    }

    /* 1. Pre-step shared buck rail check (drops rail to 5V during AttachWait.SRC tCCDebounce) */
    mp_update_shared_rail_locks(mp, now_ms);

    /* 2. Step every individual port */
    for (uint8_t i = 0u; i < mp->port_count; ++i) {
        if (mp->slots[i].port != NULL) {
            uint32_t w = fastchg_port_step(mp->slots[i].port, now_ms);
            min_wakeup = fastchg_wakeup_min(min_wakeup, w);
        }
    }

    /* 3. Post-step C-to-C loopback, shared 5V rails, multi-input & Make-Before-Break */
    mp_detect_xid_loopback(mp);
    mp_update_shared_rail_locks(mp, now_ms);
    mp_evaluate_inputs(mp);
    mp_compute_output_targets(mp);
    min_wakeup = fastchg_wakeup_min(min_wakeup, mp_apply_make_before_break(mp, now_ms));

    return min_wakeup;
}

#else
typedef int fastchg_mp_disabled_tu;
#endif /* FASTCHG_ENABLE_MULTIPORT */
