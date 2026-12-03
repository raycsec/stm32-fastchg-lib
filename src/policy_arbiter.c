/**
 * @file policy_arbiter.c
 * @brief Power Policy Arbiter: idempotent thermal/shared-rail scaling using
 *        `vendor_base_mv/ma`, self-enforcing Source 5V/3A clamping whenever
 *        `FASTCHG_LOCK_SHARED_5V` is asserted, SinkTxOK-queued renegotiation,
 *        contract synchronization gated by `vendor_override_active`, and
 *        Samsung SFC (25W) / SFC 2.0 (45W) detection.
 */
#include "fastchg/fastchg.h"
#include "internal/compiler_opt.h"

void fastchg_arbiter_init(fastchg_arbiter_t *arb, uint32_t default_budget_mw)
{
    uint32_t b = (default_budget_mw == 0u) ? 140000u : default_budget_mw;
    if (arb == NULL) {
        return;
    }
    arb->user_req_mv        = 20000u;
    arb->user_req_ma        = 5000u;
    arb->vendor_base_mv     = 0u;
    arb->vendor_base_ma     = 0u;
    arb->base_mp_budget_mw  = b;
    arb->mp_budget_mw       = b;
    arb->effective_mv       = 5000u;
    arb->effective_ma       = 500u;
    arb->thermal_permil     = 1000u;
}

#if FASTCHG_ENABLE_PD
static void arbiter_sync_pd_contract(fastchg_port_t *port)
{
    uint32_t mv = port->pe.contract_mv;
    uint32_t ma = port->pe.contract_ma;
    uint32_t mw = (uint32_t)(((uint64_t)mv * (uint64_t)ma) / 1000ULL);

    port->contract.role             = port->pe.pwr_role;
    port->contract.voltage_mv       = mv;
    port->contract.current_ma       = ma;
    port->contract.max_power_mw     = mw;
    port->contract.is_epr           = port->pe.epr_mode_active;
    port->contract.is_pps_or_direct = (port->pe.pps_active || port->pe.avs_active);

    if (port->pe.avs_active) {
        port->contract.proto = port->pe.epr_mode_active ? FASTCHG_PROTO_PD_AVS : FASTCHG_PROTO_PD_SPR;
    } else if (port->pe.epr_mode_active && mv > 20000u) {
        port->contract.proto = FASTCHG_PROTO_PD_EPR;
    } else if (port->pe.pps_active) {
        if (mw >= 40000u && ma >= 4000u) {
            port->contract.proto = FASTCHG_PROTO_SFC_20;
        } else if (mw >= 22000u && mv >= 8500u && mv <= 11500u) {
            port->contract.proto = FASTCHG_PROTO_SFC;
        } else {
            port->contract.proto = FASTCHG_PROTO_PD_PPS;
        }
    } else {
        port->contract.proto = FASTCHG_PROTO_PD_SPR;
    }
}
#endif

void fastchg_arbiter_apply(fastchg_port_t *port, int16_t temp_deci_c, uint32_t now_ms)
{
    fastchg_arbiter_t *arb;
    uint32_t scaled_budget_mw;
    uint32_t max_mv, max_ma;
    bool shared_5v;

    if (port == NULL) {
        return;
    }
    arb = &port->arbiter;
    shared_5v = fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_SHARED_5V);
    arb->thermal_permil = fastchg_math_thermal_scale_permil(
        &port->hal, temp_deci_c,
        port->interlock.otp_warn_deci_c,
        port->interlock.otp_crit_deci_c);

    scaled_budget_mw = (uint32_t)(((uint64_t)arb->mp_budget_mw * (uint64_t)arb->thermal_permil) / 1000ULL);
    if (scaled_budget_mw < 2500u && arb->thermal_permil > 0u) {
        scaled_budget_mw = 2500u;
    }

    max_mv = arb->user_req_mv;
    max_ma = arb->user_req_ma;

    if (shared_5v && max_mv > 5000u) {
        max_mv = 5000u;
    }
    if (max_mv > 0u) {
        uint32_t budget_ma = (uint32_t)(((uint64_t)scaled_budget_mw * 1000ULL) / (uint64_t)max_mv);
        if (budget_ma < max_ma) {
            max_ma = budget_ma;
        }
    }

    arb->effective_mv = max_mv;
    arb->effective_ma = max_ma;

    /* Self-enforcing Source 5V/3A clamp whenever FASTCHG_LOCK_SHARED_5V is asserted */
    if (shared_5v && port->contract.role == FASTCHG_ROLE_SRC) {
        bool has_pd = false;
        bool need_src_clamp = fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_DIRECT_CHARGE);
#if FASTCHG_ENABLE_PD
        has_pd = port->pe.explicit_contract;
        if (port->pe.pwr_role == FASTCHG_ROLE_SRC &&
            (port->pe.local_src_pdo_cnt > 1u ||
             (port->pe.local_src_pdo_cnt == 1u &&
              PD_PDO_FIXED_MA(port->pe.local_src_pdos[0]) > 3000u))) {
            need_src_clamp = true;
        }
#endif
#if FASTCHG_ENABLE_DPDM
        if (port->dpdm.src_max_mv > 5000u || port->dpdm.src_max_ma > 3000u) {
            need_src_clamp = true;
        }
#endif
        if (!has_pd && (port->contract.voltage_mv > 5000u || port->contract.current_ma > 3000u)) {
            need_src_clamp = true;
        }
        if (need_src_clamp) {
            uint32_t clamp_mw = (arb->mp_budget_mw > 0u && arb->mp_budget_mw < 15000u)
                                ? arb->mp_budget_mw : 15000u;
            (void)fastchg_port_set_source_budget(port, clamp_mw, true, now_ms);
        }
    }

#if FASTCHG_ENABLE_PD
    if (port->pe.pwr_role == FASTCHG_ROLE_SNK) {
        uint32_t prev_mv = port->pe.snk_target_mv;
        uint32_t prev_ma = port->pe.snk_target_ma;
        uint32_t tgt_mv  = max_mv;
        uint32_t tgt_ma  = max_ma;
        bool update_pe   = false;

        if (port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
            update_pe = true;
        } else if (arb->vendor_base_mv > 0u && arb->vendor_base_ma > 0u) {
            uint32_t base_rdo_ma = (arb->vendor_base_ma > 6350u) ? 6350u : arb->vendor_base_ma;
            tgt_mv = shared_5v ? 5000u : arb->vendor_base_mv;
            tgt_ma = (uint32_t)(((uint64_t)base_rdo_ma * (uint64_t)arb->thermal_permil) / 1000ULL);
            if (tgt_ma < 1000u && arb->thermal_permil > 0u) {
                tgt_ma = 1000u;
            }
            if (arb->thermal_permil < 1000u || shared_5v ||
                prev_mv != tgt_mv || prev_ma != tgt_ma) {
                update_pe = !fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_DIRECT_CHARGE) ||
                            arb->thermal_permil < 1000u || shared_5v;
            }
        }

        if (update_pe) {
            port->pe.snk_tx_ok_cached = port->typec.sink_tx_ok;
            pd_pe_set_sink_target(&port->pe, tgt_mv, tgt_ma,
                                  port->pe.snk_prefer_pps_avs, port->pe.snk_allow_epr);
            if (port->pe.explicit_contract &&
                !fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_DIRECT_CHARGE) &&
                ((prev_ma > tgt_ma && (prev_ma - tgt_ma) >= 250u) ||
                 (tgt_ma > prev_ma && (tgt_ma - prev_ma) >= 500u) ||
                 prev_mv != tgt_mv)) {
                (void)pd_pe_trigger_renegotiate(&port->pe, &port->prl, &port->hal,
                                                &port->interlock, &port->cable, now_ms);
            }
        }
    }

    /* Synchronize contract telemetry whenever no active vendor override is driving it */
    if (port->pe.explicit_contract && !port->vendor_override_active) {
        arbiter_sync_pd_contract(port);
    }
#else
    FASTCHG_UNUSED(now_ms);
#endif
}
