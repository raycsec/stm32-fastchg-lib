/**
 * @file fastchg.c
 * @brief Single-Port Unified Fast-Charging Orchestrator (`fastchg_port_t`):
 *        - Full Type-C <-> PE role/reset/ErrorRecovery/3.3V-PPS synchronization
 *          (lowers `vSinkDisconnectPD` on staged 3.3V PPS BEFORE `PS_RDY`)
 *        - Dynamic provisioned-key `local_svids` advertisement & Source UVDM gating
 *        - Deferred SVDM ACK flushing (`pd_ext_step`)
 *        - Slew-aware dynamic OVP/OCP protection polling (`300ms` RC-bleed hold
 *          window + staged `req_mv/ma` — zero false OVP on `48V->28V->20V->5V`!)
 *        - EDG/IAR/ARMCC-clean explicit struct clearing (zero `Pe188` warnings).
 */
#include "fastchg/fastchg.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_PD

static void port_zero_cable(fastchg_cable_info_t *c)
{
    c->present         = false;
    c->active_cable    = false;
    c->epr_capable     = false;
    c->vooc_special_id = false;
    c->max_vbus_mv     = 0u;
    c->max_ibus_ma     = 0u;
    c->resistance_mohm = 0u;
    c->vendor_id       = 0u;
}

static void port_zero_contract(fastchg_contract_t *ct)
{
    ct->proto            = FASTCHG_PROTO_NONE;
    ct->role             = FASTCHG_ROLE_SNK;
    ct->voltage_mv       = 0u;
    ct->current_ma       = 0u;
    ct->max_power_mw     = 0u;
    ct->is_pps_or_direct = false;
    ct->is_epr           = false;
    ct->auth_verified    = false;
}

static void port_refresh_local_svids(fastchg_port_t *port)
{
    uint8_t cnt = 0u;
    port->pd_ext.local_svid_count = 0u;
    if (port->keys == NULL) {
        return;
    }
#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (port->pe.pwr_role == FASTCHG_ROLE_SRC) {
#if FASTCHG_ENABLE_XIAOMI && FASTCHG_ENABLE_CRYPTO
        if (fastchg_key_store_has(port->keys, FASTCHG_KEY_XIAOMI)) {
            port->pd_ext.local_svids[cnt++] = PD_SVID_XIAOMI;
        }
#endif
#if FASTCHG_ENABLE_VOOC && FASTCHG_ENABLE_CRYPTO
        if (fastchg_key_store_has(port->keys, FASTCHG_KEY_VOOC)) {
            port->pd_ext.local_svids[cnt++] = PD_SVID_OPPO_VOOC;
        }
#endif
#if FASTCHG_ENABLE_VIVO && FASTCHG_ENABLE_CRYPTO
        if (fastchg_key_store_has(port->keys, FASTCHG_KEY_VIVO)) {
            port->pd_ext.local_svids[cnt++] = PD_SVID_VIVO;
        }
#endif
#if FASTCHG_ENABLE_SCP
        if (fastchg_key_store_has(port->keys, FASTCHG_KEY_SCP)) {
            port->pd_ext.local_svids[cnt++] = PD_SVID_HUAWEI;
        }
#endif
#if FASTCHG_ENABLE_MOTO && FASTCHG_ENABLE_CRYPTO
        if (fastchg_key_store_has(port->keys, FASTCHG_KEY_MOTO)) {
            port->pd_ext.local_svids[cnt++] = PD_SVID_MOTOROLA;
        }
#endif
    }
#endif
    port->pd_ext.local_svid_count = cnt;
}

static bool port_uvdm_dispatch_hook(void *hook_ctx, fastchg_ordered_set_t sop,
                                    const uint32_t *vdos, uint8_t count,
                                    uint32_t now_ms)
{
    fastchg_port_t *port = (fastchg_port_t *)hook_ctx;
    uint16_t svid;
    bool s_ok;

    if (port == NULL || sop != FASTCHG_ORD_SOP || vdos == NULL || count == 0u) {
        return false;
    }
    svid = (uint16_t)(vdos[0] >> 16);
    s_ok = (port->typec.sink_tx_ok || port->prl.spec_rev < PD_SPEC_REV_3_0);
    FASTCHG_UNUSED(svid);
    FASTCHG_UNUSED(s_ok);
    FASTCHG_UNUSED(now_ms);

    /* On Source role, lazily acquire matching vendor arena ONLY if key is provisioned */
#if FASTCHG_ENABLE_VENDOR_SOURCE
    if (port->pe.pwr_role == FASTCHG_ROLE_SRC && port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
        uint8_t pdp = port->pe.src_pdp_watts;
        FASTCHG_UNUSED(pdp);
        switch (svid) {
#if FASTCHG_ENABLE_XIAOMI && FASTCHG_ENABLE_CRYPTO
            case PD_SVID_XIAOMI:
                if (fastchg_key_store_has(port->keys, FASTCHG_KEY_XIAOMI)) {
                    vendor_xiaomi_start(&port->arena, &port->interlock, FASTCHG_ROLE_SRC, pdp, now_ms);
                }
                break;
#endif
#if FASTCHG_ENABLE_VOOC && FASTCHG_ENABLE_CRYPTO
            case PD_SVID_OPPO_VOOC:
                if (fastchg_key_store_has(port->keys, FASTCHG_KEY_VOOC)) {
                    vendor_vooc_start(&port->arena, &port->interlock, FASTCHG_ROLE_SRC, true, pdp, now_ms);
                }
                break;
#endif
#if FASTCHG_ENABLE_VIVO && FASTCHG_ENABLE_CRYPTO
            case PD_SVID_VIVO:
                if (fastchg_key_store_has(port->keys, FASTCHG_KEY_VIVO)) {
                    vendor_vivo_start(&port->arena, &port->interlock, FASTCHG_ROLE_SRC, true, (uint16_t)pdp * 10u, now_ms);
                }
                break;
#endif
#if FASTCHG_ENABLE_SCP
            case PD_SVID_HUAWEI:
                if (fastchg_key_store_has(port->keys, FASTCHG_KEY_SCP)) {
                    vendor_scp_start(&port->arena, &port->interlock, FASTCHG_ROLE_SRC, true, pdp, now_ms);
                }
                break;
#endif
#if FASTCHG_ENABLE_MOTO && FASTCHG_ENABLE_CRYPTO
            case PD_SVID_MOTOROLA:
                if (fastchg_key_store_has(port->keys, FASTCHG_KEY_MOTO)) {
                    vendor_moto_start(&port->arena, &port->interlock, FASTCHG_ROLE_SRC, pdp, now_ms);
                }
                break;
#endif
            default:
                break;
        }
    }
#endif

    switch (port->interlock.arena_owner) {
#if FASTCHG_ENABLE_XIAOMI
        case FASTCHG_ARENA_XIAOMI:
            return vendor_xiaomi_on_uvdm(&port->arena, &port->pe, &port->prl, &port->hal,
                                         &port->interlock, port->keys, &port->cable, s_ok,
                                         vdos, count, now_ms);
#endif
#if FASTCHG_ENABLE_VOOC
        case FASTCHG_ARENA_VOOC:
            return vendor_vooc_on_uvdm(&port->arena, &port->pe, &port->prl, &port->hal,
                                       &port->interlock, port->keys, &port->cable, s_ok,
                                       vdos, count, now_ms);
#endif
#if FASTCHG_ENABLE_VIVO
        case FASTCHG_ARENA_VIVO:
            return vendor_vivo_on_uvdm(&port->arena, &port->pe, &port->prl, &port->hal,
                                       &port->interlock, port->keys, &port->cable, s_ok,
                                       vdos, count, now_ms);
#endif
#if FASTCHG_ENABLE_SCP
        case FASTCHG_ARENA_SCP:
            return vendor_scp_on_uvdm(&port->arena, &port->pe, &port->prl, &port->hal,
                                      &port->interlock, port->keys, &port->cable, s_ok,
                                      vdos, count, now_ms);
#endif
#if FASTCHG_ENABLE_MOTO
        case FASTCHG_ARENA_MOTO:
            return vendor_moto_on_uvdm(&port->arena, &port->pe, &port->prl, &port->hal,
                                       &port->interlock, port->keys, &port->cable, s_ok,
                                       vdos, count, now_ms);
#endif
        default:
            return false;
    }
}
#endif

fastchg_status_t fastchg_port_init(fastchg_port_t *port,
                                   uint8_t port_id,
                                   const fastchg_hal_t *hal,
                                   const fastchg_key_store_t *keys,
                                   fastchg_role_t role,
                                   uint16_t vid, uint16_t pid,
                                   uint8_t pdp_watts)
{
    if (port == NULL || hal == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    for (size_t i = 0u; i < sizeof(*port); ++i) {
        ((uint8_t *)port)[i] = 0u;
    }

    port->port_id       = port_id;
    port->hal           = *hal;
    port->keys          = keys;
    port->initialized   = true;
    port->local_xid     = 0x53544D00UL | port_id;
    port->contract.role = (role == FASTCHG_ROLE_SRC) ? FASTCHG_ROLE_SRC : FASTCHG_ROLE_SNK;

    fastchg_interlock_init(&port->interlock);
    fastchg_scanner_init(&port->scanner, ~0ULL);
    fastchg_arbiter_init(&port->arbiter, (uint32_t)pdp_watts * 1000u);

#if FASTCHG_ENABLE_PD
    pd_typec_init(&port->typec, role, TYPEC_TRY_NONE, FASTCHG_RP_3P0A);
    pd_prl_init(&port->prl,
                (role == FASTCHG_ROLE_SRC) ? FASTCHG_ROLE_SRC : FASTCHG_ROLE_SNK,
                (role == FASTCHG_ROLE_SRC) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP);
    pd_ext_init(&port->pd_ext, vid, pid, pdp_watts);
    port->pd_ext.local_id.xid = port->local_xid;
    pd_pe_init(&port->pe,
               (role == FASTCHG_ROLE_SRC) ? FASTCHG_ROLE_SRC : FASTCHG_ROLE_SNK,
               (role == FASTCHG_ROLE_SRC) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP);
    port->pe.vdm_hook     = port_uvdm_dispatch_hook;
    port->pe.vdm_hook_ctx = port;
    port_refresh_local_svids(port);
#else
    FASTCHG_UNUSED(vid);
    FASTCHG_UNUSED(pid);
#endif

#if FASTCHG_ENABLE_DPDM
    dpdm_engine_init(&port->dpdm, (role == FASTCHG_ROLE_SRC) ? FASTCHG_ROLE_SRC : FASTCHG_ROLE_SNK);
#endif

    return FASTCHG_OK;
}

void fastchg_port_notify_isr(fastchg_port_t *port, uint32_t isr_evt_mask)
{
    if (port != NULL) {
        port->isr_events |= isr_evt_mask;
    }
}

fastchg_status_t fastchg_port_on_pd_rx_isr(fastchg_port_t *port,
                                           fastchg_ordered_set_t sop,
                                           const uint8_t *raw,
                                           uint16_t raw_len,
                                           bool has_crc,
                                           uint32_t now_ms)
{
#if FASTCHG_ENABLE_PD
    pd_rx_msg_t msg;
    int16_t temp_c10 = 250;

    if (port == NULL || !port->initialized) {
        return FASTCHG_ERR_PARAM;
    }
    port_refresh_local_svids(port);
    if (pd_prl_on_rx_frame(&port->prl, &port->hal, sop, raw, raw_len, has_crc, now_ms, &msg)) {
        if (port->hal.get_temp_deci_c != NULL) {
            temp_c10 = port->hal.get_temp_deci_c(port->hal.user_ctx);
        }
        pd_pe_handle_rx(&port->pe, &port->prl, &port->pd_ext, &port->hal,
                        &port->interlock, &port->arena, &port->cable, &msg,
                        temp_c10, now_ms);
    }
    return FASTCHG_OK;
#else
    FASTCHG_UNUSED(port);
    FASTCHG_UNUSED(sop);
    FASTCHG_UNUSED(raw);
    FASTCHG_UNUSED(raw_len);
    FASTCHG_UNUSED(has_crc);
    FASTCHG_UNUSED(now_ms);
    return FASTCHG_ERR_UNSUPPORTED;
#endif
}

uint32_t fastchg_port_step(fastchg_port_t *port, uint32_t now_ms)
{
    uint32_t next_w = FASTCHG_WAIT_FOREVER_MS;
    int16_t  temp_c10 = 250;
    uint32_t vbus_mv = 0u;
    int32_t  ibus_ma = 0;
    uint32_t latched_evts;

    if (port == NULL || !port->initialized) {
        return next_w;
    }

    latched_evts = port->isr_events;
    port->isr_events = 0u;
    FASTCHG_UNUSED(latched_evts);

    if (port->hal.get_temp_deci_c != NULL) {
        temp_c10 = port->hal.get_temp_deci_c(port->hal.user_ctx);
    }
    if (port->hal.vbus_get_mv != NULL) {
        vbus_mv = port->hal.vbus_get_mv(port->hal.user_ctx);
    }
    if (port->hal.ibus_get_ma != NULL) {
        ibus_ma = port->hal.ibus_get_ma(port->hal.user_ctx);
    }

#if FASTCHG_ENABLE_PD
    port_refresh_local_svids(port);

    if ((latched_evts & FASTCHG_ISR_EVT_PD_HRST_RX) != 0u) {
        port->vendor_override_active = false;
        if (port->contract.voltage_mv > port->slew_hold_mv) {
            port->slew_hold_mv  = port->contract.voltage_mv;
            port->slew_start_ms = now_ms;
        }
        pd_pe_on_hard_reset_rx(&port->pe, &port->prl, &port->hal,
                               &port->interlock, &port->arena, now_ms);
    }

    port->typec.pd_explicit_contract = port->pe.explicit_contract;
    port->typec.in_hard_reset_or_prs = fastchg_interlock_has(
        &port->interlock, FASTCHG_LOCK_HARD_RESET | FASTCHG_LOCK_PR_SWAP_BUSY);

    {
        uint32_t tc_w = FASTCHG_WAIT_FOREVER_MS;
        pd_typec_event_t tc_evt = pd_typec_step(&port->typec, &port->hal, now_ms, &tc_w);
        next_w = fastchg_wakeup_min(next_w, tc_w);

        if (tc_evt == TYPEC_EVT_ATTACHED_SNK || tc_evt == TYPEC_EVT_ATTACHED_SRC) {
            fastchg_role_t r = (tc_evt == TYPEC_EVT_ATTACHED_SRC) ? FASTCHG_ROLE_SRC : FASTCHG_ROLE_SNK;
            fastchg_data_role_t dr = (r == FASTCHG_ROLE_SRC) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;

            port->attached               = true;
            port->vendor_override_active = false;
            port->slew_hold_mv           = 5000u;
            port->slew_start_ms          = now_ms;
            port->arbiter.vendor_base_mv = 0u;
            port->arbiter.vendor_base_ma = 0u;
            port_zero_cable(&port->cable);
            port->pd_ext.peer_svid_count = 0u;
            port->pd_ext.peer_id_valid   = false;
            port->pd_ext.peer_xid        = 0u;
            port->pd_ext.pending_svdm_tx = false;
            port_zero_contract(&port->contract);
            port->contract.role         = r;
            port->contract.voltage_mv   = 5000u;
            port->contract.current_ma   = pd_typec_get_default_current_ma(&port->typec);
            port->contract.max_power_mw = (port->contract.voltage_mv * port->contract.current_ma) / 1000u;
            port->contract.proto        = (port->contract.current_ma >= 3000u) ? FASTCHG_PROTO_TYPEC_3P0A :
                                          (port->contract.current_ma >= 1500u) ? FASTCHG_PROTO_TYPEC_1P5A :
                                          FASTCHG_PROTO_USB_DEFAULT_5V;

            fastchg_interlock_reset_attach(&port->interlock);
            fastchg_scanner_init(&port->scanner, port->scanner.enabled_protos);
            pd_pe_on_attach(&port->pe, &port->prl, &port->hal, r, dr,
                            port->typec.active_cc_pin, port->typec.vconn_on, now_ms);
            port->pe.snk_tx_ok_cached = port->typec.sink_tx_ok;
            port_refresh_local_svids(port);
#if FASTCHG_ENABLE_DPDM
            dpdm_engine_reset(&port->dpdm, &port->hal);
            port->dpdm.role = r;
#endif
            if (port->event_cb != NULL) {
                port->event_cb(port->port_id, FASTCHG_EVT_ATTACHED, &port->contract, port->event_user_data);
            }
        } else if (tc_evt == TYPEC_EVT_DETACHED) {
            port->attached               = false;
            port->vendor_override_active = false;
            port->slew_hold_mv           = 0u;
            port->pd_ext.pending_svdm_tx = false;
            /* FASTCHG_LOCK_LOOPBACK is latched: it must survive the VBUS collapse caused
               by the loopback trip itself; clear it only via fastchg_mp_flag_loopback(false). */
            fastchg_interlock_release_arena(&port->interlock, &port->arena, FASTCHG_ARENA_FREE);
            pd_pe_on_detach(&port->pe, &port->prl);
#if FASTCHG_ENABLE_DPDM
            dpdm_engine_reset(&port->dpdm, &port->hal);
#endif
            port_zero_contract(&port->contract);
            if (port->event_cb != NULL) {
                port->event_cb(port->port_id, FASTCHG_EVT_DETACHED, &port->contract, port->event_user_data);
            }
        }
    }

    if (port->attached) {
        bool tx_failed = false;
        fastchg_role_t prev_role = port->contract.role;
        uint32_t prl_w = pd_prl_tick(&port->prl, &port->hal, now_ms, &tx_failed);
        uint32_t pe_w  = pd_pe_step(&port->pe, &port->prl, &port->pd_ext, &port->hal,
                                    &port->interlock, &port->arena, &port->cable,
                                    port->typec.sink_tx_ok, tx_failed, now_ms);
        uint32_t ext_w = pd_ext_step(&port->pd_ext, &port->prl, &port->hal, now_ms);
        next_w = fastchg_wakeup_min(next_w, prl_w);
        next_w = fastchg_wakeup_min(next_w, pe_w);
        next_w = fastchg_wakeup_min(next_w, ext_w);

        /* Handle PE ErrorRecovery escalation (e.g. PR_Swap PS_RDY / vSafe0V timeout) */
        if (port->pe.error_recovery_req) {
            port->pe.error_recovery_req  = false;
            port->attached               = false;
            port->vendor_override_active = false;
            port->slew_hold_mv           = 0u;
            port->pd_ext.pending_svdm_tx = false;
            fastchg_interlock_clear(&port->interlock, FASTCHG_LOCK_HARD_RESET |
                                                      FASTCHG_LOCK_PR_SWAP_BUSY |
                                                      FASTCHG_LOCK_PD_EXPLICIT |
                                                      FASTCHG_LOCK_DIRECT_CHARGE);
            fastchg_interlock_release_arena(&port->interlock, &port->arena, FASTCHG_ARENA_FREE);
            pd_typec_error_recovery(&port->typec, &port->hal, now_ms);
#if FASTCHG_ENABLE_DPDM
            dpdm_engine_reset(&port->dpdm, &port->hal);
#endif
            port_zero_contract(&port->contract);
            if (port->event_cb != NULL) {
                port->event_cb(port->port_id, FASTCHG_EVT_DETACHED, &port->contract, port->event_user_data);
            }
            next_w = fastchg_wakeup_min(next_w, PD_T_ERROR_RECOVERY_MS);
        } else {
            if (port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
                port->vendor_override_active = false;
            }

            port->typec.pd_explicit_contract = port->pe.explicit_contract;
            port->typec.in_hard_reset_or_prs = fastchg_interlock_has(
                &port->interlock, FASTCHG_LOCK_HARD_RESET | FASTCHG_LOCK_PR_SWAP_BUSY);

            if (port->pe.pwr_role != prev_role && !port->typec.in_hard_reset_or_prs) {
                pd_typec_force_role_after_pr_swap(&port->typec, &port->hal, port->pe.pwr_role, now_ms);
                port->pe.snk_tx_ok_cached    = port->typec.sink_tx_ok;
                port->contract.role          = port->pe.pwr_role;
                port->vendor_override_active = false;
                port->arbiter.vendor_base_mv = 0u;
                port->arbiter.vendor_base_ma = 0u;
                fastchg_interlock_release_arena(&port->interlock, &port->arena, FASTCHG_ARENA_FREE);
                fastchg_scanner_init(&port->scanner, port->scanner.enabled_protos);
                port_refresh_local_svids(port);
#if FASTCHG_ENABLE_DPDM
                dpdm_engine_reset(&port->dpdm, &port->hal);
                port->dpdm.role = port->pe.pwr_role;
#endif
                if (port->event_cb != NULL) {
                    port->event_cb(port->port_id, FASTCHG_EVT_ROLE_SWAPPED, &port->contract, port->event_user_data);
                }
            }
        }
    }
#endif

    if (port->attached) {
        fastchg_proto_t prev_proto = port->contract.proto;
        uint32_t prev_mv = port->contract.voltage_mv;
        uint32_t prev_ma = port->contract.current_ma;
        uint32_t prev_faults = port->interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK;
        uint32_t prot_mv, prot_ma, cur_faults;

        uint32_t sc_w = fastchg_scanner_step(port, now_ms);
        next_w = fastchg_wakeup_min(next_w, sc_w);

#if FASTCHG_ENABLE_DPDM
        if (port->dpdm.detected_proto != FASTCHG_PROTO_NONE &&
            !fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_DIRECT_CHARGE)) {
            port->contract.proto         = port->dpdm.detected_proto;
            port->contract.voltage_mv    = port->dpdm.negotiated_mv;
            port->contract.current_ma    = port->dpdm.negotiated_ma;
            port->contract.max_power_mw  = (port->dpdm.negotiated_mv * port->dpdm.negotiated_ma) / 1000u;
            port->contract.auth_verified = port->dpdm.ufcs_auth_ok;
        }
#endif

        fastchg_arbiter_apply(port, temp_c10, now_ms);

        /* Latch 300ms downward transition hold window for physical RC VBUS bleed */
        if (port->contract.voltage_mv < prev_mv) {
            if (prev_mv >= port->slew_hold_mv || fastchg_time_elapsed(now_ms, port->slew_start_ms, 300u)) {
                port->slew_hold_mv  = prev_mv;
                port->slew_start_ms = now_ms;
            }
        }

#if FASTCHG_ENABLE_PD
        if (port->contract.role == FASTCHG_ROLE_SNK) {
            uint32_t disc_mv = port->contract.voltage_mv;
            if (port->pe.req_mv > 0u && port->pe.req_mv < disc_mv) {
                disc_mv = port->pe.req_mv;
            }
            pd_typec_update_sink_contract_mv(&port->typec, disc_mv);
        }
#endif

        /* Slew-aware dynamic OVP / OCP ceiling: covers active, staged & decaying VBUS */
        prot_mv = (prev_mv > port->contract.voltage_mv) ? prev_mv : port->contract.voltage_mv;
        prot_ma = (prev_ma > port->contract.current_ma) ? prev_ma : port->contract.current_ma;
        if (port->slew_hold_mv > prot_mv && !fastchg_time_elapsed(now_ms, port->slew_start_ms, 300u)) {
            prot_mv = port->slew_hold_mv;
        }
#if FASTCHG_ENABLE_PD
        if (port->pe.contract_mv > prot_mv) { prot_mv = port->pe.contract_mv; }
        if (port->pe.contract_ma > prot_ma) { prot_ma = port->pe.contract_ma; }
        if (port->pe.req_mv      > prot_mv) { prot_mv = port->pe.req_mv;      }
        if (port->pe.req_ma      > prot_ma) { prot_ma = port->pe.req_ma;      }
#endif

        cur_faults = fastchg_interlock_poll_protection(&port->interlock,
                                                       prot_mv, prot_ma,
                                                       vbus_mv, ibus_ma, temp_c10);
        if (cur_faults != 0u) {
            if (port->hal.src_enable_vbus != NULL) {
                port->hal.src_enable_vbus(port->hal.user_ctx, false);
            }
            if (port->hal.snk_enable_path != NULL) {
                port->hal.snk_enable_path(port->hal.user_ctx, false);
            }
            if (prev_faults == 0u && port->event_cb != NULL) {
                port->event_cb(port->port_id, FASTCHG_EVT_FAULT_LATCHED, &port->contract, port->event_user_data);
            }
        } else if (prev_faults != 0u && port->event_cb != NULL) {
            port->event_cb(port->port_id, FASTCHG_EVT_FAULT_CLEARED, &port->contract, port->event_user_data);
        }

        if (port->event_cb != NULL &&
            (port->contract.proto != prev_proto ||
             port->contract.voltage_mv != prev_mv ||
             port->contract.current_ma != prev_ma)) {
            port->event_cb(port->port_id, FASTCHG_EVT_CONTRACT_UPDATED, &port->contract, port->event_user_data);
        }
    }

    return next_w;
}

fastchg_status_t fastchg_port_set_sink_request(fastchg_port_t *port,
                                               uint32_t mv, uint32_t ma,
                                               bool prefer_pps_avs,
                                               bool allow_epr)
{
    if (port == NULL || !port->initialized) {
        return FASTCHG_ERR_PARAM;
    }
    port->arbiter.user_req_mv = mv;
    port->arbiter.user_req_ma = ma;
#if FASTCHG_ENABLE_PD
    pd_pe_set_sink_target(&port->pe, mv, ma, prefer_pps_avs, allow_epr);
#else
    FASTCHG_UNUSED(prefer_pps_avs);
    FASTCHG_UNUSED(allow_epr);
#endif
#if FASTCHG_ENABLE_DPDM
    dpdm_engine_set_target(&port->dpdm, mv, ma);
#endif
    return FASTCHG_OK;
}

fastchg_status_t fastchg_port_set_source_budget(fastchg_port_t *port,
                                                uint32_t max_power_mw,
                                                bool lock_5v_only,
                                                uint32_t now_ms)
{
    uint32_t spr[5] = { 0u };
    uint32_t epr[4] = { 0u };
    uint8_t  spr_cnt = 0u, epr_cnt = 0u;
    uint32_t pdp_calc;
    uint8_t  pdp_w;
    bool     has_pd_contract = false;

    if (port == NULL || !port->initialized) {
        return FASTCHG_ERR_PARAM;
    }
    port->arbiter.mp_budget_mw = max_power_mw;
    if (!lock_5v_only && port->arbiter.base_mp_budget_mw == 0u) {
        port->arbiter.base_mp_budget_mw = max_power_mw;
    }
    pdp_calc = max_power_mw / 1000u;
    if (pdp_calc > 240u) { pdp_calc = 240u; }
    pdp_w = (uint8_t)pdp_calc;

    if (lock_5v_only || max_power_mw <= 15000u) {
        uint32_t ma5 = max_power_mw / 5u;
        if (ma5 > 3000u) { ma5 = 3000u; }
        if (ma5 < 500u)  { ma5 = 500u;  }
        spr[spr_cnt++] = PD_PDO_FIXED_MAKE(5000u, ma5, (1UL << 29) | (1UL << 26) | (1UL << 24));
    } else {
        spr[spr_cnt++] = PD_PDO_FIXED_MAKE(5000u, 3000u, (1UL << 29) | (1UL << 26) | (1UL << 24));
        if (max_power_mw >= 18000u) {
            uint32_t ma9 = max_power_mw / 9u;
            if (ma9 > 3000u) { ma9 = 3000u; }
            spr[spr_cnt++] = PD_PDO_FIXED_MAKE(9000u, ma9, 0u);
        }
        if (max_power_mw >= 27000u) {
            uint32_t ma15 = max_power_mw / 15u;
            if (ma15 > 3000u) { ma15 = 3000u; }
            spr[spr_cnt++] = PD_PDO_FIXED_MAKE(15000u, ma15, 0u);
        }
        if (max_power_mw >= 27000u) {
            uint32_t ma20 = max_power_mw / 20u;
            uint32_t pps_max_mv = (max_power_mw >= 105000u) ? 21000u : 20000u;
            if (ma20 > 5000u) { ma20 = 5000u; }
            spr[spr_cnt++] = PD_PDO_FIXED_MAKE(20000u, ma20, 0u);
            spr[spr_cnt++] = PD_APDO_PPS_MAKE(3300u, pps_max_mv, ma20, false);
        }
        /* Compliant USB-PD R3.2 Table 10-2 EPR Source PDO progression */
        if (max_power_mw >= 240000u) {
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(28000u, 5000u, 0u);
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(36000u, 5000u, 0u);
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(48000u, 5000u, 0u);
            epr[epr_cnt++] = PD_APDO_EPR_AVS_MAKE(15000u, 48000u, 240u);
        } else if (max_power_mw >= 180000u) {
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(28000u, 5000u, 0u);
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(36000u, 5000u, 0u);
            epr[epr_cnt++] = PD_APDO_EPR_AVS_MAKE(15000u, 36000u, pdp_w);
        } else if (max_power_mw >= 140000u) {
            epr[epr_cnt++] = PD_PDO_FIXED_MAKE(28000u, 5000u, 0u);
            epr[epr_cnt++] = PD_APDO_EPR_AVS_MAKE(15000u, 28000u, pdp_w);
        }
    }

#if FASTCHG_ENABLE_PD
    has_pd_contract = port->pe.explicit_contract;
    port->pd_ext.local_id.pdp_watts = pdp_w;
    pd_pe_set_source_caps(&port->pe, spr, spr_cnt, epr, epr_cnt, pdp_w);
    if (port->attached && port->pe.pwr_role == FASTCHG_ROLE_SRC) {
        (void)pd_pe_trigger_renegotiate(&port->pe, &port->prl, &port->hal,
                                        &port->interlock, &port->cable, now_ms);
    }
#else
    FASTCHG_UNUSED(spr);
    FASTCHG_UNUSED(spr_cnt);
    FASTCHG_UNUSED(epr);
    FASTCHG_UNUSED(epr_cnt);
    FASTCHG_UNUSED(pdp_w);
#endif

#if FASTCHG_ENABLE_DPDM
    dpdm_engine_set_source_limits(&port->dpdm,
                                  lock_5v_only ? 5000u : 20000u,
                                  (lock_5v_only || max_power_mw < 65000u) ? 3000u : 5000u);
#endif

    /* Immediate active VBUS step-down for non-PD / UFCS / wire / direct-charge Source */
    if (lock_5v_only && port->attached && port->contract.role == FASTCHG_ROLE_SRC) {
        port->vendor_override_active = false;
        if (!has_pd_contract || fastchg_interlock_has(&port->interlock, FASTCHG_LOCK_DIRECT_CHARGE)) {
            uint32_t ma5 = max_power_mw / 5u;
            if (ma5 > 3000u) { ma5 = 3000u; }
            if (ma5 < 500u)  { ma5 = 500u;  }
            if (port->contract.voltage_mv > 5000u) {
                port->slew_hold_mv  = port->contract.voltage_mv;
                port->slew_start_ms = now_ms;
            }
            if (port->hal.src_set_vbus_mv_ma != NULL) {
                (void)port->hal.src_set_vbus_mv_ma(port->hal.user_ctx, 5000u, ma5);
            }
            fastchg_interlock_clear(&port->interlock, FASTCHG_LOCK_DIRECT_CHARGE | FASTCHG_LOCK_DPDM_HV_ACTIVE);
            if (!has_pd_contract) {
                fastchg_interlock_release_arena(&port->interlock, &port->arena, FASTCHG_ARENA_FREE);
            }
#if FASTCHG_ENABLE_DPDM
            if (port->dpdm.negotiated_mv > 5000u) {
                port->dpdm.negotiated_mv = 5000u;
            }
            if (port->dpdm.negotiated_ma > ma5) {
                port->dpdm.negotiated_ma = ma5;
            }
#endif
            if (port->contract.voltage_mv > 5000u) {
                port->contract.voltage_mv = 5000u;
            }
            if (port->contract.current_ma > ma5) {
                port->contract.current_ma = ma5;
            }
            port->contract.max_power_mw = (port->contract.voltage_mv * port->contract.current_ma) / 1000u;
        }
    }

    FASTCHG_UNUSED(now_ms);
    return FASTCHG_OK;
}
