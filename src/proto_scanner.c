/**
 * @file proto_scanner.c
 * @brief Non-destructive Priority-Driven Protocol Scanner (Sink & Source):
 *        1. USB-PD Explicit Contract (SPR / PPS / EPR / AVS)
 *        2. Staggered SVDM Identity (Source 0ms, Sink 20ms + 1 retry) + SVID
 *           Discovery -> Proprietary PD-VDM Unlock (skips proprietary VDM
 *           probes whenever Sink already holds an active EPR >20V contract)
 *        3. Fallback when non-PD Source: UFCS 2.0/1.0 -> Huawei SCP -> VOOC 2-Wire
 *           -> vivo 1-Wire -> FCP / AFC / QC 2.0 / QC 3.0 / QC 3+ / PE+ / BC1.2.
 */
#include "fastchg/fastchg.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

void fastchg_scanner_init(fastchg_scanner_t *sc, uint64_t enabled_protos)
{
    if (sc == NULL) {
        return;
    }
    sc->state                = SCAN_IDLE;
    sc->enabled_protos       = (enabled_protos == 0ULL) ? ~0ULL : enabled_protos;
    sc->state_enter_ms       = 0u;
    sc->wire_vendor_idx      = 0u;
    sc->tried_pd_vendor_mask = 0u;
}

static bool scanner_range_enabled(const fastchg_scanner_t *sc,
                                  fastchg_proto_t first_p, fastchg_proto_t last_p)
{
    for (unsigned p = (unsigned)first_p; p <= (unsigned)last_p; ++p) {
        if ((sc->enabled_protos & FASTCHG_PROTO_BIT(p)) != 0ULL) {
            return true;
        }
    }
    return false;
}

static void scanner_commit_vendor_contract(fastchg_port_t *port, fastchg_proto_t vp,
                                           uint32_t vmv, uint32_t vma, bool auth_ok)
{
    if (vp == FASTCHG_PROTO_NONE) {
        return;
    }
    if (vp == FASTCHG_PROTO_PD_SPR) {
        port->vendor_override_active = false;
        return;
    }
    port->vendor_override_active     = true;
    port->arbiter.vendor_base_mv     = vmv;
    port->arbiter.vendor_base_ma     = vma;
    port->contract.proto             = vp;
    port->contract.voltage_mv        = vmv;
    port->contract.current_ma        = vma;
    port->contract.max_power_mw      = (uint32_t)(((uint64_t)vmv * (uint64_t)vma) / 1000ULL);
    port->contract.is_pps_or_direct  = true;
    port->contract.is_epr            = (vmv > 21000u);
    port->contract.auth_verified     = auth_ok;
}

static uint32_t step_active_vendor_wire_src(fastchg_port_t *port, int16_t temp_deci_c, uint32_t now_ms)
{
    uint32_t w = FASTCHG_WAIT_FOREVER_MS;
    fastchg_proto_t vp = FASTCHG_PROTO_NONE;
    uint32_t vmv = port->contract.voltage_mv;
    uint32_t vma = port->contract.current_ma;

    FASTCHG_UNUSED(temp_deci_c);
    FASTCHG_UNUSED(now_ms);

    switch (port->interlock.arena_owner) {
#if FASTCHG_ENABLE_VOOC
    case FASTCHG_ARENA_VOOC:
        w = vendor_vooc_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                             port->keys, &port->cable, true, now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_VIVO
    case FASTCHG_ARENA_VIVO:
        w = vendor_vivo_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                             port->keys, &port->cable, true, now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_SCP
    case FASTCHG_ARENA_SCP:
        w = vendor_scp_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                            port->keys, &port->cable, true, temp_deci_c, now_ms, &vp, &vmv, &vma);
        break;
#endif
    default:
        break;
    }
    if (vp != FASTCHG_PROTO_NONE) {
        scanner_commit_vendor_contract(port, vp, vmv, vma, vp != FASTCHG_PROTO_SCP_LV && vp != FASTCHG_PROTO_SCP_HV);
    }
    return w;
}

#if FASTCHG_ENABLE_PD

#if (FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || \
     FASTCHG_ENABLE_SCP    || FASTCHG_ENABLE_MOTO)
static bool port_has_peer_svid(const pd_ext_ctx_t *ext, uint16_t svid)
{
    for (uint8_t i = 0u; i < ext->peer_svid_count; ++i) {
        if (ext->peer_svids[i] == svid) {
            return true;
        }
    }
    return false;
}
#endif

static uint32_t step_active_vendor_pd(fastchg_port_t *port, int16_t temp_deci_c,
                                      bool s_ok, uint32_t now_ms)
{
    uint32_t w = FASTCHG_WAIT_FOREVER_MS;
    fastchg_proto_t vp = FASTCHG_PROTO_NONE;
    uint32_t vmv = port->contract.voltage_mv;
    uint32_t vma = port->contract.current_ma;

    FASTCHG_UNUSED(temp_deci_c);
    FASTCHG_UNUSED(s_ok);
    FASTCHG_UNUSED(now_ms);

    switch (port->interlock.arena_owner) {
#if FASTCHG_ENABLE_XIAOMI
    case FASTCHG_ARENA_XIAOMI:
        w = vendor_xiaomi_step(&port->arena, &port->pe, &port->prl, &port->hal,
                               &port->interlock, port->keys, &port->cable, s_ok,
                               now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_VOOC
    case FASTCHG_ARENA_VOOC:
        w = vendor_vooc_step(&port->arena, &port->pe, &port->prl, &port->hal,
                             &port->interlock, port->keys, &port->cable, s_ok,
                             now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_VIVO
    case FASTCHG_ARENA_VIVO:
        w = vendor_vivo_step(&port->arena, &port->pe, &port->prl, &port->hal,
                             &port->interlock, port->keys, &port->cable, s_ok,
                             now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_SCP
    case FASTCHG_ARENA_SCP:
        w = vendor_scp_step(&port->arena, &port->pe, &port->prl, &port->hal,
                            &port->interlock, port->keys, &port->cable, s_ok,
                            temp_deci_c, now_ms, &vp, &vmv, &vma);
        break;
#endif
#if FASTCHG_ENABLE_MOTO
    case FASTCHG_ARENA_MOTO:
        w = vendor_moto_step(&port->arena, &port->pe, &port->prl, &port->hal,
                             &port->interlock, port->keys, &port->cable, s_ok,
                             now_ms, &vp, &vmv, &vma);
        break;
#endif
    default:
        break;
    }

    if (vp != FASTCHG_PROTO_NONE) {
        scanner_commit_vendor_contract(port, vp, vmv, vma, vp != FASTCHG_PROTO_PD_SPR);
    }
    if (port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
        port->vendor_override_active = false;
    }
    return w;
}
#endif

uint32_t fastchg_scanner_step(fastchg_port_t *port, uint32_t now_ms)
{
    fastchg_scanner_t *sc;
    int16_t temp_deci_c = 250;

    if (port == NULL || !port->attached) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    sc = &port->scanner;
    if (port->hal.get_temp_deci_c != NULL) {
        temp_deci_c = port->hal.get_temp_deci_c(port->hal.user_ctx);
    }
    FASTCHG_UNUSED(scanner_range_enabled);
    FASTCHG_UNUSED(step_active_vendor_wire_src);

    /* Source Role Orchestration */
#if FASTCHG_ENABLE_PD
    if (port->pe.pwr_role == FASTCHG_ROLE_SRC) {
        /* Source probes Peer Identity immediately at 0ms in PE_SRC_READY */
        if (port->pe.explicit_contract && port->pe.state == PE_SRC_READY &&
            !port->pe.svdm_id_probed && !port->prl.tx_awaiting_gcrc &&
            !port->prl.ext_tx_active && !port->prl.ext_rx_active) {
            if (pd_svdm_discover_peer_id(&port->prl, &port->hal, now_ms) == FASTCHG_OK) {
                port->pe.svdm_id_probed = true;
                return 25u;
            }
        }
        if (port->interlock.arena_owner != FASTCHG_ARENA_FREE) {
            if (port->pe.explicit_contract) {
                return step_active_vendor_pd(port, temp_deci_c, true, now_ms);
            }
            return step_active_vendor_wire_src(port, temp_deci_c, now_ms);
        }
#if FASTCHG_ENABLE_DPDM
        if (!port->pe.explicit_contract) {
            return dpdm_engine_step(&port->dpdm, &port->hal, &port->interlock,
                                    port->keys, &port->cable, temp_deci_c, now_ms);
        }
#endif
        return FASTCHG_WAIT_FOREVER_MS;
    }
#else
    if (port->contract.role == FASTCHG_ROLE_SRC) {
        if (port->interlock.arena_owner != FASTCHG_ARENA_FREE) {
            return step_active_vendor_wire_src(port, temp_deci_c, now_ms);
        }
#if FASTCHG_ENABLE_DPDM
        return dpdm_engine_step(&port->dpdm, &port->hal, &port->interlock,
                                port->keys, &port->cable, temp_deci_c, now_ms);
#else
        FASTCHG_UNUSED(temp_deci_c);
        return FASTCHG_WAIT_FOREVER_MS;
#endif
    }
#endif

    switch (sc->state) {
    case SCAN_IDLE:
        sc->state                = SCAN_WAIT_PD_ATTACH;
        sc->state_enter_ms       = now_ms;
        sc->wire_vendor_idx      = 0u;
        sc->tried_pd_vendor_mask = 0u;
        return 50u;

    case SCAN_WAIT_PD_ATTACH:
#if FASTCHG_ENABLE_PD
        if (port->pe.explicit_contract) {
            sc->state          = SCAN_PD_ACTIVE;
            sc->state_enter_ms = now_ms;
            return 20u;
        }
#endif
        if (fastchg_time_elapsed(now_ms, sc->state_enter_ms, 500u)) {
            sc->state          = SCAN_DPDM_UFCS_PROBE;
            sc->state_enter_ms = now_ms;
            return 10u;
        }
        return fastchg_time_remaining(now_ms, sc->state_enter_ms, 500u);

    case SCAN_PD_ACTIVE:
#if FASTCHG_ENABLE_PD
    {
        bool can_snk_tx = (port->typec.sink_tx_ok || port->prl.spec_rev < PD_SPEC_REV_3_0);
        bool phy_idle   = (!port->prl.tx_awaiting_gcrc && !port->prl.ext_tx_active && !port->prl.ext_rx_active);
        bool epr_hv     = (port->pe.epr_mode_active && port->pe.contract_mv > 20000u);
        FASTCHG_UNUSED(epr_hv);

        if (port->pe.state != PE_SNK_READY) {
            return 20u;
        }

        /* Stagger Sink DISC_ID by 20ms so Source probes first without collision */
        if (!port->pe.svdm_id_probed) {
            if (!fastchg_time_elapsed(now_ms, sc->state_enter_ms, 20u)) {
                return fastchg_time_remaining(now_ms, sc->state_enter_ms, 20u);
            }
            if (can_snk_tx && phy_idle) {
                if (pd_svdm_discover_peer_id(&port->prl, &port->hal, now_ms) == FASTCHG_OK) {
                    port->pe.svdm_id_probed = true;
                    sc->state_enter_ms      = now_ms;
                    return 25u;
                }
            }
            if (!fastchg_time_elapsed(now_ms, sc->state_enter_ms, 80u)) {
                return 20u;
            }
            port->pe.svdm_id_probed = true;
            sc->state_enter_ms      = now_ms;
        } else if (!port->pd_ext.peer_id_valid && port->pe.svdm_id_retries == 0u &&
                   fastchg_time_elapsed(now_ms, sc->state_enter_ms, 30u) &&
                   can_snk_tx && phy_idle) {
            port->pe.svdm_id_retries = 1u;
            if (pd_svdm_discover_peer_id(&port->prl, &port->hal, now_ms) == FASTCHG_OK) {
                sc->state_enter_ms = now_ms;
                return 25u;
            }
        }

        if (!port->pe.svdm_probed) {
            if (can_snk_tx && phy_idle &&
                (port->pd_ext.peer_id_valid || fastchg_time_elapsed(now_ms, sc->state_enter_ms, 30u))) {
                if (pd_svdm_discover_peer_svids(&port->prl, &port->hal, now_ms) == FASTCHG_OK) {
                    port->pe.svdm_probed = true;
                    sc->state_enter_ms   = now_ms;
                    return 30u;
                }
            }
            if (!fastchg_time_elapsed(now_ms, sc->state_enter_ms, 80u)) {
                return 20u;
            }
            port->pe.svdm_probed = true;
            sc->state_enter_ms   = now_ms;
        }

        if ((port->pd_ext.peer_svid_count > 0u || fastchg_time_elapsed(now_ms, sc->state_enter_ms, 40u)) &&
            port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
#if FASTCHG_ENABLE_XIAOMI
            if (!epr_hv && (sc->tried_pd_vendor_mask & 0x01u) == 0u &&
                scanner_range_enabled(sc, FASTCHG_PROTO_MI_TURBO_33W, FASTCHG_PROTO_MI_HYPER_210W) &&
                port_has_peer_svid(&port->pd_ext, PD_SVID_XIAOMI)) {
                sc->tried_pd_vendor_mask |= 0x01u;
                vendor_xiaomi_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, 0u, now_ms);
                sc->state = SCAN_VENDOR_PD_PROBE;
                return 15u;
            }
#endif
#if FASTCHG_ENABLE_VOOC
            if (!epr_hv && (sc->tried_pd_vendor_mask & 0x02u) == 0u &&
                scanner_range_enabled(sc, FASTCHG_PROTO_VOOC_20W, FASTCHG_PROTO_SUPERVOOC_240W) &&
                port_has_peer_svid(&port->pd_ext, PD_SVID_OPPO_VOOC)) {
                sc->tried_pd_vendor_mask |= 0x02u;
                vendor_vooc_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, true, 0u, now_ms);
                sc->state = SCAN_VENDOR_PD_PROBE;
                return 15u;
            }
#endif
#if FASTCHG_ENABLE_VIVO
            if (!epr_hv && (sc->tried_pd_vendor_mask & 0x04u) == 0u &&
                scanner_range_enabled(sc, FASTCHG_PROTO_VIVO_FC_22P5W, FASTCHG_PROTO_VIVO_SFC_200W) &&
                port_has_peer_svid(&port->pd_ext, PD_SVID_VIVO)) {
                sc->tried_pd_vendor_mask |= 0x04u;
                vendor_vivo_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, true, 0u, now_ms);
                sc->state = SCAN_VENDOR_PD_PROBE;
                return 15u;
            }
#endif
#if FASTCHG_ENABLE_SCP
            if (!epr_hv && (sc->tried_pd_vendor_mask & 0x08u) == 0u &&
                scanner_range_enabled(sc, FASTCHG_PROTO_SCP_LV, FASTCHG_PROTO_SCP_HV) &&
                port_has_peer_svid(&port->pd_ext, PD_SVID_HUAWEI)) {
                sc->tried_pd_vendor_mask |= 0x08u;
                vendor_scp_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, true, 0u, now_ms);
                sc->state = SCAN_VENDOR_PD_PROBE;
                return 15u;
            }
#endif
#if FASTCHG_ENABLE_MOTO
            if (!epr_hv && (sc->tried_pd_vendor_mask & 0x10u) == 0u &&
                scanner_range_enabled(sc, FASTCHG_PROTO_MOTO_TURBO_68W, FASTCHG_PROTO_MOTO_TURBO_140W) &&
                port_has_peer_svid(&port->pd_ext, PD_SVID_MOTOROLA)) {
                sc->tried_pd_vendor_mask |= 0x10u;
                vendor_moto_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, 0u, now_ms);
                sc->state = SCAN_VENDOR_PD_PROBE;
                return 15u;
            }
#endif
            sc->state = SCAN_LOCKED;
            return FASTCHG_WAIT_FOREVER_MS;
        }
        return 25u;
    }
#else
        sc->state = SCAN_DPDM_UFCS_PROBE;
        return 10u;
#endif

    case SCAN_VENDOR_PD_PROBE:
#if FASTCHG_ENABLE_PD
    {
        bool s_ok = (port->typec.sink_tx_ok || port->prl.spec_rev < PD_SPEC_REV_3_0);
        uint32_t w;
        if (port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
            port->vendor_override_active = false;
            sc->state = SCAN_PD_ACTIVE;
            return 10u;
        }
        w = step_active_vendor_pd(port, temp_deci_c, s_ok, now_ms);
        if (port->interlock.arena_owner == FASTCHG_ARENA_FREE) {
            port->vendor_override_active = false;
            sc->state = SCAN_PD_ACTIVE;
            return 10u;
        }
        return w;
    }
#else
        return FASTCHG_WAIT_FOREVER_MS;
#endif

    case SCAN_DPDM_UFCS_PROBE:
#if FASTCHG_ENABLE_PD
        if (port->pe.explicit_contract) {
            sc->state          = SCAN_PD_ACTIVE;
            sc->state_enter_ms = now_ms;
            return 10u;
        }
#endif
#if FASTCHG_ENABLE_DPDM
        if (port->dpdm.stage == DPDM_STAGE_FCP_PROBE && sc->wire_vendor_idx == 0u) {
            sc->state = SCAN_VENDOR_WIRE_PROBE;
            return 5u;
        }
        return dpdm_engine_step(&port->dpdm, &port->hal, &port->interlock,
                                port->keys, &port->cable, temp_deci_c, now_ms);
#else
        FASTCHG_UNUSED(temp_deci_c);
        return FASTCHG_WAIT_FOREVER_MS;
#endif

    case SCAN_VENDOR_WIRE_PROBE: {
        fastchg_proto_t vp = FASTCHG_PROTO_NONE;
        uint32_t vmv = port->contract.voltage_mv;
        uint32_t vma = port->contract.current_ma;
        uint32_t w   = FASTCHG_WAIT_FOREVER_MS;

        FASTCHG_UNUSED(vp);
        FASTCHG_UNUSED(vmv);
        FASTCHG_UNUSED(vma);
        FASTCHG_UNUSED(w);
        FASTCHG_UNUSED(temp_deci_c);

        if (sc->wire_vendor_idx == 0u) {
            sc->wire_vendor_idx = 1u;
#if FASTCHG_ENABLE_SCP
            if (scanner_range_enabled(sc, FASTCHG_PROTO_SCP_LV, FASTCHG_PROTO_SCP_HV)) {
                fastchg_interlock_release_arena(&port->interlock, &port->arena, port->interlock.arena_owner);
                vendor_scp_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, false, 66u, now_ms);
            }
#endif
        }
        if (sc->wire_vendor_idx == 1u) {
#if FASTCHG_ENABLE_SCP
            if (port->interlock.arena_owner == FASTCHG_ARENA_SCP) {
                w = vendor_scp_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                                    port->keys, &port->cable, false, temp_deci_c, now_ms,
                                    &vp, &vmv, &vma);
                scanner_commit_vendor_contract(port, vp, vmv, vma, false);
                if (port->interlock.arena_owner == FASTCHG_ARENA_SCP) {
                    return w;
                }
            }
#endif
            sc->wire_vendor_idx = 2u;
        }
        if (sc->wire_vendor_idx == 2u) {
            sc->wire_vendor_idx = 3u;
#if FASTCHG_ENABLE_VOOC
            if (scanner_range_enabled(sc, FASTCHG_PROTO_VOOC_20W, FASTCHG_PROTO_SUPERVOOC_240W)) {
                vendor_vooc_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, false, 65u, now_ms);
            }
#endif
        }
        if (sc->wire_vendor_idx == 3u) {
#if FASTCHG_ENABLE_VOOC
            if (port->interlock.arena_owner == FASTCHG_ARENA_VOOC) {
                w = vendor_vooc_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                                     port->keys, &port->cable, false, now_ms,
                                     &vp, &vmv, &vma);
                scanner_commit_vendor_contract(port, vp, vmv, vma, true);
                if (port->interlock.arena_owner == FASTCHG_ARENA_VOOC) {
                    return w;
                }
            }
#endif
            sc->wire_vendor_idx = 4u;
        }
        if (sc->wire_vendor_idx == 4u) {
            sc->wire_vendor_idx = 5u;
#if FASTCHG_ENABLE_VIVO
            if (scanner_range_enabled(sc, FASTCHG_PROTO_VIVO_FC_22P5W, FASTCHG_PROTO_VIVO_SFC_200W)) {
                vendor_vivo_start(&port->arena, &port->interlock, FASTCHG_ROLE_SNK, false, 660u, now_ms);
            }
#endif
        }
        if (sc->wire_vendor_idx == 5u) {
#if FASTCHG_ENABLE_VIVO
            if (port->interlock.arena_owner == FASTCHG_ARENA_VIVO) {
                w = vendor_vivo_step(&port->arena, NULL, NULL, &port->hal, &port->interlock,
                                     port->keys, &port->cable, false, now_ms,
                                     &vp, &vmv, &vma);
                scanner_commit_vendor_contract(port, vp, vmv, vma, true);
                if (port->interlock.arena_owner == FASTCHG_ARENA_VIVO) {
                    return w;
                }
            }
#endif
            sc->wire_vendor_idx = 6u;
        }
        port->vendor_override_active = false;
        sc->state = SCAN_DPDM_UFCS_PROBE;
        return 5u;
    }

    case SCAN_LOCKED:
    default:
        return FASTCHG_WAIT_FOREVER_MS;
    }
}
