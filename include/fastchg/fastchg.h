/**
 * @file fastchg.h
 * @brief Single-Port Unified Orchestrator (`fastchg_port_t`).
 */
#ifndef FASTCHG_H
#define FASTCHG_H

#include <stdint.h>
#include <stdbool.h>
#include "types.h"
#include "vendor_keys.h"
#include "interlock.h"
#include "pd_typec.h"
#include "pd_prl.h"
#include "pd_ext_msgs.h"
#include "pd_pe.h"
#include "dpdm.h"
#include "vendor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FASTCHG_EVT_ATTACHED = 0,
    FASTCHG_EVT_DETACHED,
    FASTCHG_EVT_CONTRACT_UPDATED,
    FASTCHG_EVT_ROLE_SWAPPED,
    FASTCHG_EVT_FAULT_LATCHED,
    FASTCHG_EVT_FAULT_CLEARED
} fastchg_event_type_t;

typedef void (*fastchg_event_cb_t)(uint8_t port_id,
                                   fastchg_event_type_t evt,
                                   const fastchg_contract_t *contract,
                                   void *user_data);

typedef enum {
    SCAN_IDLE = 0,
    SCAN_WAIT_PD_ATTACH,
    SCAN_PD_ACTIVE,
    SCAN_VENDOR_PD_PROBE,
    SCAN_DPDM_UFCS_PROBE,
    SCAN_VENDOR_WIRE_PROBE,
    SCAN_LOCKED
} fastchg_scan_state_t;

typedef struct {
    fastchg_scan_state_t state;
    uint64_t             enabled_protos;
    uint32_t             state_enter_ms;
    uint8_t              wire_vendor_idx;
    uint8_t              tried_pd_vendor_mask;
} fastchg_scanner_t;

typedef struct {
    uint32_t user_req_mv;
    uint32_t user_req_ma;
    uint32_t vendor_base_mv;
    uint32_t vendor_base_ma;
    uint32_t base_mp_budget_mw;
    uint32_t mp_budget_mw;
    uint32_t effective_mv;
    uint32_t effective_ma;
    uint16_t thermal_permil;
} fastchg_arbiter_t;

typedef struct fastchg_port {
    uint8_t                    port_id;
    bool                       initialized;
    bool                       attached;
    bool                       vendor_override_active;

    fastchg_hal_t              hal;
    const fastchg_key_store_t *keys;

    volatile uint32_t          isr_events;

    /* Downward voltage transition RC-bleed OVP guard window */
    uint32_t                   slew_hold_mv;
    uint32_t                   slew_start_ms;

    fastchg_interlock_t        interlock;
    fastchg_vendor_arena_t     arena;
    fastchg_cable_info_t       cable;
    fastchg_contract_t         contract;
    fastchg_scanner_t          scanner;
    fastchg_arbiter_t          arbiter;

#if FASTCHG_ENABLE_PD
    pd_typec_t                 typec;
    pd_prl_t                   prl;
    pd_ext_ctx_t               pd_ext;
    pd_pe_t                    pe;
#endif

#if FASTCHG_ENABLE_DPDM
    dpdm_engine_t              dpdm;
#endif

    fastchg_event_cb_t         event_cb;
    void                      *event_user_data;
    uint32_t                   local_xid;
} fastchg_port_t;

void     fastchg_scanner_init(fastchg_scanner_t *sc, uint64_t enabled_protos);
uint32_t fastchg_scanner_step(fastchg_port_t *port, uint32_t now_ms);

void fastchg_arbiter_init(fastchg_arbiter_t *arb, uint32_t default_budget_mw);
void fastchg_arbiter_apply(fastchg_port_t *port, int16_t temp_deci_c, uint32_t now_ms);

fastchg_status_t fastchg_port_init(fastchg_port_t *port,
                                   uint8_t port_id,
                                   const fastchg_hal_t *hal,
                                   const fastchg_key_store_t *keys,
                                   fastchg_role_t role,
                                   uint16_t vid, uint16_t pid,
                                   uint8_t pdp_watts);

void fastchg_port_notify_isr(fastchg_port_t *port, uint32_t isr_evt_mask);

fastchg_status_t fastchg_port_on_pd_rx_isr(fastchg_port_t *port,
                                           fastchg_ordered_set_t sop,
                                           const uint8_t *raw,
                                           uint16_t raw_len,
                                           bool has_crc,
                                           uint32_t now_ms);

uint32_t fastchg_port_step(fastchg_port_t *port, uint32_t now_ms);

fastchg_status_t fastchg_port_set_sink_request(fastchg_port_t *port,
                                               uint32_t mv, uint32_t ma,
                                               bool prefer_pps_avs,
                                               bool allow_epr);

fastchg_status_t fastchg_port_set_source_budget(fastchg_port_t *port,
                                                uint32_t max_power_mw,
                                                bool lock_5v_only,
                                                uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_H */
