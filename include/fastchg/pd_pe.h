/**
 * @file pd_pe.h
 * @brief USB-PD 2.0 - 3.3 Policy Engine with symmetric Sink & Source staged
 *        request commitment, EPR CTS compliance & smooth EXIT->SPR re-cap,
 *        vSafe0V-gated Hard Reset recovery, SinkTxOK-gated renegotiation queue,
 *        and vSafe0V/vSafe5V-verified PR_Swap + ErrorRecovery.
 */
#ifndef FASTCHG_PD_PE_H
#define FASTCHG_PD_PE_H

#include <stdint.h>
#include <stdbool.h>
#include "pd_prl.h"
#include "pd_ext_msgs.h"
#include "interlock.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PE_STATE_DISABLED = 0,

    PE_SNK_STARTUP,
    PE_SNK_DISCOVERY,
    PE_SNK_WAIT_FOR_CAPABILITIES,
    PE_SNK_EVALUATE_CAPABILITY,
    PE_SNK_SELECT_CAPABILITY,
    PE_SNK_TRANSITION_SINK,
    PE_SNK_READY,
    PE_SNK_EPR_WAIT_ENTER_ACK,
    PE_SNK_EPR_WAIT_SRC_CAP,
    PE_SNK_HARD_RESET,
    PE_SNK_TRANSITION_TO_DEFAULT,
    PE_SNK_SOFT_RESET,

    PE_SRC_STARTUP,
    PE_SRC_CABLE_DISCOVERY,
    PE_SRC_SEND_CAPABILITIES,
    PE_SRC_NEGOTIATE_CAPABILITY,
    PE_SRC_TRANSITION_SUPPLY,
    PE_SRC_SEND_PS_RDY,
    PE_SRC_READY,
    PE_SRC_EPR_SEND_ENTER_OK,
    PE_SRC_EPR_SEND_SOURCE_CAP,
    PE_SRC_EPR_WAIT_REQUEST,
    PE_SRC_HARD_RESET,
    PE_SRC_TRANSITION_TO_DEFAULT,
    PE_SRC_SOFT_RESET,

    PE_PRS_WAIT_ACCEPT,
    PE_PRS_SNK_TO_SRC_WAIT_PS_RDY,
    PE_PRS_SNK_TO_SRC_TURN_ON_VBUS,
    PE_PRS_SRC_TO_SNK_PS_OFF,
    PE_PRS_SRC_TO_SNK_WAIT_VSAFE0V,
    PE_PRS_SRC_TO_SNK_WAIT_PS_RDY,
    PE_BIST_CARRIER_MODE_2,
    PE_BIST_TEST_DATA
} pd_pe_state_t;

typedef bool (*pd_vdm_rx_hook_fn)(void *hook_ctx, fastchg_ordered_set_t sop,
                                  const uint32_t *vdos, uint8_t count,
                                  uint32_t now_ms);

typedef struct {
    pd_pe_state_t       state;
    fastchg_role_t      pwr_role;
    fastchg_data_role_t data_role;
    uint8_t             active_cc_pin;
    bool                vconn_source;

    uint32_t            snk_target_mv;
    uint32_t            snk_target_ma;
    bool                snk_prefer_pps_avs;
    bool                snk_allow_epr;

    uint32_t            local_src_pdos[FASTCHG_MAX_PDOS];
    uint8_t             local_src_pdo_cnt;
    uint8_t             local_src_spr_cnt;
    uint32_t            local_snk_pdos[7];
    uint8_t             local_snk_pdo_cnt;
    uint8_t             src_pdp_watts;

    uint32_t            peer_src_pdos[FASTCHG_MAX_PDOS];
    uint8_t             peer_src_pdo_cnt;
    uint8_t             peer_src_pdp_watts;
    uint8_t             selected_obj_pos;
    uint32_t            active_rdo;

    /* Symmetric Staged Request (Sink commits on PS_RDY; Source commits at VBUS set) */
    uint32_t            req_mv;
    uint32_t            req_ma;
    uint32_t            req_rdo;
    uint8_t             req_obj_pos;
    bool                req_pps;
    bool                req_avs;

    bool                explicit_contract;
    bool                epr_mode_active;
    bool                epr_entry_blocked;
    bool                error_recovery_req;
    bool                hr_seen_vsafe0v;
    bool                snk_tx_ok_cached;
    bool                snk_renegotiate_pending;
    bool                src_renegotiate_pending;
    bool                pps_active;
    bool                avs_active;
    bool                wait_retry_pending;
    bool                cable_probed;
    bool                svdm_id_probed;
    bool                svdm_probed;
    uint8_t             svdm_id_retries;

    uint32_t            contract_mv;
    uint32_t            contract_ma;

    uint32_t            state_timer_ms;
    uint32_t            wait_retry_ms;
    uint32_t            keepalive_timer_ms;
    uint8_t             caps_counter;
    uint8_t             hard_reset_counter;

    pd_vdm_rx_hook_fn   vdm_hook;
    void               *vdm_hook_ctx;
} pd_pe_t;

void pd_pe_init(pd_pe_t *pe, fastchg_role_t role, fastchg_data_role_t data_role);
void pd_pe_on_attach(pd_pe_t *pe, pd_prl_t *prl, const fastchg_hal_t *hal,
                     fastchg_role_t role, fastchg_data_role_t data_role,
                     uint8_t active_cc_pin, bool vconn_source, uint32_t now_ms);
void pd_pe_on_detach(pd_pe_t *pe, pd_prl_t *prl);
void pd_pe_on_hard_reset_rx(pd_pe_t *pe, pd_prl_t *prl, const fastchg_hal_t *hal,
                            fastchg_interlock_t *il, fastchg_vendor_arena_t *arena,
                            uint32_t now_ms);

void pd_pe_set_sink_target(pd_pe_t *pe, uint32_t target_mv, uint32_t target_ma,
                           bool prefer_pps_avs, bool allow_epr);

void pd_pe_set_source_caps(pd_pe_t *pe, const uint32_t *spr_pdos, uint8_t spr_cnt,
                           const uint32_t *epr_pdos, uint8_t epr_cnt,
                           uint8_t pdp_watts);

fastchg_status_t pd_pe_trigger_renegotiate(pd_pe_t *pe, pd_prl_t *prl,
                                           const fastchg_hal_t *hal,
                                           const fastchg_interlock_t *il,
                                           const fastchg_cable_info_t *cable,
                                           uint32_t now_ms);

fastchg_status_t pd_pe_request_pr_swap(pd_pe_t *pe, pd_prl_t *prl,
                                       const fastchg_hal_t *hal,
                                       bool sink_tx_ok, uint32_t now_ms);

fastchg_status_t pd_pe_send_uvdm(pd_pe_t *pe, pd_prl_t *prl,
                                 const fastchg_hal_t *hal,
                                 const uint32_t *vdos, uint8_t count,
                                 bool sink_tx_ok, uint32_t now_ms);

void pd_pe_handle_rx(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                     const fastchg_hal_t *hal, fastchg_interlock_t *il,
                     fastchg_vendor_arena_t *arena,
                     fastchg_cable_info_t *cable, const pd_rx_msg_t *msg,
                     int16_t temp_deci_c, uint32_t now_ms);

uint32_t pd_pe_step(pd_pe_t *pe, pd_prl_t *prl, pd_ext_ctx_t *ext,
                    const fastchg_hal_t *hal, fastchg_interlock_t *il,
                    fastchg_vendor_arena_t *arena,
                    fastchg_cable_info_t *cable, bool sink_tx_ok,
                    bool prl_tx_failed, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_PD_PE_H */
