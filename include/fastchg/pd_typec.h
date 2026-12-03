/**
 * @file pd_typec.h
 * @brief Complete USB Type-C Rev 2.4 Connection State Machine with dynamic
 *        `vSinkDisconnectPD` threshold and `Hard_Reset` / `PR_Swap` detach inhibit.
 */
#ifndef FASTCHG_PD_TYPEC_H
#define FASTCHG_PD_TYPEC_H

#include <stdint.h>
#include <stdbool.h>
#include "pd_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TYPEC_DISABLED = 0,
    TYPEC_ERROR_RECOVERY,
    TYPEC_UNATTACHED_SNK,
    TYPEC_ATTACH_WAIT_SNK,
    TYPEC_ATTACHED_SNK,
    TYPEC_UNATTACHED_SRC,
    TYPEC_ATTACH_WAIT_SRC,
    TYPEC_ATTACHED_SRC,
    TYPEC_TRY_SRC,
    TYPEC_TRY_WAIT_SNK,
    TYPEC_TRY_SNK,
    TYPEC_TRY_WAIT_SRC,
    TYPEC_AUDIO_ACCESSORY,
    TYPEC_DEBUG_ACCESSORY_SRC
} pd_typec_state_t;

typedef enum {
    TYPEC_TRY_NONE = 0,
    TYPEC_TRY_PREFER_SRC = 1,
    TYPEC_TRY_PREFER_SNK = 2
} pd_typec_try_pref_t;

typedef struct {
    pd_typec_state_t    state;
    fastchg_role_t      cfg_role;
    pd_typec_try_pref_t try_pref;
    fastchg_rp_level_t  src_rp_level;

    uint8_t             active_cc_pin;
    fastchg_cc_level_t  snk_rp_detected;
    fastchg_cc_level_t  prev_cc1;
    fastchg_cc_level_t  prev_cc2;
    bool                vconn_on;
    bool                ra_detected;
    bool                sink_tx_ok;
    bool                pd_explicit_contract;
    bool                in_hard_reset_or_prs; /* Suppresses VBUS-drop detach during HRST/PRS */

    uint16_t            vbus_disc_thresh_mv;  /* Dynamic vSinkDisconnectPD (2400..3670 mV) */
    bool                detach_debouncing;
    uint32_t            state_enter_ms;
    uint32_t            debounce_start_ms;
    uint32_t            detach_start_ms;
} pd_typec_t;

typedef enum {
    TYPEC_EVT_NONE = 0,
    TYPEC_EVT_ATTACHED_SNK,
    TYPEC_EVT_ATTACHED_SRC,
    TYPEC_EVT_DETACHED,
    TYPEC_EVT_RP_CHANGED,
    TYPEC_EVT_AUDIO_ACC,
    TYPEC_EVT_DEBUG_ACC
} pd_typec_event_t;

void pd_typec_init(pd_typec_t *tc, fastchg_role_t role,
                   pd_typec_try_pref_t try_pref, fastchg_rp_level_t src_rp);

void pd_typec_error_recovery(pd_typec_t *tc, const fastchg_hal_t *hal, uint32_t now_ms);
void pd_typec_force_role_after_pr_swap(pd_typec_t *tc, const fastchg_hal_t *hal,
                                       fastchg_role_t new_role, uint32_t now_ms);
void pd_typec_update_sink_contract_mv(pd_typec_t *tc, uint32_t contract_mv);

pd_typec_event_t pd_typec_step(pd_typec_t *tc, const fastchg_hal_t *hal,
                               uint32_t now_ms, uint32_t *out_next_wakeup_ms);

uint32_t pd_typec_get_default_current_ma(const pd_typec_t *tc);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_PD_TYPEC_H */
