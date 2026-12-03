/**
 * @file pd_ext_msgs.h
 * @brief USB-PD 3.0 - 3.3 Extended Messages, 8-slot Battery telemetry,
 *        SVDM 1.0/2.0/2.1 Initiator + Deferred-ACK Responder (incl. DFP/UFP VDO),
 *        SOP' E-Marker parser, dynamic local SVID list, and peer XID tracking.
 */
#ifndef FASTCHG_PD_EXT_MSGS_H
#define FASTCHG_PD_EXT_MSGS_H

#include <stdint.h>
#include <stdbool.h>
#include "pd_prl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PD_ADO_BATTERY_STATUS_CHG   (1UL << 25)
#define PD_ADO_OCP_EVENT            (1UL << 26)
#define PD_ADO_OTP_EVENT            (1UL << 27)
#define PD_ADO_OP_COND_CHG          (1UL << 28)
#define PD_ADO_SRC_INPUT_CHG        (1UL << 29)
#define PD_ADO_OVP_EVENT            (1UL << 30)
#define PD_ADO_EXT_EVENT_MASK       0x0000000FUL

typedef struct {
    uint16_t vid;
    uint16_t pid;
    uint32_t xid;
    uint8_t  fw_ver;
    uint8_t  hw_ver;
    uint8_t  pdp_watts;
    char     mfr_string[24];
} pd_local_ident_t;

typedef struct {
    uint16_t design_cap_wh10;
    uint16_t last_full_wh10;
    uint16_t soc_pc10;
    bool     present;
    uint8_t  charging_state;
} pd_battery_slot_t;

#define PD_MAX_BAT_SLOTS 8u /* 0..3 Fixed + 4..7 Hot-Swappable */

typedef struct {
    pd_local_ident_t  local_id;
    pd_battery_slot_t local_bat[PD_MAX_BAT_SLOTS];
    pd_battery_slot_t peer_bat[PD_MAX_BAT_SLOTS];

    uint8_t           peer_internal_temp_c;
    uint8_t           peer_temp_status;
    uint16_t          peer_pps_mv;
    uint16_t          peer_pps_ma;
    uint8_t           peer_pps_flags;
    uint32_t          peer_rmdo;
    uint32_t          peer_sido;
    uint32_t          last_peer_ado;
    uint32_t          peer_xid;
    uint16_t          peer_vid;
    bool              peer_id_valid;

    uint16_t          local_svids[6];
    uint8_t           local_svid_count;

    uint16_t          peer_svids[8];
    uint8_t           peer_svid_count;

    /* Deferred SVDM ACK/NAK queue when half-duplex TX or multi-chunk is active */
    bool              pending_svdm_tx;
    uint8_t           pending_svdm_ndo;
    uint32_t          pending_svdm_vdos[5];
} pd_ext_ctx_t;

void pd_ext_init(pd_ext_ctx_t *ext, uint16_t vid, uint16_t pid, uint8_t pdp_watts);

fastchg_status_t pd_ext_send_alert(pd_prl_t *prl, const fastchg_hal_t *hal,
                                   uint32_t ado_type_and_ext, uint8_t fixed_bats,
                                   uint8_t hot_swap_bats, uint32_t now_ms);

fastchg_status_t pd_ext_send_status(pd_prl_t *prl, const fastchg_hal_t *hal,
                                    int16_t temp_deci_c, uint8_t pwr_flags,
                                    uint32_t now_ms);

fastchg_status_t pd_ext_send_pps_status(pd_prl_t *prl, const fastchg_hal_t *hal,
                                        uint32_t vbus_mv, int32_t ibus_ma,
                                        bool ptf_limited, bool omf_cc_mode,
                                        uint32_t now_ms);

fastchg_status_t pd_ext_send_source_cap_ext(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                            const fastchg_hal_t *hal, uint32_t now_ms);

fastchg_status_t pd_ext_send_sink_cap_ext(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                          const fastchg_hal_t *hal, uint32_t now_ms);

fastchg_status_t pd_ext_send_revision(pd_prl_t *prl, const fastchg_hal_t *hal,
                                      uint32_t now_ms);

fastchg_status_t pd_ext_send_source_info(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                         const fastchg_hal_t *hal, bool is_managed,
                                         uint8_t reported_pdp_w, uint32_t now_ms);

fastchg_status_t pd_svdm_discover_cable(pd_prl_t *prl, const fastchg_hal_t *hal,
                                        uint32_t now_ms);

fastchg_status_t pd_svdm_discover_peer_id(pd_prl_t *prl, const fastchg_hal_t *hal,
                                          uint32_t now_ms);

fastchg_status_t pd_svdm_discover_peer_svids(pd_prl_t *prl, const fastchg_hal_t *hal,
                                             uint32_t now_ms);

bool pd_ext_handle_rx(pd_ext_ctx_t *ext, pd_prl_t *prl, const fastchg_hal_t *hal,
                      const pd_rx_msg_t *msg, fastchg_cable_info_t *cable,
                      int16_t local_temp_deci_c, uint32_t local_vbus_mv,
                      int32_t local_ibus_ma, uint32_t now_ms);

uint32_t pd_ext_step(pd_ext_ctx_t *ext, pd_prl_t *prl, const fastchg_hal_t *hal,
                     uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_PD_EXT_MSGS_H */
