/**
 * @file pd_prl.h
 * @brief USB-PD Protocol Layer with deferred inter-frame-gap chunk scheduling
 *        (eliminates back-to-back GoodCRC / Chunk TX collision).
 */
#ifndef FASTCHG_PD_PRL_H
#define FASTCHG_PD_PRL_H

#include <stdint.h>
#include <stdbool.h>
#include "pd_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PD_PRL_MAX_WIRE_FRAME  36u

typedef struct {
    fastchg_ordered_set_t sop;
    uint16_t              hdr;
    uint16_t              ext_hdr;
    bool                  is_ext;
    uint8_t               ndo;
    uint32_t              dos[7];
    uint16_t              ext_len;
    const uint8_t        *ext_data;
} pd_rx_msg_t;

typedef struct {
    uint8_t               tx_msg_id[3];
    int8_t                rx_last_id[3];
    uint8_t               spec_rev;
    fastchg_role_t        pwr_role;
    fastchg_data_role_t   data_role;

    bool                  tx_awaiting_gcrc;
    fastchg_ordered_set_t tx_sop;
    uint8_t               tx_retry_cnt;
    uint8_t               tx_max_retries;
    uint16_t              tx_wire_len;
    uint32_t              tx_sent_ms;
    uint8_t               tx_wire_buf[PD_PRL_MAX_WIRE_FRAME];

    bool                  ext_tx_active;
    bool                  ext_tx_send_pending;
    fastchg_ordered_set_t ext_tx_sop;
    uint8_t               ext_tx_type;
    uint8_t               ext_tx_chunk_idx;
    uint16_t              ext_tx_total_len;
    uint32_t              ext_tx_timer_ms;

    bool                  ext_rx_active;
    bool                  ext_rx_req_pending;
    fastchg_ordered_set_t ext_rx_sop;
    uint8_t               ext_rx_type;
    uint8_t               ext_rx_expected_chunk;
    uint16_t              ext_rx_expected_len;
    uint16_t              ext_rx_offset;
    uint32_t              ext_rx_timer_ms;

    uint8_t               ext_buf[FASTCHG_PD_EXT_MAX_LEN];
} pd_prl_t;

void pd_prl_init(pd_prl_t *prl, fastchg_role_t pwr_role, fastchg_data_role_t data_role);
void pd_prl_reset_counters(pd_prl_t *prl);
void pd_prl_set_roles(pd_prl_t *prl, fastchg_role_t pwr_role,
                      fastchg_data_role_t data_role, uint8_t spec_rev);

fastchg_status_t pd_prl_send_ctrl(pd_prl_t *prl, const fastchg_hal_t *hal,
                                  fastchg_ordered_set_t sop, uint8_t ctrl_type,
                                  uint32_t now_ms);

fastchg_status_t pd_prl_send_data(pd_prl_t *prl, const fastchg_hal_t *hal,
                                  fastchg_ordered_set_t sop, uint8_t data_type,
                                  const uint32_t *dos, uint8_t ndo,
                                  uint32_t now_ms);

fastchg_status_t pd_prl_send_ext_inplace(pd_prl_t *prl, const fastchg_hal_t *hal,
                                         fastchg_ordered_set_t sop, uint8_t ext_type,
                                         const uint8_t *payload, uint16_t payload_len,
                                         uint32_t now_ms);

bool pd_prl_on_rx_frame(pd_prl_t *prl, const fastchg_hal_t *hal,
                        fastchg_ordered_set_t sop,
                        const uint8_t *raw, uint16_t raw_len, bool has_crc,
                        uint32_t now_ms, pd_rx_msg_t *out_msg);

uint32_t pd_prl_tick(pd_prl_t *prl, const fastchg_hal_t *hal,
                     uint32_t now_ms, bool *out_tx_failed);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_PD_PRL_H */
