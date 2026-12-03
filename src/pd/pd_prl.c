/**
 * @file pd_prl.c
 * @brief USB-PD Protocol Layer: deferred chunk/request transmission in
 *        `pd_prl_tick`, strict multi-chunk AMS non-interleaving guard
 *        (USB-PD R3.2 Sec 6.12.2.1.2), Soft_Reset TX preemption & RX cleanup,
 *        >26B unchunked extended RX support, and `chunk_num < 10` bounds.
 */
#include "fastchg/pd_prl.h"
#include "fastchg/crc.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_PD

static uint8_t sop_to_idx(fastchg_ordered_set_t sop)
{
    if (sop == FASTCHG_ORD_SOP_PRIME)  { return 1u; }
    if (sop == FASTCHG_ORD_SOP_DPRIME) { return 2u; }
    return 0u;
}

void pd_prl_reset_counters(pd_prl_t *prl)
{
    if (prl == NULL) {
        return;
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        prl->tx_msg_id[i]  = 0u;
        prl->rx_last_id[i] = -1;
    }
    prl->tx_awaiting_gcrc    = false;
    prl->tx_retry_cnt        = 0u;
    prl->ext_tx_active       = false;
    prl->ext_tx_send_pending = false;
    prl->ext_rx_active       = false;
    prl->ext_rx_req_pending  = false;
}

void pd_prl_init(pd_prl_t *prl, fastchg_role_t pwr_role, fastchg_data_role_t data_role)
{
    if (prl == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*prl); ++i) {
        ((uint8_t *)prl)[i] = 0u;
    }
    prl->pwr_role       = pwr_role;
    prl->data_role      = data_role;
    prl->spec_rev       = PD_SPEC_REV_3_0;
    prl->tx_max_retries = PD_N_RETRY_COUNT_PD3;
    pd_prl_reset_counters(prl);
}

void pd_prl_set_roles(pd_prl_t *prl, fastchg_role_t pwr_role,
                      fastchg_data_role_t data_role, uint8_t spec_rev)
{
    if (prl == NULL) {
        return;
    }
    prl->pwr_role       = pwr_role;
    prl->data_role      = data_role;
    prl->spec_rev       = spec_rev;
    prl->tx_max_retries = (spec_rev >= PD_SPEC_REV_3_0)
                        ? PD_N_RETRY_COUNT_PD3
                        : PD_N_RETRY_COUNT_PD2;
}

static fastchg_status_t prl_transmit_wire(pd_prl_t *prl, const fastchg_hal_t *hal,
                                          fastchg_ordered_set_t sop,
                                          uint16_t body_len, uint32_t now_ms)
{
    uint32_t crc;
    if (hal == NULL || hal->pd_phy_send == NULL) {
        return FASTCHG_ERR_UNSUPPORTED;
    }
    crc = fastchg_crc32_pd(hal, prl->tx_wire_buf, body_len);
    fastchg_put_le32(&prl->tx_wire_buf[body_len], crc);
    prl->tx_wire_len      = (uint16_t)(body_len + 4u);
    prl->tx_sop           = sop;
    prl->tx_retry_cnt     = 0u;
    prl->tx_sent_ms       = now_ms;
    prl->tx_awaiting_gcrc = true;
    return hal->pd_phy_send(hal->user_ctx, sop, prl->tx_wire_buf, prl->tx_wire_len);
}

static void prl_send_goodcrc(const pd_prl_t *prl, const fastchg_hal_t *hal,
                             fastchg_ordered_set_t sop, uint8_t rx_msg_id)
{
    uint8_t gcrc_buf[6];
    uint16_t hdr;
    uint32_t crc;
    bool pwr_src  = (sop == FASTCHG_ORD_SOP) ? (prl->pwr_role == FASTCHG_ROLE_SRC) : false;
    bool data_dfp = (sop == FASTCHG_ORD_SOP) ? (prl->data_role == FASTCHG_DATA_DFP) : false;

    if (hal == NULL || hal->pd_phy_send == NULL) {
        return;
    }
    hdr = PD_MAKE_HDR(PD_CTRL_GOOD_CRC, pwr_src, data_dfp,
                      prl->spec_rev, rx_msg_id, 0u, false);
    fastchg_put_le16(gcrc_buf, hdr);
    crc = fastchg_crc32_pd(hal, gcrc_buf, 2u);
    fastchg_put_le32(&gcrc_buf[2], crc);
    (void)hal->pd_phy_send(hal->user_ctx, sop, gcrc_buf, 6u);
}

fastchg_status_t pd_prl_send_ctrl(pd_prl_t *prl, const fastchg_hal_t *hal,
                                  fastchg_ordered_set_t sop, uint8_t ctrl_type,
                                  uint32_t now_ms)
{
    uint8_t idx;
    uint16_t hdr;
    bool pwr_src, data_dfp;

    if (prl == NULL || hal == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    if (ctrl_type == PD_CTRL_SOFT_RESET) {
        idx = sop_to_idx(sop);
        prl->tx_msg_id[idx]      = 0u;
        prl->rx_last_id[idx]     = -1;
        prl->tx_awaiting_gcrc    = false;
        prl->tx_retry_cnt        = 0u;
        prl->ext_tx_active       = false;
        prl->ext_tx_send_pending = false;
        prl->ext_rx_active       = false;
        prl->ext_rx_req_pending  = false;
    } else if (prl->tx_awaiting_gcrc || prl->ext_tx_active || prl->ext_rx_active) {
        return FASTCHG_ERR_BUSY;
    }
    idx      = sop_to_idx(sop);
    pwr_src  = (sop == FASTCHG_ORD_SOP) ? (prl->pwr_role == FASTCHG_ROLE_SRC) : false;
    data_dfp = (sop == FASTCHG_ORD_SOP) ? (prl->data_role == FASTCHG_DATA_DFP) : false;
    hdr      = PD_MAKE_HDR(ctrl_type, pwr_src, data_dfp, prl->spec_rev,
                           prl->tx_msg_id[idx], 0u, false);
    fastchg_put_le16(prl->tx_wire_buf, hdr);
    return prl_transmit_wire(prl, hal, sop, 2u, now_ms);
}

fastchg_status_t pd_prl_send_data(pd_prl_t *prl, const fastchg_hal_t *hal,
                                  fastchg_ordered_set_t sop, uint8_t data_type,
                                  const uint32_t *dos, uint8_t ndo,
                                  uint32_t now_ms)
{
    uint8_t idx;
    uint16_t hdr;
    bool pwr_src, data_dfp;

    if (prl == NULL || hal == NULL || dos == NULL || ndo == 0u || ndo > 7u) {
        return FASTCHG_ERR_PARAM;
    }
    if (prl->tx_awaiting_gcrc || prl->ext_tx_active || prl->ext_rx_active) {
        return FASTCHG_ERR_BUSY;
    }
    idx      = sop_to_idx(sop);
    pwr_src  = (sop == FASTCHG_ORD_SOP) ? (prl->pwr_role == FASTCHG_ROLE_SRC) : false;
    data_dfp = (sop == FASTCHG_ORD_SOP) ? (prl->data_role == FASTCHG_DATA_DFP) : false;
    hdr      = PD_MAKE_HDR(data_type, pwr_src, data_dfp, prl->spec_rev,
                           prl->tx_msg_id[idx], ndo, false);
    fastchg_put_le16(prl->tx_wire_buf, hdr);
    for (uint8_t i = 0u; i < ndo; ++i) {
        fastchg_put_le32(&prl->tx_wire_buf[2u + (uint16_t)i * 4u], dos[i]);
    }
    return prl_transmit_wire(prl, hal, sop, (uint16_t)(2u + (uint16_t)ndo * 4u), now_ms);
}

static fastchg_status_t prl_send_ext_chunk_frame(pd_prl_t *prl, const fastchg_hal_t *hal,
                                                 fastchg_ordered_set_t sop,
                                                 uint8_t ext_type, uint8_t chunk_num,
                                                 bool req_chunk, uint16_t total_data_size,
                                                 const uint8_t *chunk_ptr, uint8_t chunk_len,
                                                 uint32_t now_ms)
{
    uint8_t idx       = sop_to_idx(sop);
    bool pwr_src      = (sop == FASTCHG_ORD_SOP) ? (prl->pwr_role == FASTCHG_ROLE_SRC) : false;
    bool data_dfp     = (sop == FASTCHG_ORD_SOP) ? (prl->data_role == FASTCHG_DATA_DFP) : false;
    uint8_t raw_bytes = (uint8_t)(2u + chunk_len);
    uint8_t ndo       = (uint8_t)((raw_bytes + 3u) / 4u);
    uint16_t body_bytes, hdr, ext_hdr;

    if (ndo == 0u) {
        ndo = 1u;
    }
    body_bytes = (uint16_t)(ndo * 4u);
    hdr        = PD_MAKE_HDR(ext_type, pwr_src, data_dfp, PD_SPEC_REV_3_0,
                             prl->tx_msg_id[idx], ndo, true);
    ext_hdr    = PD_MAKE_EXT_HDR(true, chunk_num, req_chunk, total_data_size);

    fastchg_put_le16(&prl->tx_wire_buf[0], hdr);
    fastchg_put_le16(&prl->tx_wire_buf[2], ext_hdr);

    for (uint16_t i = 0u; i < body_bytes - 2u; ++i) {
        prl->tx_wire_buf[4u + i] = (i < chunk_len && chunk_ptr != NULL) ? chunk_ptr[i] : 0u;
    }
    return prl_transmit_wire(prl, hal, sop, (uint16_t)(2u + body_bytes), now_ms);
}

fastchg_status_t pd_prl_send_ext_inplace(pd_prl_t *prl, const fastchg_hal_t *hal,
                                         fastchg_ordered_set_t sop, uint8_t ext_type,
                                         const uint8_t *payload, uint16_t payload_len,
                                         uint32_t now_ms)
{
    if (prl == NULL || hal == NULL || payload_len > FASTCHG_PD_EXT_MAX_LEN ||
        (payload == NULL && payload_len > 0u)) {
        return FASTCHG_ERR_PARAM;
    }
    if (prl->tx_awaiting_gcrc || prl->ext_tx_active || prl->ext_rx_active) {
        return FASTCHG_ERR_BUSY;
    }

    if (payload_len <= PD_EXT_MAX_CHUNK_LEN) {
        return prl_send_ext_chunk_frame(prl, hal, sop, ext_type, 0u, false,
                                        payload_len, payload, (uint8_t)payload_len, now_ms);
    }

    if (payload != prl->ext_buf) {
        for (uint16_t i = 0u; i < payload_len; ++i) {
            prl->ext_buf[i] = payload[i];
        }
    }
    prl->ext_tx_active       = true;
    prl->ext_tx_send_pending = false;
    prl->ext_tx_sop          = sop;
    prl->ext_tx_type         = ext_type;
    prl->ext_tx_chunk_idx    = 0u;
    prl->ext_tx_total_len    = payload_len;
    prl->ext_tx_timer_ms     = now_ms;

    return prl_send_ext_chunk_frame(prl, hal, sop, ext_type, 0u, false,
                                    payload_len, prl->ext_buf, PD_EXT_MAX_CHUNK_LEN, now_ms);
}

bool pd_prl_on_rx_frame(pd_prl_t *prl, const fastchg_hal_t *hal,
                        fastchg_ordered_set_t sop,
                        const uint8_t *raw, uint16_t raw_len, bool has_crc,
                        uint32_t now_ms, pd_rx_msg_t *out_msg)
{
    uint16_t body_len, hdr;
    uint8_t msg_type, ndo, msg_id, idx;
    bool is_ext;

    if (prl == NULL || raw == NULL || out_msg == NULL) {
        return false;
    }
    if (has_crc) {
        uint32_t rx_crc, calc_crc;
        if (raw_len < 6u) {
            return false;
        }
        body_len = (uint16_t)(raw_len - 4u);
        rx_crc   = fastchg_get_le32(&raw[body_len]);
        calc_crc = fastchg_crc32_pd(hal, raw, body_len);
        if (rx_crc != calc_crc) {
            return false;
        }
    } else {
        if (raw_len < 2u) {
            return false;
        }
        body_len = raw_len;
    }

    hdr      = fastchg_get_le16(&raw[0]);
    msg_type = PD_HDR_GET_TYPE(hdr);
    ndo      = PD_HDR_GET_NDO(hdr);
    msg_id   = PD_HDR_GET_MSG_ID(hdr);
    is_ext   = PD_HDR_IS_EXT(hdr);
    idx      = sop_to_idx(sop);

    if (!is_ext && (uint16_t)(2u + (uint16_t)ndo * 4u) > body_len) {
        return false;
    }

    if (!is_ext && ndo == 0u && msg_type == PD_CTRL_GOOD_CRC) {
        if (prl->tx_awaiting_gcrc && sop == prl->tx_sop && msg_id == prl->tx_msg_id[idx]) {
            prl->tx_awaiting_gcrc = false;
            prl->tx_msg_id[idx]   = (uint8_t)((prl->tx_msg_id[idx] + 1u) & 0x07u);
            if (prl->ext_tx_active) {
                prl->ext_tx_timer_ms = now_ms;
            }
            if (prl->ext_rx_active) {
                prl->ext_rx_timer_ms = now_ms;
            }
        }
        return false;
    }

    prl_send_goodcrc(prl, hal, sop, msg_id);

    if (!is_ext && ndo == 0u && msg_type == PD_CTRL_SOFT_RESET) {
        prl->tx_msg_id[idx]      = 0u;
        prl->rx_last_id[idx]     = (int8_t)msg_id;
        prl->tx_awaiting_gcrc    = false;
        prl->tx_retry_cnt        = 0u;
        prl->ext_tx_active       = false;
        prl->ext_tx_send_pending = false;
        prl->ext_rx_active       = false;
        prl->ext_rx_req_pending  = false;
    } else {
        if (prl->rx_last_id[idx] == (int8_t)msg_id) {
            return false;
        }
        prl->rx_last_id[idx] = (int8_t)msg_id;
    }

    if (is_ext) {
        uint16_t ext_hdr, data_size;
        uint8_t chunk_num;
        bool chunked, req_chunk;

        if (body_len < 4u) {
            return false;
        }
        ext_hdr   = fastchg_get_le16(&raw[2]);
        chunked   = ((ext_hdr & PD_EXT_HDR_CHUNKED) != 0u);
        chunk_num = (uint8_t)((ext_hdr >> PD_EXT_HDR_CHUNK_NUM_SHIFT) & 0x0Fu);
        req_chunk = ((ext_hdr & PD_EXT_HDR_REQ_CHUNK) != 0u);
        data_size = (uint16_t)(ext_hdr & PD_EXT_HDR_DATA_SIZE_MASK);

        if (data_size > FASTCHG_PD_EXT_MAX_LEN) {
            prl->ext_rx_active = false;
            return false;
        }

        if (!chunked) {
            if (body_len < (uint16_t)(4u + data_size)) {
                return false;
            }
            out_msg->sop      = sop;
            out_msg->hdr      = hdr;
            out_msg->ext_hdr  = ext_hdr;
            out_msg->is_ext   = true;
            out_msg->ndo      = ndo;
            out_msg->ext_len  = data_size;
            out_msg->ext_data = &raw[4];
            return true;
        }

        if (ndo == 0u || (uint16_t)(2u + (uint16_t)ndo * 4u) > body_len) {
            return false;
        }

        if (req_chunk) {
            if (prl->ext_tx_active && msg_type == prl->ext_tx_type &&
                chunk_num == (uint8_t)(prl->ext_tx_chunk_idx + 1u)) {
                prl->ext_tx_chunk_idx    = chunk_num;
                prl->ext_tx_timer_ms     = now_ms;
                prl->ext_tx_send_pending = true;
            }
            return false;
        }

        if (chunk_num == 0u && data_size <= PD_EXT_MAX_CHUNK_LEN) {
            uint16_t avail = (uint16_t)((uint16_t)ndo * 4u - 2u);
            if (data_size > avail) {
                return false;
            }
            out_msg->sop      = sop;
            out_msg->hdr      = hdr;
            out_msg->ext_hdr  = ext_hdr;
            out_msg->is_ext   = true;
            out_msg->ndo      = ndo;
            out_msg->ext_len  = data_size;
            out_msg->ext_data = &raw[4];
            return true;
        }

        if (prl->ext_tx_active || chunk_num >= 10u) {
            return false;
        }
        if (chunk_num == 0u) {
            prl->ext_rx_active         = true;
            prl->ext_rx_req_pending    = false;
            prl->ext_rx_sop            = sop;
            prl->ext_rx_type           = msg_type;
            prl->ext_rx_expected_chunk = 0u;
            prl->ext_rx_expected_len   = data_size;
            prl->ext_rx_offset         = 0u;
        }
        if (!prl->ext_rx_active || msg_type != prl->ext_rx_type ||
            chunk_num != prl->ext_rx_expected_chunk ||
            data_size != prl->ext_rx_expected_len) {
            prl->ext_rx_active = false;
            return false;
        }
        {
            uint16_t avail    = (uint16_t)((uint16_t)ndo * 4u - 2u);
            uint16_t rem      = (uint16_t)(data_size - prl->ext_rx_offset);
            uint16_t copy_len = (rem < avail) ? rem : avail;
            if (copy_len > PD_EXT_MAX_CHUNK_LEN ||
                (uint16_t)(prl->ext_rx_offset + copy_len) > FASTCHG_PD_EXT_MAX_LEN) {
                prl->ext_rx_active = false;
                return false;
            }
            for (uint16_t i = 0u; i < copy_len; ++i) {
                prl->ext_buf[prl->ext_rx_offset + i] = raw[4u + i];
            }
            prl->ext_rx_offset = (uint16_t)(prl->ext_rx_offset + copy_len);
            prl->ext_rx_expected_chunk++;
            prl->ext_rx_timer_ms = now_ms;

            if (prl->ext_rx_offset >= prl->ext_rx_expected_len) {
                prl->ext_rx_active      = false;
                prl->ext_rx_req_pending = false;
                out_msg->sop            = sop;
                out_msg->hdr            = hdr;
                out_msg->ext_hdr        = ext_hdr;
                out_msg->is_ext         = true;
                out_msg->ndo            = ndo;
                out_msg->ext_len        = prl->ext_rx_expected_len;
                out_msg->ext_data       = prl->ext_buf;
                return true;
            }

            prl->ext_rx_req_pending = true;
            return false;
        }
    }

    out_msg->sop      = sop;
    out_msg->hdr      = hdr;
    out_msg->ext_hdr  = 0u;
    out_msg->is_ext   = false;
    out_msg->ndo      = ndo;
    out_msg->ext_len  = 0u;
    out_msg->ext_data = NULL;
    for (uint8_t i = 0u; i < ndo; ++i) {
        out_msg->dos[i] = fastchg_get_le32(&raw[2u + (uint16_t)i * 4u]);
    }
    return true;
}

uint32_t pd_prl_tick(pd_prl_t *prl, const fastchg_hal_t *hal,
                     uint32_t now_ms, bool *out_tx_failed)
{
    uint32_t next_ms = FASTCHG_WAIT_FOREVER_MS;
    if (out_tx_failed != NULL) {
        *out_tx_failed = false;
    }
    if (prl == NULL) {
        return next_ms;
    }

    if (prl->tx_awaiting_gcrc) {
        if (fastchg_time_elapsed(now_ms, prl->tx_sent_ms, PD_T_RETRY_TIMEOUT_MS)) {
            if (prl->tx_retry_cnt < prl->tx_max_retries) {
                prl->tx_retry_cnt++;
                prl->tx_sent_ms = now_ms;
                if (hal != NULL && hal->pd_phy_send != NULL) {
                    (void)hal->pd_phy_send(hal->user_ctx, prl->tx_sop,
                                           prl->tx_wire_buf, prl->tx_wire_len);
                }
                next_ms = PD_T_RETRY_TIMEOUT_MS;
            } else {
                uint8_t idx = sop_to_idx(prl->tx_sop);
                prl->tx_awaiting_gcrc    = false;
                prl->ext_tx_active       = false;
                prl->ext_tx_send_pending = false;
                prl->tx_msg_id[idx]      = (uint8_t)((prl->tx_msg_id[idx] + 1u) & 0x07u);
                if (out_tx_failed != NULL) {
                    *out_tx_failed = true;
                }
            }
        } else {
            next_ms = fastchg_time_remaining(now_ms, prl->tx_sent_ms, PD_T_RETRY_TIMEOUT_MS);
        }
    }

    if (!prl->tx_awaiting_gcrc) {
        if (prl->ext_tx_active && prl->ext_tx_send_pending) {
            uint16_t offset = (uint16_t)prl->ext_tx_chunk_idx * PD_EXT_MAX_CHUNK_LEN;
            prl->ext_tx_send_pending = false;
            if (offset < prl->ext_tx_total_len) {
                uint16_t rem = (uint16_t)(prl->ext_tx_total_len - offset);
                uint8_t clen = (rem > PD_EXT_MAX_CHUNK_LEN) ? PD_EXT_MAX_CHUNK_LEN : (uint8_t)rem;
                if ((uint16_t)(offset + clen) >= prl->ext_tx_total_len) {
                    prl->ext_tx_active = false;
                }
                (void)prl_send_ext_chunk_frame(prl, hal, prl->ext_tx_sop,
                                               prl->ext_tx_type, prl->ext_tx_chunk_idx, false,
                                               prl->ext_tx_total_len,
                                               &prl->ext_buf[offset], clen, now_ms);
                next_ms = fastchg_wakeup_min(next_ms, PD_T_RETRY_TIMEOUT_MS);
            } else {
                prl->ext_tx_active = false;
            }
        } else if (prl->ext_rx_active && prl->ext_rx_req_pending) {
            prl->ext_rx_req_pending = false;
            (void)prl_send_ext_chunk_frame(prl, hal, prl->ext_rx_sop, prl->ext_rx_type,
                                           prl->ext_rx_expected_chunk, true,
                                           0u, NULL, 0u, now_ms);
            next_ms = fastchg_wakeup_min(next_ms, PD_T_RETRY_TIMEOUT_MS);
        }
    }

    if (prl->ext_tx_active) {
        if (fastchg_time_elapsed(now_ms, prl->ext_tx_timer_ms, PD_T_CHUNK_SENDER_REQ_MS)) {
            prl->ext_tx_active       = false;
            prl->ext_tx_send_pending = false;
        } else {
            uint32_t rem = fastchg_time_remaining(now_ms, prl->ext_tx_timer_ms, PD_T_CHUNK_SENDER_REQ_MS);
            next_ms = fastchg_wakeup_min(next_ms, rem);
        }
    }

    if (prl->ext_rx_active) {
        if (fastchg_time_elapsed(now_ms, prl->ext_rx_timer_ms, PD_T_CHUNK_SENDER_RSP_MS)) {
            prl->ext_rx_active      = false;
            prl->ext_rx_req_pending = false;
        } else {
            uint32_t rem = fastchg_time_remaining(now_ms, prl->ext_rx_timer_ms, PD_T_CHUNK_SENDER_RSP_MS);
            next_ms = fastchg_wakeup_min(next_ms, rem);
        }
    }
    return next_ms;
}

#else
typedef int fastchg_pd_prl_disabled_tu;
#endif /* FASTCHG_ENABLE_PD */
