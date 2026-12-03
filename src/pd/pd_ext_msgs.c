/**
 * @file pd_ext_msgs.c
 * @brief USB-PD 3.0 - 3.3 Extended Messages & SVDM 1.0/2.0/2.1 Handler:
 *        - Clean `FASTCHG_PROFILE_MINIMAL` compilation (`PD_SVDM=0 && PD_EXT_MSGS=0`)
 *        - Role-accurate SVDM 2.1 `Discover Identity` (`Connector Type = 10b`
 *          Type-C Receptacle, `DFP VDO v1.2` on DFP, `UFP VDO v1.3` on UFP)
 *        - Compliant `PD_SVDM_CMDT_NAK` when `local_svid_count == 0` (PD R3.2 Sec 6.4.4.3.2)
 *        - Deferred SVDM ACK/NAK queue (`pd_ext_step`) respecting multi-chunk exclusion.
 */
#include "fastchg/pd_ext_msgs.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

#if FASTCHG_ENABLE_PD

void pd_ext_init(pd_ext_ctx_t *ext, uint16_t vid, uint16_t pid, uint8_t pdp_watts)
{
    if (ext == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*ext); ++i) {
        ((uint8_t *)ext)[i] = 0u;
    }
    ext->local_id.vid           = vid;
    ext->local_id.pid           = pid;
    ext->local_id.fw_ver        = 1u;
    ext->local_id.hw_ver        = 1u;
    ext->local_id.pdp_watts     = pdp_watts;
    ext->local_id.mfr_string[0] = 'S';
    ext->local_id.mfr_string[1] = 'T';
    ext->local_id.mfr_string[2] = 'M';
    ext->local_id.mfr_string[3] = '3';
    ext->local_id.mfr_string[4] = '2';
    ext->local_id.mfr_string[5] = '\0';
}

fastchg_status_t pd_ext_send_alert(pd_prl_t *prl, const fastchg_hal_t *hal,
                                   uint32_t ado_type_and_ext, uint8_t fixed_bats,
                                   uint8_t hot_swap_bats, uint32_t now_ms)
{
    uint32_t ado;
    if (prl == NULL || hal == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    ado = ado_type_and_ext & 0xFE00000FUL;
    if ((ado & 0x80000000UL) == 0u) {
        ado &= ~0x0000000FUL;
    }
    if (prl->pwr_role == FASTCHG_ROLE_SNK) {
        ado &= ~PD_ADO_OCP_EVENT;
    }
    ado |= (((uint32_t)(fixed_bats & 0x0Fu)) << 20);
    ado |= (((uint32_t)(hot_swap_bats & 0x0Fu)) << 16);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_ALERT, &ado, 1u, now_ms);
}

fastchg_status_t pd_ext_send_status(pd_prl_t *prl, const fastchg_hal_t *hal,
                                    int16_t temp_deci_c, uint8_t pwr_flags,
                                    uint32_t now_ms)
{
    uint8_t sdb[7] = {0};
    int32_t tc = (int32_t)temp_deci_c / 10;
    if (tc < 0)   { tc = 0;   }
    if (tc > 250) { tc = 250; }
    sdb[0] = (uint8_t)tc;
    sdb[1] = pwr_flags;
    sdb[4] = (tc >= 85) ? 0x06u : (tc >= 65) ? 0x04u : 0x02u;
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_STATUS,
                                   sdb, sizeof(sdb), now_ms);
}

fastchg_status_t pd_ext_send_pps_status(pd_prl_t *prl, const fastchg_hal_t *hal,
                                        uint32_t vbus_mv, int32_t ibus_ma,
                                        bool ptf_limited, bool omf_cc_mode,
                                        uint32_t now_ms)
{
    uint8_t ppsdb[4];
    uint16_t omv = (uint16_t)(vbus_mv / 20u);
    uint8_t  oma = (ibus_ma > 0) ? (uint8_t)((uint32_t)ibus_ma / 50u) : 0u;
    fastchg_put_le16(&ppsdb[0], omv);
    ppsdb[2] = oma;
    ppsdb[3] = (uint8_t)(((ptf_limited ? 0x02u : 0x01u) << 1) | (omf_cc_mode ? 0x08u : 0x00u));
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_PPS_STATUS,
                                   ppsdb, sizeof(ppsdb), now_ms);
}

fastchg_status_t pd_ext_send_source_cap_ext(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                            const fastchg_hal_t *hal, uint32_t now_ms)
{
    uint8_t scedb[25] = {0};
    if (ext == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    fastchg_put_le16(&scedb[0], ext->local_id.vid);
    fastchg_put_le16(&scedb[2], ext->local_id.pid);
    fastchg_put_le32(&scedb[4], ext->local_id.xid);
    scedb[8]  = ext->local_id.fw_ver;
    scedb[9]  = ext->local_id.hw_ver;
    scedb[23] = (ext->local_id.pdp_watts > 100u) ? 100u : ext->local_id.pdp_watts;
    scedb[24] = (ext->local_id.pdp_watts > 100u) ? ext->local_id.pdp_watts : 0u;
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_SOURCE_CAP_EXT,
                                   scedb, sizeof(scedb), now_ms);
}

fastchg_status_t pd_ext_send_sink_cap_ext(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                          const fastchg_hal_t *hal, uint32_t now_ms)
{
    uint8_t skedb[24] = {0};
    uint8_t spr_pdp;
    if (ext == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    spr_pdp = (ext->local_id.pdp_watts > 100u) ? 100u : ext->local_id.pdp_watts;
    fastchg_put_le16(&skedb[0], ext->local_id.vid);
    fastchg_put_le16(&skedb[2], ext->local_id.pid);
    fastchg_put_le32(&skedb[4], ext->local_id.xid);
    skedb[8]  = ext->local_id.fw_ver;
    skedb[9]  = ext->local_id.hw_ver;
    skedb[21] = spr_pdp;
    skedb[22] = spr_pdp;
    skedb[23] = spr_pdp;
    return pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_SINK_CAP_EXT,
                                   skedb, sizeof(skedb), now_ms);
}

fastchg_status_t pd_ext_send_revision(pd_prl_t *prl, const fastchg_hal_t *hal,
                                      uint32_t now_ms)
{
    uint32_t rmdo = (3UL << 28) | (2UL << 24) | (1UL << 20) | (0UL << 16);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_REVISION, &rmdo, 1u, now_ms);
}

fastchg_status_t pd_ext_send_source_info(pd_prl_t *prl, const pd_ext_ctx_t *ext,
                                         const fastchg_hal_t *hal, bool is_managed,
                                         uint8_t reported_pdp_w, uint32_t now_ms)
{
    uint8_t max_pdp = (ext != NULL) ? ext->local_id.pdp_watts : reported_pdp_w;
    uint32_t sido = ((is_managed ? 1UL : 0UL) << 31) |
                    (((uint32_t)max_pdp & 0xFFUL) << 16) |
                    (((uint32_t)reported_pdp_w & 0xFFUL) << 8) |
                    ((uint32_t)reported_pdp_w & 0xFFUL);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_SOURCE_INFO, &sido, 1u, now_ms);
}

static void svdm_select_ver(const pd_prl_t *prl, uint8_t *out_maj, uint8_t *out_min)
{
    if (prl != NULL && prl->spec_rev < PD_SPEC_REV_3_0) {
        *out_maj = PD_SVDM_VER_MAJ_1_0;
        *out_min = PD_SVDM_VER_MIN_0;
    } else {
        *out_maj = PD_SVDM_VER_MAJ_2_X;
        *out_min = PD_SVDM_VER_MIN_1;
    }
}

fastchg_status_t pd_svdm_discover_cable(pd_prl_t *prl, const fastchg_hal_t *hal,
                                        uint32_t now_ms)
{
    uint8_t vmaj, vmin;
    uint32_t vdm;
    svdm_select_ver(prl, &vmaj, &vmin);
    vdm = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, vmaj, vmin, 0u, PD_SVDM_CMDT_REQ, PD_SVDM_CMD_DISC_ID);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP_PRIME, PD_DATA_VENDOR_DEFINED, &vdm, 1u, now_ms);
}

fastchg_status_t pd_svdm_discover_peer_id(pd_prl_t *prl, const fastchg_hal_t *hal,
                                          uint32_t now_ms)
{
    uint8_t vmaj, vmin;
    uint32_t vdm;
    svdm_select_ver(prl, &vmaj, &vmin);
    vdm = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, vmaj, vmin, 0u, PD_SVDM_CMDT_REQ, PD_SVDM_CMD_DISC_ID);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_VENDOR_DEFINED, &vdm, 1u, now_ms);
}

fastchg_status_t pd_svdm_discover_peer_svids(pd_prl_t *prl, const fastchg_hal_t *hal,
                                            uint32_t now_ms)
{
    uint8_t vmaj, vmin;
    uint32_t vdm;
    svdm_select_ver(prl, &vmaj, &vmin);
    vdm = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, vmaj, vmin, 0u, PD_SVDM_CMDT_REQ, PD_SVDM_CMD_DISC_SVIDS);
    return pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_VENDOR_DEFINED, &vdm, 1u, now_ms);
}

#if FASTCHG_ENABLE_PD_SVDM

static void svdm_send_or_queue(pd_ext_ctx_t *ext, pd_prl_t *prl,
                               const fastchg_hal_t *hal,
                               const uint32_t *vdos, uint8_t ndo,
                               uint32_t now_ms)
{
    fastchg_status_t st = pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP,
                                           PD_DATA_VENDOR_DEFINED, vdos, ndo, now_ms);
    if (st == FASTCHG_ERR_BUSY && ext != NULL && ndo > 0u && ndo <= 5u) {
        for (uint8_t i = 0u; i < ndo; ++i) {
            ext->pending_svdm_vdos[i] = vdos[i];
        }
        ext->pending_svdm_ndo = ndo;
        ext->pending_svdm_tx  = true;
    }
}

static void parse_emarker_cable_ack(const pd_rx_msg_t *msg, fastchg_cable_info_t *cable)
{
    uint32_t id_hdr, cable_vdo;
    uint8_t prod_type, vbus_cap, cur_cap;

    if (cable == NULL || msg->ndo < 5u) {
        return;
    }
    id_hdr    = msg->dos[1];
    prod_type = (uint8_t)((id_hdr >> 27) & 0x07u);
    if (prod_type != 3u && prod_type != 4u) {
        return;
    }
    if (prod_type == 4u && msg->ndo < 6u) {
        return;
    }
    cable_vdo = msg->dos[4];
    cur_cap   = (uint8_t)((cable_vdo >> 5) & 0x03u);
    vbus_cap  = (uint8_t)((cable_vdo >> 9) & 0x03u);

    cable->present      = true;
    cable->vendor_id    = (uint16_t)(id_hdr & 0xFFFFu);
    cable->active_cable = (prod_type == 4u);
    cable->max_ibus_ma  = (cur_cap == 2u) ? 5000u : 3000u;
    switch (vbus_cap) {
    case 3u: cable->max_vbus_mv = 50000u; cable->epr_capable = (cable->max_ibus_ma >= 5000u); break;
    case 2u: cable->max_vbus_mv = 40000u; cable->epr_capable = false; break;
    case 1u: cable->max_vbus_mv = 30000u; cable->epr_capable = false; break;
    default: cable->max_vbus_mv = 20000u; cable->epr_capable = false; break;
    }
}

static bool handle_svdm_rx(pd_ext_ctx_t *ext, pd_prl_t *prl, const fastchg_hal_t *hal,
                           const pd_rx_msg_t *msg, fastchg_cable_info_t *cable,
                           uint32_t now_ms)
{
    uint32_t vdm_hdr = msg->dos[0];
    uint16_t svid    = (uint16_t)(vdm_hdr >> 16);
    uint8_t  cmdt    = (uint8_t)((vdm_hdr >> 6) & 0x03u);
    uint8_t  cmd     = (uint8_t)(vdm_hdr & 0x1Fu);
    uint8_t  rx_maj  = (uint8_t)((vdm_hdr >> 13) & 0x03u);
    uint8_t  rx_min  = (uint8_t)((vdm_hdr >> 11) & 0x03u);
    uint8_t  rep_maj, rep_min;

    if ((vdm_hdr & PD_VDM_STRUCTURED) == 0u) {
        return false;
    }

    if (prl->spec_rev < PD_SPEC_REV_3_0 || rx_maj == PD_SVDM_VER_MAJ_1_0) {
        rep_maj = PD_SVDM_VER_MAJ_1_0;
        rep_min = PD_SVDM_VER_MIN_0;
    } else {
        rep_maj = PD_SVDM_VER_MAJ_2_X;
        rep_min = (rx_min >= PD_SVDM_VER_MIN_1) ? PD_SVDM_VER_MIN_1 : PD_SVDM_VER_MIN_0;
    }

    if (cmdt == PD_SVDM_CMDT_ACK) {
        if (msg->sop == FASTCHG_ORD_SOP_PRIME && svid == PD_SVID_PD_SID && cmd == PD_SVDM_CMD_DISC_ID) {
            parse_emarker_cable_ack(msg, cable);
            return true;
        }
        if (msg->sop == FASTCHG_ORD_SOP && svid == PD_SVID_PD_SID && cmd == PD_SVDM_CMD_DISC_ID && msg->ndo >= 4u) {
            ext->peer_vid      = (uint16_t)(msg->dos[1] & 0xFFFFu);
            ext->peer_xid      = msg->dos[2];
            ext->peer_id_valid = true;
            return true;
        }
        if (msg->sop == FASTCHG_ORD_SOP && svid == PD_SVID_PD_SID && cmd == PD_SVDM_CMD_DISC_SVIDS) {
            ext->peer_svid_count = 0u;
            for (uint8_t i = 1u; i < msg->ndo && ext->peer_svid_count < 8u; ++i) {
                uint16_t hi = (uint16_t)(msg->dos[i] >> 16);
                uint16_t lo = (uint16_t)(msg->dos[i] & 0xFFFFu);
                if (hi == 0u) { break; }
                ext->peer_svids[ext->peer_svid_count++] = hi;
                if (lo == 0u || ext->peer_svid_count >= 8u) { break; }
                ext->peer_svids[ext->peer_svid_count++] = lo;
            }
            return true;
        }
        return true;
    }

    if (cmdt != PD_SVDM_CMDT_REQ || cmd == PD_SVDM_CMD_ATTENTION || msg->sop != FASTCHG_ORD_SOP) {
        return true;
    }

    if (svid == PD_SVID_PD_SID && cmd == PD_SVDM_CMD_DISC_ID) {
        uint32_t resp[5] = {0};
        uint8_t ndo = 4u;
        /* SVDM 2.x ID Header VDO B22:21 Connector Type = 10b (USB Type-C Receptacle) */
        uint32_t conn_rcpt = (rep_maj >= PD_SVDM_VER_MAJ_2_X) ? (2UL << 21) : 0UL;
        resp[0] = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, rep_maj, rep_min, 0u, PD_SVDM_CMDT_ACK, PD_SVDM_CMD_DISC_ID);
        if (prl->data_role == FASTCHG_DATA_DFP) {
            /* Power Brick DFP (bits 25:23 = 011b in SVDM 2.x, DFP VDO v1.2/v1.1 in VDO5) */
            resp[1] = ((rep_maj >= PD_SVDM_VER_MAJ_2_X) ? (3UL << 23) : 0UL) |
                      conn_rcpt | (uint32_t)ext->local_id.vid;
            resp[2] = ext->local_id.xid;
            resp[3] = ((uint32_t)ext->local_id.pid << 16) | 0x0100UL;
            if (rep_maj >= PD_SVDM_VER_MAJ_2_X) {
                uint32_t dfp_ver = (rep_min >= PD_SVDM_VER_MIN_1) ? (2UL << 29) : (1UL << 29);
                resp[4] = dfp_ver | (1UL << 24) | (2UL << 22) | 0x01UL;
                ndo = 5u;
            }
        } else {
            /* PDUSB Peripheral UFP (bits 29:27 = 010b, UFP VDO v1.3 in VDO5 for SVDM 2.x) */
            resp[1] = (1UL << 30) | (2UL << 27) | conn_rcpt | (uint32_t)ext->local_id.vid;
            resp[2] = ext->local_id.xid;
            resp[3] = ((uint32_t)ext->local_id.pid << 16) | 0x0100UL;
            if (rep_maj >= PD_SVDM_VER_MAJ_2_X) {
                resp[4] = (3UL << 29) | (1UL << 24) | (2UL << 22);
                ndo = 5u;
            }
        }
        svdm_send_or_queue(ext, prl, hal, resp, ndo, now_ms);
        return true;
    }

    if (svid == PD_SVID_PD_SID && cmd == PD_SVDM_CMD_DISC_SVIDS) {
        uint8_t cnt = (ext->local_svid_count > 6u) ? 6u : ext->local_svid_count;
        if (cnt == 0u) {
            /* USB-PD R3.2 Sec 6.4.4.3.2: Responder with zero SVIDs MUST return NAK */
            uint32_t nak = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, rep_maj, rep_min, 0u,
                                            PD_SVDM_CMDT_NAK, PD_SVDM_CMD_DISC_SVIDS);
            svdm_send_or_queue(ext, prl, hal, &nak, 1u, now_ms);
            return true;
        }
        {
            uint32_t resp[5] = {0};
            uint8_t ndo = (uint8_t)(1u + ((cnt + 2u) / 2u));
            if (ndo > 5u) { ndo = 5u; }
            resp[0] = PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, rep_maj, rep_min, 0u,
                                       PD_SVDM_CMDT_ACK, PD_SVDM_CMD_DISC_SVIDS);
            for (uint8_t i = 0u; i < cnt; ++i) {
                uint8_t word_idx = (uint8_t)(1u + (i / 2u));
                if ((i & 1u) == 0u) {
                    resp[word_idx] |= ((uint32_t)ext->local_svids[i] << 16);
                } else {
                    resp[word_idx] |= (uint32_t)ext->local_svids[i];
                }
            }
            svdm_send_or_queue(ext, prl, hal, resp, ndo, now_ms);
            return true;
        }
    }

    {
        uint32_t nak = PD_MAKE_SVDM_HDR(svid, rep_maj, rep_min,
                                        (uint8_t)((vdm_hdr >> 8) & 0x07u),
                                        PD_SVDM_CMDT_NAK, cmd);
        svdm_send_or_queue(ext, prl, hal, &nak, 1u, now_ms);
    }
    return true;
}

#endif /* FASTCHG_ENABLE_PD_SVDM */

bool pd_ext_handle_rx(pd_ext_ctx_t *ext, pd_prl_t *prl, const fastchg_hal_t *hal,
                      const pd_rx_msg_t *msg, fastchg_cable_info_t *cable,
                      int16_t local_temp_deci_c, uint32_t local_vbus_mv,
                      int32_t local_ibus_ma, uint32_t now_ms)
{
    uint8_t msg_type;

    if (ext == NULL || prl == NULL || msg == NULL) {
        return false;
    }
    msg_type = PD_HDR_GET_TYPE(msg->hdr);

#if FASTCHG_ENABLE_PD_SVDM
    if (!msg->is_ext && msg->ndo > 0u && msg_type == PD_DATA_VENDOR_DEFINED) {
        return handle_svdm_rx(ext, prl, hal, msg, cable, now_ms);
    }
#else
    FASTCHG_UNUSED(cable);
#endif

#if FASTCHG_ENABLE_PD_EXT_MSGS
    if (!msg->is_ext && msg->ndo == 0u) {
        switch (msg_type) {
        case PD_CTRL_GET_SOURCE_CAP_EXT:
            (void)pd_ext_send_source_cap_ext(prl, ext, hal, now_ms);
            return true;
        case PD_CTRL_GET_SINK_CAP_EXT:
            (void)pd_ext_send_sink_cap_ext(prl, ext, hal, now_ms);
            return true;
        case PD_CTRL_GET_STATUS:
            (void)pd_ext_send_status(prl, hal, local_temp_deci_c, 0x02u, now_ms);
            return true;
        case PD_CTRL_GET_PPS_STATUS:
            (void)pd_ext_send_pps_status(prl, hal, local_vbus_mv, local_ibus_ma,
                                         local_temp_deci_c >= 650, false, now_ms);
            return true;
        case PD_CTRL_GET_COUNTRY_CODES: {
            uint8_t ccdb[4] = { 1u, 0u, 'C', 'N' };
            (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_COUNTRY_CODES,
                                          ccdb, sizeof(ccdb), now_ms);
            return true;
        }
        case PD_CTRL_GET_SOURCE_INFO:
            (void)pd_ext_send_source_info(prl, ext, hal, true, ext->local_id.pdp_watts, now_ms);
            return true;
        case PD_CTRL_GET_REVISION:
            (void)pd_ext_send_revision(prl, hal, now_ms);
            return true;
        default:
            return false;
        }
    }

    if (!msg->is_ext && msg->ndo > 0u) {
        switch (msg_type) {
        case PD_DATA_ALERT:
            ext->last_peer_ado = msg->dos[0];
            (void)pd_prl_send_ctrl(prl, hal, FASTCHG_ORD_SOP, PD_CTRL_GET_STATUS, now_ms);
            return true;
        case PD_DATA_BATTERY_STATUS:
            ext->peer_bat[0].present  = ((msg->dos[0] & (1UL << 9)) != 0u);
            ext->peer_bat[0].soc_pc10 = (uint16_t)(msg->dos[0] >> 16);
            return true;
        case PD_DATA_GET_COUNTRY_INFO: {
            uint8_t cidb[6] = {0};
            cidb[0] = (uint8_t)((msg->dos[0] >> 24) & 0xFFu);
            cidb[1] = (uint8_t)((msg->dos[0] >> 16) & 0xFFu);
            cidb[4] = 0x01u;
            (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_COUNTRY_INFO,
                                          cidb, sizeof(cidb), now_ms);
            return true;
        }
        case PD_DATA_SOURCE_INFO:
            ext->peer_sido = msg->dos[0];
            return true;
        case PD_DATA_REVISION:
            ext->peer_rmdo = msg->dos[0];
            return true;
        default:
            return false;
        }
    }

    if (msg->is_ext) {
        switch (msg_type) {
        case PD_EXT_STATUS:
            if (msg->ext_len >= 5u && msg->ext_data != NULL) {
                ext->peer_internal_temp_c = msg->ext_data[0];
                ext->peer_temp_status     = msg->ext_data[4];
            }
            return true;
        case PD_EXT_PPS_STATUS:
            if (msg->ext_len >= 4u && msg->ext_data != NULL) {
                ext->peer_pps_mv    = (uint16_t)(fastchg_get_le16(&msg->ext_data[0]) * 20u);
                ext->peer_pps_ma    = (uint16_t)((uint16_t)msg->ext_data[2] * 50u);
                ext->peer_pps_flags = msg->ext_data[3];
            }
            return true;
        case PD_EXT_GET_BATTERY_CAP:
            if (msg->ext_len >= 1u && msg->ext_data != NULL) {
                uint8_t slot = msg->ext_data[0];
                uint8_t bcdb[9] = {0};
                fastchg_put_le16(&bcdb[0], ext->local_id.vid);
                fastchg_put_le16(&bcdb[2], ext->local_id.pid);
                if (slot < PD_MAX_BAT_SLOTS && ext->local_bat[slot].present) {
                    fastchg_put_le16(&bcdb[4], ext->local_bat[slot].design_cap_wh10);
                    fastchg_put_le16(&bcdb[6], ext->local_bat[slot].last_full_wh10);
                } else {
                    fastchg_put_le16(&bcdb[4], 0xFFFFu);
                    fastchg_put_le16(&bcdb[6], 0xFFFFu);
                    bcdb[8] = 0x01u;
                }
                (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_BATTERY_CAP,
                                              bcdb, sizeof(bcdb), now_ms);
            }
            return true;
        case PD_EXT_GET_BATTERY_STATUS:
            if (msg->ext_len >= 1u && msg->ext_data != NULL) {
                uint8_t slot = msg->ext_data[0];
                uint32_t bsdo;
                if (slot < PD_MAX_BAT_SLOTS && ext->local_bat[slot].present) {
                    bsdo = ((uint32_t)ext->local_bat[slot].soc_pc10 << 16) |
                           (1UL << 9) |
                           (((uint32_t)ext->local_bat[slot].charging_state & 0x03UL) << 10);
                } else {
                    bsdo = 0xFFFF0100UL;
                }
                (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_BATTERY_STATUS,
                                       &bsdo, 1u, now_ms);
            }
            return true;
        case PD_EXT_BATTERY_CAP:
            if (msg->ext_len >= 9u && msg->ext_data != NULL && (msg->ext_data[8] & 0x01u) == 0u) {
                ext->peer_bat[0].present         = true;
                ext->peer_bat[0].design_cap_wh10 = fastchg_get_le16(&msg->ext_data[4]);
                ext->peer_bat[0].last_full_wh10  = fastchg_get_le16(&msg->ext_data[6]);
            }
            return true;
        case PD_EXT_GET_MFR_INFO: {
            uint8_t midb[28] = {0};
            uint16_t slen = 0u;
            fastchg_put_le16(&midb[0], ext->local_id.vid);
            fastchg_put_le16(&midb[2], ext->local_id.pid);
            while (slen < 23u && ext->local_id.mfr_string[slen] != '\0') {
                midb[4u + slen] = (uint8_t)ext->local_id.mfr_string[slen];
                ++slen;
            }
            midb[4u + slen] = '\0';
            (void)pd_prl_send_ext_inplace(prl, hal, FASTCHG_ORD_SOP, PD_EXT_MFR_INFO,
                                          midb, (uint16_t)(5u + slen), now_ms);
            return true;
        }
        case PD_EXT_SOURCE_CAP_EXT:
        case PD_EXT_SINK_CAP_EXT:
        case PD_EXT_MFR_INFO:
        case PD_EXT_COUNTRY_INFO:
        case PD_EXT_COUNTRY_CODES:
            return true;
        default:
            return false;
        }
    }
#else
    FASTCHG_UNUSED(local_temp_deci_c);
    FASTCHG_UNUSED(local_vbus_mv);
    FASTCHG_UNUSED(local_ibus_ma);
    FASTCHG_UNUSED(now_ms);
#endif

    FASTCHG_UNUSED(hal);
    FASTCHG_UNUSED(msg_type);
    return false;
}

uint32_t pd_ext_step(pd_ext_ctx_t *ext, pd_prl_t *prl, const fastchg_hal_t *hal,
                     uint32_t now_ms)
{
    if (ext == NULL || prl == NULL || !ext->pending_svdm_tx) {
        FASTCHG_UNUSED(hal);
        FASTCHG_UNUSED(now_ms);
        return FASTCHG_WAIT_FOREVER_MS;
    }
    if (!prl->tx_awaiting_gcrc && !prl->ext_tx_active && !prl->ext_rx_active) {
        ext->pending_svdm_tx = false;
        (void)pd_prl_send_data(prl, hal, FASTCHG_ORD_SOP, PD_DATA_VENDOR_DEFINED,
                               ext->pending_svdm_vdos, ext->pending_svdm_ndo, now_ms);
        return PD_T_RETRY_TIMEOUT_MS;
    }
    return 2u;
}

#else
typedef int fastchg_pd_ext_disabled_tu;
#endif /* FASTCHG_ENABLE_PD */
