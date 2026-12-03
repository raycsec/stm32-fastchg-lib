/**
 * @file dpdm_engine.c
 * @brief Complete Bidirectional D+/D-, VBUS Current-Pulse & UFCS 1.0/2.0 Engine:
 *        - Full T/TAF 083-2022 UFCS transaction model with strict no-ACK-on-ACK/NCK
 *        - Safe UFCS Sink & Source `FASTCHG_LOCK_SHARED_5V` clamping (`<=5000mV / <=3000mA`
 *          with active VBUS step-down + `DIRECT_CHARGE` auto-clear)
 *        - BC1.2 SDP/CDP `TVDMSRC_DIS` release to `FASTCHG_DPDM_HIZ`
 *        - Elapsed-time-gated QC 3.0/3+ (`[3600, 20000] mV`, 10ms pulse cadence) &
 *          VBUS-verified MTK PE+ 1.1/2.0 (`[5500, 20000] mV`, 50/100ms pulse cadence).
 */
#include "fastchg/dpdm.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"
#include "internal/time_util.h"

uint16_t ufcs_build_frame(uint8_t dst_addr, uint8_t msg_num, uint8_t rev,
                          uint8_t msg_type, uint8_t cmd,
                          const uint8_t *payload, uint8_t payload_len,
                          uint8_t *out_buf, uint16_t out_max)
{
    uint16_t hdr16, idx = 0u;
    bool has_len = (msg_type != UFCS_MSG_CTRL);
    uint16_t req_size = (uint16_t)(3u + (has_len ? (1u + (uint16_t)payload_len) : 0u) + 1u);

    if (msg_type > UFCS_MSG_VENDOR) {
        return 0u;
    }
    if (msg_type == UFCS_MSG_VENDOR) {
        return ufcs_build_vendor_frame(dst_addr, msg_num, rev, 0x0000u,
                                       payload, payload_len, out_buf, out_max);
    }
    if (out_buf == NULL || out_max < req_size || (payload == NULL && payload_len > 0u)) {
        return 0u;
    }
    hdr16 = (uint16_t)((((uint16_t)(dst_addr & 0x07u)) << 13) |
                       (((uint16_t)(msg_num  & 0x0Fu)) << 9)  |
                       (((uint16_t)(rev      & 0x3Fu)) << 3)  |
                       ((uint16_t)(msg_type  & 0x07u)));
    fastchg_put_be16(&out_buf[0], hdr16);
    idx = 2u;
    out_buf[idx++] = cmd;
    if (has_len) {
        out_buf[idx++] = payload_len;
        for (uint8_t i = 0u; i < payload_len; ++i) {
            out_buf[idx++] = payload[i];
        }
    }
    out_buf[idx] = fastchg_crc8_ufcs(out_buf, idx);
    return (uint16_t)(idx + 1u);
}

uint16_t ufcs_build_vendor_frame(uint8_t dst_addr, uint8_t msg_num, uint8_t rev,
                                 uint16_t vendor_id, const uint8_t *payload,
                                 uint8_t payload_len, uint8_t *out_buf, uint16_t out_max)
{
    uint16_t hdr16, idx = 0u;
    uint16_t req_size = (uint16_t)(6u + (uint16_t)payload_len);

    if (out_buf == NULL || out_max < req_size || (payload == NULL && payload_len > 0u)) {
        return 0u;
    }
    hdr16 = (uint16_t)((((uint16_t)(dst_addr & 0x07u)) << 13) |
                       (((uint16_t)(msg_num  & 0x0Fu)) << 9)  |
                       (((uint16_t)(rev      & 0x3Fu)) << 3)  |
                       ((uint16_t)UFCS_MSG_VENDOR));
    fastchg_put_be16(&out_buf[0], hdr16);
    fastchg_put_be16(&out_buf[2], vendor_id);
    out_buf[4] = payload_len;
    idx = 5u;
    for (uint8_t i = 0u; i < payload_len; ++i) {
        out_buf[idx++] = payload[i];
    }
    out_buf[idx] = fastchg_crc8_ufcs(out_buf, idx);
    return (uint16_t)(idx + 1u);
}

bool ufcs_parse_frame(const uint8_t *raw, uint16_t raw_len,
                      uint8_t *out_addr, uint8_t *out_msg_num, uint8_t *out_rev,
                      uint8_t *out_type, uint8_t *out_cmd,
                      const uint8_t **out_payload, uint8_t *out_payload_len)
{
    uint16_t hdr16, expected_total, data_off = 4u;
    uint8_t mtype, plen = 0u;

    if (raw == NULL || raw_len < 4u) {
        return false;
    }
    if (fastchg_crc8_ufcs(raw, (size_t)(raw_len - 1u)) != raw[raw_len - 1u]) {
        return false;
    }
    hdr16 = fastchg_get_be16(&raw[0]);
    mtype = (uint8_t)(hdr16 & 0x07u);
    if (mtype > UFCS_MSG_VENDOR) {
        return false;
    }
    if (mtype == UFCS_MSG_CTRL) {
        expected_total = 4u;
    } else if (mtype == UFCS_MSG_VENDOR) {
        if (raw_len < 6u) {
            return false;
        }
        plen = raw[4];
        data_off = 5u;
        expected_total = (uint16_t)(6u + (uint16_t)plen);
    } else {
        if (raw_len < 5u) {
            return false;
        }
        plen = raw[3];
        data_off = 4u;
        expected_total = (uint16_t)(5u + (uint16_t)plen);
    }
    if (raw_len != expected_total) {
        return false;
    }
    if (out_addr    != NULL) { *out_addr        = (uint8_t)((hdr16 >> 13) & 0x07u); }
    if (out_msg_num != NULL) { *out_msg_num     = (uint8_t)((hdr16 >> 9)  & 0x0Fu); }
    if (out_rev     != NULL) { *out_rev         = (uint8_t)((hdr16 >> 3)  & 0x3Fu); }
    if (out_type    != NULL) { *out_type        = mtype; }
    if (out_cmd     != NULL) { *out_cmd         = raw[2]; }
    if (out_payload != NULL) { *out_payload     = (plen > 0u) ? &raw[data_off] : NULL; }
    if (out_payload_len != NULL) { *out_payload_len = plen; }
    return true;
}

#if FASTCHG_ENABLE_DPDM

void dpdm_engine_init(dpdm_engine_t *eng, fastchg_role_t role)
{
    if (eng == NULL) {
        return;
    }
    for (size_t i = 0u; i < sizeof(*eng); ++i) {
        ((uint8_t *)eng)[i] = 0u;
    }
    eng->stage           = DPDM_STAGE_IDLE;
    eng->role            = role;
    eng->detected_proto  = FASTCHG_PROTO_NONE;
    eng->target_mv       = 9000u;
    eng->target_ma       = 2000u;
    eng->negotiated_mv   = 5000u;
    eng->negotiated_ma   = 500u;
    eng->qc_cont_mv      = 5000u;
    eng->prefer_qc3_cont = false;
    eng->allow_pe_plus   = false;
    eng->ufcs_rev        = UFCS_VER_2_0;
    eng->ufcs_wdog_ms    = 2000u;
    eng->src_max_mv      = 20000u;
    eng->src_max_ma      = 3250u;
}

void dpdm_engine_reset(dpdm_engine_t *eng, const fastchg_hal_t *hal)
{
    if (eng == NULL) {
        return;
    }
    eng->stage              = DPDM_STAGE_IDLE;
    eng->detected_proto     = FASTCHG_PROTO_NONE;
    eng->negotiated_mv      = 5000u;
    eng->negotiated_ma      = 500u;
    eng->qc_cont_mv         = 5000u;
    eng->ufcs_msg_num       = 0u;
    eng->ufcs_mode_cnt      = 0u;
    eng->ufcs_cable_det_rel = false;
    eng->ufcs_auth_ok       = false;
    eng->retry_cnt          = 0u;
    eng->pe_pulse_idx       = 0u;
    if (hal != NULL && hal->dpdm_set_mode != NULL) {
        hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_HIZ);
    }
}

void dpdm_engine_set_target(dpdm_engine_t *eng, uint32_t target_mv, uint32_t target_ma)
{
    if (eng != NULL) {
        eng->target_mv = target_mv;
        eng->target_ma = target_ma;
    }
}

void dpdm_engine_set_source_limits(dpdm_engine_t *eng, uint32_t max_mv, uint32_t max_ma)
{
    if (eng != NULL) {
        eng->src_max_mv = max_mv;
        eng->src_max_ma = max_ma;
    }
}

static void qc20_drive_voltage(const fastchg_hal_t *hal, uint32_t target_mv, bool allow_20v)
{
    if (hal == NULL || hal->dpdm_set_mv == NULL) {
        return;
    }
    if (target_mv >= 20000u && allow_20v) {
        hal->dpdm_set_mv(hal->user_ctx, 3300u, 3300u);
    } else if (target_mv >= 12000u) {
        hal->dpdm_set_mv(hal->user_ctx, 600u, 600u);
    } else if (target_mv >= 9000u) {
        hal->dpdm_set_mv(hal->user_ctx, 3300u, 600u);
    } else {
        hal->dpdm_set_mv(hal->user_ctx, 600u, 0u);
    }
}

static uint32_t qc3_clamped_target_mv(uint32_t raw_mv)
{
    if (raw_mv < 3600u)  { return 3600u;  }
    if (raw_mv > 20000u) { return 20000u; }
    return raw_mv;
}

static void qc3_step_pulse(dpdm_engine_t *eng, const fastchg_hal_t *hal)
{
    uint32_t tgt = qc3_clamped_target_mv(eng->target_mv);
    uint16_t step_mv = ((tgt % 200u) != 0u) ? 20u : 200u;

    if (hal == NULL || hal->dpdm_set_mv == NULL) {
        return;
    }
    if ((uint32_t)eng->qc_cont_mv + step_mv <= tgt) {
        hal->dpdm_set_mv(hal->user_ctx, 3300u, 3300u);
        hal->dpdm_set_mv(hal->user_ctx, 600u, 3300u);
        eng->qc_cont_mv = (uint16_t)(eng->qc_cont_mv + step_mv);
    } else if ((uint32_t)eng->qc_cont_mv >= tgt + step_mv) {
        hal->dpdm_set_mv(hal->user_ctx, 600u, 0u);
        hal->dpdm_set_mv(hal->user_ctx, 600u, 3300u);
        eng->qc_cont_mv = (uint16_t)(eng->qc_cont_mv - step_mv);
    }
    eng->negotiated_mv  = eng->qc_cont_mv;
    eng->negotiated_ma  = 3000u;
    eng->detected_proto = (step_mv == 20u) ? FASTCHG_PROTO_QC3_PLUS : FASTCHG_PROTO_QC30;
}

static uint32_t pe_plus_half_pulse_ms(uint8_t code, uint8_t idx)
{
    bool high_load = ((idx & 1u) == 0u);
    uint8_t bit_pos = (uint8_t)(5u - (idx / 2u));
    bool bit_one = (((code >> bit_pos) & 1u) != 0u);
    return (high_load && bit_one) ? 100u : 50u;
}

/* Elapsed-Time-Gated MTK Pump Express+ 1.1 / 2.0 Current-Pulse Generator + VBUS Verification */
static uint32_t pe_plus_step_pulse(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                                   fastchg_interlock_t *il, uint32_t now_ms)
{
    uint32_t tgt = eng->target_mv;
    uint8_t code;

    if (hal == NULL || hal->snk_set_ilim_ma == NULL) {
        fastchg_interlock_clear(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
        eng->stage = DPDM_STAGE_PE_PLUS_READY;
        return FASTCHG_WAIT_FOREVER_MS;
    }
    if (tgt < 5500u)  { tgt = 5500u;  }
    if (tgt > 20000u) { tgt = 20000u; }
    tgt = 5500u + ((tgt - 5500u) / 500u) * 500u;
    code = (uint8_t)((tgt - 5500u) / 500u);

    if (eng->pe_pulse_idx == 0u) {
        uint32_t dur = pe_plus_half_pulse_ms(code, 0u);
        hal->snk_set_ilim_ma(hal->user_ctx, 700u);
        eng->pe_pulse_idx   = 1u;
        eng->stage_timer_ms = now_ms;
        return dur;
    }

    if (eng->pe_pulse_idx <= 12u) {
        uint32_t prev_dur = pe_plus_half_pulse_ms(code, (uint8_t)(eng->pe_pulse_idx - 1u));
        if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, prev_dur)) {
            return fastchg_time_remaining(now_ms, eng->stage_timer_ms, prev_dur);
        }
        if (eng->pe_pulse_idx < 12u) {
            uint32_t dur = pe_plus_half_pulse_ms(code, eng->pe_pulse_idx);
            bool high_load = ((eng->pe_pulse_idx & 1u) == 0u);
            hal->snk_set_ilim_ma(hal->user_ctx, high_load ? 700u : 100u);
            eng->pe_pulse_idx++;
            eng->stage_timer_ms = now_ms;
            return dur;
        }
        /* Completed all 12 half-pulses; hold 500mA for 60ms VBUS slew settling */
        hal->snk_set_ilim_ma(hal->user_ctx, 500u);
        eng->pe_pulse_idx   = 13u;
        eng->stage_timer_ms = now_ms;
        return 60u;
    }

    if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 60u)) {
        return fastchg_time_remaining(now_ms, eng->stage_timer_ms, 60u);
    }
    if (hal->vbus_get_mv != NULL && hal->vbus_get_mv(hal->user_ctx) < 5300u) {
        /* Plain 5V DCP ignored PE+ pulses -> stay safely at BC1.2 DCP 5V/1.5A */
        hal->snk_set_ilim_ma(hal->user_ctx, 1500u);
        eng->negotiated_mv  = 5000u;
        eng->negotiated_ma  = 1500u;
        eng->detected_proto = FASTCHG_PROTO_BC12_DCP;
        fastchg_interlock_clear(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
        eng->stage = DPDM_STAGE_PE_PLUS_READY;
        return FASTCHG_WAIT_FOREVER_MS;
    }
    hal->snk_set_ilim_ma(hal->user_ctx, eng->target_ma);
    eng->negotiated_mv  = tgt;
    eng->negotiated_ma  = eng->target_ma;
    eng->detected_proto = (tgt != 9000u && tgt != 12000u)
                          ? FASTCHG_PROTO_PE_PLUS_20 : FASTCHG_PROTO_PE_PLUS_11;
    eng->stage = DPDM_STAGE_PE_PLUS_READY;
    return FASTCHG_WAIT_FOREVER_MS;
}

#if FASTCHG_ENABLE_UFCS

static uint16_t sat_u16_mul10(uint16_t raw_10unit)
{
    uint32_t v = (uint32_t)raw_10unit * 10u;
    return (v > 65535u) ? 65535u : (uint16_t)v;
}

/* T/TAF 083 Sec 7.3.1/7.3.2: ACK and NCK MUST NEVER trigger another ACK/NCK! */
static bool ufcs_sink_transact(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                               const uint8_t *tx_buf, uint16_t tx_len,
                               uint8_t *rx_buf, uint16_t rx_max,
                               uint8_t *out_rev, uint8_t *out_type, uint8_t *out_cmd,
                               const uint8_t **out_payload, uint8_t *out_plen)
{
    uint16_t rx_len = 0u;
    uint8_t r_mnum = 0u, r_rev = 0u, r_type = 0u, r_cmd = 0u, r_plen = 0u;
    const uint8_t *r_p = NULL;

    if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                tx_buf, tx_len, rx_buf, rx_max, &rx_len, 8000u) != FASTCHG_OK ||
        rx_len < 4u) {
        return false;
    }
    if (!ufcs_parse_frame(rx_buf, rx_len, NULL, &r_mnum, &r_rev, &r_type, &r_cmd, &r_p, &r_plen)) {
        return false;
    }
    if (r_type == UFCS_MSG_CTRL && r_cmd == UFCS_CTRL_NCK) {
        return false;
    }

    if (r_type == UFCS_MSG_CTRL && r_cmd == UFCS_CTRL_ACK) {
        rx_len = 0u;
        if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                    NULL, 0u, rx_buf, rx_max, &rx_len, 12000u) != FASTCHG_OK ||
            rx_len < 4u) {
            return false;
        }
        if (!ufcs_parse_frame(rx_buf, rx_len, NULL, &r_mnum, &r_rev, &r_type, &r_cmd, &r_p, &r_plen)) {
            return false;
        }
        if (r_type == UFCS_MSG_CTRL && (r_cmd == UFCS_CTRL_ACK || r_cmd == UFCS_CTRL_NCK)) {
            return false;
        }
    }

    /* Reply CTRL_ACK strictly to peer's business frame (never to ACK/NCK) */
    {
        uint8_t ack_buf[8];
        uint16_t ack_len = ufcs_build_frame(UFCS_ADDR_SOURCE, r_mnum, eng->ufcs_rev,
                                            UFCS_MSG_CTRL, UFCS_CTRL_ACK,
                                            NULL, 0u, ack_buf, sizeof(ack_buf));
        (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                      ack_buf, ack_len, NULL, 0u, NULL, 1000u);
    }

    if (out_rev     != NULL) { *out_rev     = r_rev;  }
    if (out_type    != NULL) { *out_type    = r_type; }
    if (out_cmd     != NULL) { *out_cmd     = r_cmd;  }
    if (out_payload != NULL) { *out_payload = r_p;    }
    if (out_plen    != NULL) { *out_plen    = r_plen; }
    return true;
}

#if FASTCHG_ENABLE_UFCS_SOURCE

static void ufcs_send_refuse(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                             uint8_t dst_addr, uint8_t rx_mnum, uint8_t rx_mtype,
                             uint8_t rx_cmd, uint8_t reason)
{
    uint8_t tx_buf[16];
    uint8_t ref[4];
    uint16_t tx_len;
    ref[0] = (uint8_t)(rx_mnum  & 0x0Fu);
    ref[1] = (uint8_t)(rx_mtype & 0x07u);
    ref[2] = rx_cmd;
    ref[3] = reason;
    tx_len = ufcs_build_frame(dst_addr, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                              UFCS_MSG_DATA, UFCS_DATA_REFUSE, ref, 4u, tx_buf, sizeof(tx_buf));
    (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                  tx_buf, tx_len, NULL, 0u, NULL, 2000u);
}

static void ufcs_source_handle_rx(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                                  fastchg_interlock_t *il, const fastchg_key_store_t *keys,
                                  const fastchg_cable_info_t *cable, int16_t temp_deci_c,
                                  uint32_t now_ms)
{
    uint8_t rx_buf[64], tx_buf[64];
    uint16_t rx_len = 0u, tx_len = 0u;
    uint8_t addr, mnum, rev, mtype, cmd, plen;
    const uint8_t *p = NULL;
    bool shared_5v = fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V);
    uint32_t max_v1 = (eng->src_max_mv < 11000u) ? eng->src_max_mv : 11000u;
    uint32_t max_i1 = (eng->src_max_ma < 5000u)  ? eng->src_max_ma : 5000u;

    if (shared_5v) {
        if (max_v1 > 5000u) { max_v1 = 5000u; }
        if (max_i1 > 3000u) { max_i1 = 3000u; }
    }

    if (hal == NULL || hal->onewire_transceive == NULL || eng->ufcs_cable_det_rel) {
        return;
    }
    if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                NULL, 0u, rx_buf, sizeof(rx_buf), &rx_len, 2000u) != FASTCHG_OK ||
        rx_len == 0u) {
        return;
    }
    if (!ufcs_parse_frame(rx_buf, rx_len, &addr, &mnum, &rev, &mtype, &cmd, &p, &plen) ||
        addr != UFCS_ADDR_SOURCE) {
        return;
    }

    /* T/TAF 083 Sec 7.3.1/7.3.2: NEVER send ACK in response to an inbound ACK or NCK! */
    if (mtype == UFCS_MSG_CTRL && (cmd == UFCS_CTRL_ACK || cmd == UFCS_CTRL_NCK)) {
        return;
    }

    tx_len = ufcs_build_frame(UFCS_ADDR_SINK, mnum, eng->ufcs_rev,
                              UFCS_MSG_CTRL, UFCS_CTRL_ACK, NULL, 0u, tx_buf, sizeof(tx_buf));
    (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                  tx_buf, tx_len, NULL, 0u, NULL, 1000u);

    if (mtype == UFCS_MSG_CTRL) {
        switch (cmd) {
            case UFCS_CTRL_PING:
                break;
            case UFCS_CTRL_SOFT_RESET:
            case UFCS_CTRL_EXIT_UFCS_MODE:
                eng->ufcs_msg_num  = 0u;
                eng->negotiated_mv = 5000u;
                eng->negotiated_ma = 1500u;
                if (cmd == UFCS_CTRL_EXIT_UFCS_MODE) {
                    eng->detected_proto = FASTCHG_PROTO_NONE;
                }
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, 5000u, 1500u);
                }
                break;
            case UFCS_CTRL_GET_OUTPUT_CAP: {
                uint8_t caps[16] = {0};
                uint8_t cap_bytes = 8u;
                caps[0] = 0x18u;
                fastchg_put_be16(&caps[1], (uint16_t)(max_v1 / 10u));
                fastchg_put_be16(&caps[3], (uint16_t)(3400u  / 10u));
                fastchg_put_be16(&caps[5], (uint16_t)(max_i1 / 10u));
                caps[7] = (uint8_t)(1000u / 10u);

                if (!shared_5v && eng->src_max_mv > 11000u) {
                    caps[8] = 0x28u;
                    fastchg_put_be16(&caps[9],  (uint16_t)(eng->src_max_mv / 10u));
                    fastchg_put_be16(&caps[11], (uint16_t)(11000u          / 10u));
                    fastchg_put_be16(&caps[13], (uint16_t)(eng->src_max_ma / 10u));
                    caps[15] = (uint8_t)(1000u / 10u);
                    cap_bytes = 16u;
                }
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_DATA, UFCS_DATA_OUTPUT_CAP,
                                          caps, cap_bytes, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 2000u);
                break;
            }
            case UFCS_CTRL_GET_SOURCE_INFO: {
                uint8_t sinfo[8] = {0};
                uint32_t vmv = (hal->vbus_get_mv != NULL) ? hal->vbus_get_mv(hal->user_ctx) : eng->negotiated_mv;
                int32_t  ima = (hal->ibus_get_ma != NULL) ? hal->ibus_get_ma(hal->user_ctx) : (int32_t)eng->negotiated_ma;
                int32_t  tc  = (temp_deci_c / 10) + 50;
                if (tc < 0)   { tc = 0;   }
                if (tc > 255) { tc = 255; }
                fastchg_put_be16(&sinfo[0], (uint16_t)(vmv / 10u));
                fastchg_put_be16(&sinfo[2], (uint16_t)((ima > 0 ? (uint32_t)ima : 0u) / 10u));
                sinfo[4] = (uint8_t)tc;
                sinfo[5] = (uint8_t)tc;
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_DATA, UFCS_DATA_SOURCE_INFO,
                                          sinfo, 8u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 2000u);
                break;
            }
            case UFCS_CTRL_GET_DEVICE_INFO: {
                uint8_t dinfo[8] = { 0x20u, 0x26u, 0x00u, 0x01u, 0x01u, 0x00u, 0x01u, 0x00u };
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_DATA, UFCS_DATA_DEVICE_INFO,
                                          dinfo, 8u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 2000u);
                break;
            }
            case UFCS_CTRL_GET_ERROR_INFO: {
                uint8_t einfo[4] = {0};
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_DATA, UFCS_DATA_ERROR_INFO,
                                          einfo, 4u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 2000u);
                break;
            }
            case UFCS_CTRL_GET_CABLE_INFO:
            case UFCS_CTRL_DETECT_CABLE_INFO: {
                if (cable != NULL && cable->present) {
                    uint8_t cinfo[8] = {0};
                    cinfo[0] = (uint8_t)(cable->max_ibus_ma / 100u);
                    cinfo[1] = (uint8_t)(cable->max_vbus_mv / 1000u);
                    fastchg_put_be16(&cinfo[2], cable->resistance_mohm);
                    tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                              UFCS_MSG_DATA, UFCS_DATA_CABLE_INFO,
                                              cinfo, 8u, tx_buf, sizeof(tx_buf));
                    (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                                  tx_buf, tx_len, NULL, 0u, NULL, 2000u);
                } else {
                    ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNSUPPORTED);
                }
                break;
            }
            case UFCS_CTRL_START_CABLE_DET:
                eng->ufcs_cable_det_rel = true;
                eng->stage_timer_ms     = now_ms;
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_CTRL, UFCS_CTRL_ACCEPT, NULL, 0u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 1000u);
                if (hal->dpdm_set_mode != NULL) {
                    hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_HIZ);
                }
                break;
            case UFCS_CTRL_END_CABLE_DET:
                eng->ufcs_cable_det_rel = false;
                if (hal->dpdm_set_mode != NULL) {
                    hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
                }
                break;
            default:
                ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNKNOWN_CMD);
                break;
        }
    } else if (mtype == UFCS_MSG_DATA) {
        if (cmd == UFCS_DATA_REQUEST && plen >= 8u && p != NULL) {
            uint8_t req_mode = (uint8_t)((p[0] >> 4) & 0x0Fu);
            uint32_t req_mv  = (uint32_t)fastchg_get_be16(&p[4]) * 10u;
            uint32_t req_ma  = (uint32_t)fastchg_get_be16(&p[6]) * 10u;
            bool mode_ok = false;

            if (req_mode == 1u && req_mv >= 3400u && req_mv <= max_v1 &&
                req_ma >= 1000u && req_ma <= max_i1) {
                mode_ok = true;
            } else if (req_mode == 2u && !shared_5v && eng->src_max_mv > 11000u &&
                       req_mv >= 11000u && req_mv <= eng->src_max_mv &&
                       req_ma >= 1000u && req_ma <= eng->src_max_ma) {
                mode_ok = true;
            }

            if (mode_ok && (req_ma % 50u) == 0u &&
                fastchg_interlock_check_request(il, cable, FASTCHG_PROTO_UFCS_20, req_mv, req_ma) == FASTCHG_OK) {
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_CTRL, UFCS_CTRL_ACCEPT, NULL, 0u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 1500u);
                eng->detected_proto = (rev >= UFCS_VER_2_0) ? FASTCHG_PROTO_UFCS_20 : FASTCHG_PROTO_UFCS_10;
                eng->negotiated_mv  = req_mv;
                eng->negotiated_ma  = req_ma;
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, req_mv, req_ma);
                }
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_CTRL, UFCS_CTRL_POWER_READY, NULL, 0u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 1500u);
            } else {
                ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_OUT_OF_RANGE);
            }
        }
#if FASTCHG_ENABLE_CRYPTO
        else if (cmd == UFCS_DATA_VERIFY_REQUEST && plen >= 17u && p != NULL) {
            if (fastchg_key_store_has(keys, FASTCHG_KEY_UFCS)) {
                uint8_t vresp[48];
                uint8_t auth_in[32];
                for (unsigned i = 0u; i < 16u; ++i) {
                    auth_in[i]       = p[1u + i];
                    vresp[32u + i]   = (uint8_t)((now_ms >> ((i & 3u) * 8u)) ^ (0x5Au + i * 13u));
                    auth_in[16u + i] = vresp[32u + i];
                }
                if (hal->get_random_bytes != NULL &&
                    hal->get_random_bytes(hal->user_ctx, &vresp[32], 16u)) {
                    for (unsigned i = 0u; i < 16u; ++i) {
                        auth_in[16u + i] = vresp[32u + i];
                    }
                }
                fastchg_hmac_sha256(hal, keys->keys[FASTCHG_KEY_UFCS],
                                    keys->key_lens[FASTCHG_KEY_UFCS], auth_in, 32u, vresp);
                tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_DATA, UFCS_DATA_VERIFY_RESPONSE,
                                          vresp, 48u, tx_buf, sizeof(tx_buf));
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, NULL, 0u, NULL, 3000u);
            } else {
                ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNSUPPORTED);
            }
        }
#else
        else if (cmd == UFCS_DATA_VERIFY_REQUEST) {
            FASTCHG_UNUSED(keys);
            ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNSUPPORTED);
        }
#endif
        else if (cmd == UFCS_DATA_CONFIG_WATCHDOG && plen >= 2u && p != NULL) {
            eng->ufcs_wdog_ms = fastchg_get_be16(&p[0]);
            tx_len = ufcs_build_frame(UFCS_ADDR_SINK, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                      UFCS_MSG_CTRL, UFCS_CTRL_ACCEPT, NULL, 0u, tx_buf, sizeof(tx_buf));
            (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                          tx_buf, tx_len, NULL, 0u, NULL, 1500u);
        } else {
            ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNKNOWN_CMD);
        }
    } else {
        ufcs_send_refuse(eng, hal, UFCS_ADDR_SINK, mnum, mtype, cmd, UFCS_REFUSE_UNSUPPORTED);
    }
}
#endif /* FASTCHG_ENABLE_UFCS_SOURCE */
#endif /* FASTCHG_ENABLE_UFCS */

uint32_t dpdm_engine_step(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                          fastchg_interlock_t *il, const fastchg_key_store_t *keys,
                          fastchg_cable_info_t *cable, int16_t temp_deci_c,
                          uint32_t now_ms)
{
    uint16_t dp_mv = 0u, dm_mv = 0u;
    uint8_t rx_buf[64];
    uint16_t rx_len = 0u;

    if (eng == NULL || hal == NULL) {
        return FASTCHG_WAIT_FOREVER_MS;
    }
    if (fastchg_interlock_has(il, FASTCHG_LOCK_PD_EXPLICIT | FASTCHG_LOCK_FAULT_MASK)) {
        return FASTCHG_WAIT_FOREVER_MS;
    }

    if (eng->role == FASTCHG_ROLE_SRC) {
        if (eng->stage != DPDM_STAGE_SRC_SERVING) {
            eng->stage = DPDM_STAGE_SRC_SERVING;
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
            }
        }
        /* Immediate active VBUS step-down + interlock clear if Shared-5V asserts */
        if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
            fastchg_interlock_clear(il, FASTCHG_LOCK_DIRECT_CHARGE | FASTCHG_LOCK_DPDM_HV_ACTIVE);
            if (eng->negotiated_mv > 5000u || eng->negotiated_ma > 3000u) {
                if (eng->negotiated_mv > 5000u) { eng->negotiated_mv = 5000u; }
                if (eng->negotiated_ma > 3000u) { eng->negotiated_ma = 3000u; }
                if (hal->src_set_vbus_mv_ma != NULL) {
                    (void)hal->src_set_vbus_mv_ma(hal->user_ctx, eng->negotiated_mv, eng->negotiated_ma);
                }
            }
        }
#if FASTCHG_ENABLE_UFCS && FASTCHG_ENABLE_UFCS_SOURCE
        if (eng->ufcs_cable_det_rel && fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 100u)) {
            eng->ufcs_cable_det_rel = false;
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
            }
        }
        ufcs_source_handle_rx(eng, hal, il, keys, cable, temp_deci_c, now_ms);
#else
        FASTCHG_UNUSED(keys);
        FASTCHG_UNUSED(cable);
        FASTCHG_UNUSED(temp_deci_c);
        FASTCHG_UNUSED(now_ms);
#endif
        return 25u;
    }

    FASTCHG_UNUSED(temp_deci_c);

    if (hal->dpdm_get_mv != NULL) {
        hal->dpdm_get_mv(hal->user_ctx, &dp_mv, &dm_mv);
    }

    switch (eng->stage) {
        case DPDM_STAGE_IDLE:
            eng->stage = DPDM_STAGE_DIVIDER_CHECK;
            eng->stage_timer_ms = now_ms;
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ANALOG);
            }
            return 20u;

        case DPDM_STAGE_DIVIDER_CHECK:
            if (dp_mv >= 2500u && dm_mv >= 2500u) {
                eng->detected_proto = FASTCHG_PROTO_APPLE_2P4A;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 2400u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (dp_mv >= 2500u && dm_mv >= 1800u && dm_mv < 2400u) {
                eng->detected_proto = FASTCHG_PROTO_APPLE_2P1A;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 2100u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (dp_mv >= 1800u && dp_mv < 2400u && dm_mv >= 2500u) {
                eng->detected_proto = FASTCHG_PROTO_APPLE_1P0A;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 1000u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (dp_mv >= 1050u && dp_mv <= 1400u && dm_mv >= 1050u && dm_mv <= 1400u) {
                eng->detected_proto = FASTCHG_PROTO_SAMSUNG_2P0A;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 2000u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            eng->stage = DPDM_STAGE_BC12_PRIMARY;
            eng->stage_timer_ms = now_ms;
            if (hal->dpdm_set_mv != NULL) {
                hal->dpdm_set_mv(hal->user_ctx, 600u, 0u);
            }
            return 40u;

        case DPDM_STAGE_BC12_PRIMARY:
            if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 40u)) {
                return fastchg_time_remaining(now_ms, eng->stage_timer_ms, 40u);
            }
            if (dm_mv < 300u) {
                /* BC1.2 Sec 3.2.4.4: Release D+/D- to Hi-Z so USB 2.0 enumeration works! */
                if (hal->dpdm_set_mode != NULL) {
                    hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_HIZ);
                }
                eng->detected_proto = FASTCHG_PROTO_BC12_SDP;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 500u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            eng->stage = DPDM_STAGE_BC12_SECONDARY;
            eng->stage_timer_ms = now_ms;
            if (hal->dpdm_set_mv != NULL) {
                hal->dpdm_set_mv(hal->user_ctx, 0u, 600u);
            }
            return 40u;

        case DPDM_STAGE_BC12_SECONDARY:
            if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 40u)) {
                return fastchg_time_remaining(now_ms, eng->stage_timer_ms, 40u);
            }
            if (dp_mv < 300u) {
                if (hal->dpdm_set_mode != NULL) {
                    hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_HIZ);
                }
                eng->detected_proto = FASTCHG_PROTO_BC12_CDP;
                eng->negotiated_mv = 5000u; eng->negotiated_ma = 1500u;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            eng->detected_proto = FASTCHG_PROTO_BC12_DCP;
            eng->negotiated_mv  = 5000u;
            eng->negotiated_ma  = 1500u;
#if FASTCHG_ENABLE_UFCS
            eng->stage = DPDM_STAGE_UFCS_PROBE;
#else
            FASTCHG_UNUSED(cable);
            eng->stage = DPDM_STAGE_FCP_PROBE;
#endif
            eng->stage_timer_ms = now_ms;
            return 10u;

#if FASTCHG_ENABLE_UFCS
        case DPDM_STAGE_UFCS_PROBE: {
            uint8_t tx_buf[16];
            uint16_t tx_len;
            uint8_t rtype = 0u, rcmd = 0u, rplen = 0u;
            const uint8_t *rp = NULL;

            if (hal->onewire_transceive != NULL) {
                if (hal->dpdm_set_mode != NULL) {
                    hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ONEWIRE);
                }
                tx_len = ufcs_build_frame(UFCS_ADDR_SOURCE, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                          UFCS_MSG_CTRL, UFCS_CTRL_GET_OUTPUT_CAP,
                                          NULL, 0u, tx_buf, sizeof(tx_buf));
                if (ufcs_sink_transact(eng, hal, tx_buf, tx_len, rx_buf, sizeof(rx_buf),
                                       &eng->ufcs_rev, &rtype, &rcmd, &rp, &rplen) &&
                    rtype == UFCS_MSG_DATA && rcmd == UFCS_DATA_OUTPUT_CAP &&
                    rp != NULL && rplen >= 8u) {
                    eng->ufcs_mode_cnt = 0u;
                    for (uint8_t off = 0u; (uint8_t)(off + 8u) <= rplen && eng->ufcs_mode_cnt < 4u; off = (uint8_t)(off + 8u)) {
                        uint8_t  mid  = (uint8_t)((rp[off] >> 4) & 0x0Fu);
                        uint16_t cstp = (uint16_t)((((rp[off] >> 1) & 0x07u) + 1u) * 10u);
                        uint16_t vstp = ((rp[off] & 0x01u) != 0u) ? 20u : 10u;
                        uint16_t maxv = sat_u16_mul10(fastchg_get_be16(&rp[off + 1u]));
                        uint16_t minv = sat_u16_mul10(fastchg_get_be16(&rp[off + 3u]));
                        uint16_t maxi = sat_u16_mul10(fastchg_get_be16(&rp[off + 5u]));
                        uint16_t mini = (uint16_t)((uint16_t)rp[off + 7u] * 10u);
                        if (mid != 0u && maxv >= minv && maxi >= mini && minv >= 3000u && maxi >= 500u) {
                            ufcs_output_mode_t *m = &eng->ufcs_modes[eng->ufcs_mode_cnt++];
                            m->mode_id      = mid;
                            m->curr_step_ma = cstp;
                            m->volt_step_mv = vstp;
                            m->max_mv       = maxv;
                            m->min_mv       = minv;
                            m->max_ma       = maxi;
                            m->min_ma       = mini;
                        }
                    }
                    if (eng->ufcs_mode_cnt > 0u) {
                        eng->stage = DPDM_STAGE_UFCS_NEGOTIATING;
                        return 5u;
                    }
                }
            }
            eng->stage = DPDM_STAGE_FCP_PROBE;
            eng->stage_timer_ms = now_ms;
            return 10u;
        }

        case DPDM_STAGE_UFCS_NEGOTIATING: {
            uint8_t tx_buf[24];
            uint16_t tx_len;
            uint8_t best_idx = 0u, rtype = 0u, rcmd = 0u, rplen = 0u;
            uint16_t req_mv = 0u, req_ma = 1000u;
            uint64_t best_mw = 0ULL;
            bool found_safe_mode = false;
            uint8_t req_payload[8] = {0};
            uint32_t eff_target_mv = eng->target_mv;
            uint32_t eff_target_ma = eng->target_ma;

            if (fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (eff_target_mv > 5000u) { eff_target_mv = 5000u; }
                if (eff_target_ma > 3000u) { eff_target_ma = 3000u; }
            }

            for (uint8_t i = 0u; i < eng->ufcs_mode_cnt; ++i) {
                const ufcs_output_mode_t *m = &eng->ufcs_modes[i];
                uint16_t v, c;
                /* Safety rule: NEVER select a mode whose min_mv exceeds Sink target_mv! */
                if (m->min_mv > eff_target_mv) {
                    continue;
                }
                v = (eff_target_mv > m->max_mv) ? m->max_mv : (uint16_t)eff_target_mv;
                c = (eff_target_ma > m->max_ma) ? m->max_ma : (uint16_t)eff_target_ma;
                if ((cable == NULL || !cable->present) && c > 3000u) {
                    c = 3000u;
                } else if (cable != NULL && cable->present && c > cable->max_ibus_ma) {
                    c = cable->max_ibus_ma;
                }
                if (c < m->min_ma) {
                    continue;
                }
                v = (uint16_t)((v / m->volt_step_mv) * m->volt_step_mv);
                c = (uint16_t)((c / m->curr_step_ma) * m->curr_step_ma);
                if (v < m->min_mv || c < m->min_ma) {
                    continue;
                }
                if (fastchg_interlock_check_request(il, cable, FASTCHG_PROTO_UFCS_20, v, c) == FASTCHG_OK) {
                    uint64_t mw = (uint64_t)v * (uint64_t)c;
                    if (!found_safe_mode || mw >= best_mw) {
                        found_safe_mode = true;
                        best_mw  = mw;
                        best_idx = i;
                        req_mv   = v;
                        req_ma   = c;
                    }
                }
            }

            if (!found_safe_mode) {
                eng->stage = DPDM_STAGE_FCP_PROBE;
                return 10u;
            }

            req_payload[0] = (uint8_t)((eng->ufcs_modes[best_idx].mode_id & 0x0Fu) << 4);
            fastchg_put_be16(&req_payload[4], (uint16_t)(req_mv / 10u));
            fastchg_put_be16(&req_payload[6], (uint16_t)(req_ma / 10u));

            tx_len = ufcs_build_frame(UFCS_ADDR_SOURCE, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                      UFCS_MSG_DATA, UFCS_DATA_REQUEST,
                                      req_payload, 8u, tx_buf, sizeof(tx_buf));
            if (ufcs_sink_transact(eng, hal, tx_buf, tx_len, rx_buf, sizeof(rx_buf),
                                   NULL, &rtype, &rcmd, NULL, &rplen) &&
                rtype == UFCS_MSG_CTRL && (rcmd == UFCS_CTRL_ACCEPT || rcmd == UFCS_CTRL_POWER_READY)) {
                if (rcmd == UFCS_CTRL_ACCEPT) {
                    uint16_t pr_len = 0u;
                    uint8_t pr_num = 0u, pr_type = 0u, pr_cmd = 0u;
                    if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                                NULL, 0u, rx_buf, sizeof(rx_buf), &pr_len, 15000u) == FASTCHG_OK &&
                        ufcs_parse_frame(rx_buf, pr_len, NULL, &pr_num, NULL, &pr_type, &pr_cmd, NULL, NULL) &&
                        pr_type == UFCS_MSG_CTRL && pr_cmd == UFCS_CTRL_POWER_READY) {
                        uint8_t ack_b[8];
                        uint16_t ack_l = ufcs_build_frame(UFCS_ADDR_SOURCE, pr_num, eng->ufcs_rev,
                                                          UFCS_MSG_CTRL, UFCS_CTRL_ACK, NULL, 0u, ack_b, sizeof(ack_b));
                        (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                                      ack_b, ack_l, NULL, 0u, NULL, 1000u);
                    }
                }
                eng->negotiated_mv  = req_mv;
                eng->negotiated_ma  = req_ma;
                eng->detected_proto = (eng->ufcs_rev >= UFCS_VER_2_0)
                                      ? FASTCHG_PROTO_UFCS_20 : FASTCHG_PROTO_UFCS_10;
                eng->wdog_timer_ms  = now_ms;
#if FASTCHG_ENABLE_CRYPTO
                eng->stage = fastchg_key_store_has(keys, FASTCHG_KEY_UFCS)
                             ? DPDM_STAGE_UFCS_AUTH : DPDM_STAGE_UFCS_READY;
#else
                FASTCHG_UNUSED(keys);
                eng->stage = DPDM_STAGE_UFCS_READY;
#endif
                return 20u;
            }
            eng->stage = DPDM_STAGE_FCP_PROBE;
            return 10u;
        }

#if FASTCHG_ENABLE_CRYPTO
        case DPDM_STAGE_UFCS_AUTH: {
            uint8_t tx_buf[32];
            uint16_t tx_len;
            uint8_t vreq[17];
            uint8_t rtype = 0u, rcmd = 0u, rplen = 0u;
            const uint8_t *rp = NULL;

            vreq[0] = keys->key_id[FASTCHG_KEY_UFCS];
            if (hal->get_random_bytes != NULL &&
                hal->get_random_bytes(hal->user_ctx, eng->ufcs_nonce, 16u)) {
                /* TRNG */
            } else {
                for (uint8_t i = 0u; i < 16u; ++i) {
                    eng->ufcs_nonce[i] = (uint8_t)((now_ms >> ((i & 3u) * 8u)) ^ (0xA5u + i * 17u));
                }
            }
            for (uint8_t i = 0u; i < 16u; ++i) {
                vreq[1u + i] = eng->ufcs_nonce[i];
            }
            tx_len = ufcs_build_frame(UFCS_ADDR_SOURCE, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu), eng->ufcs_rev,
                                      UFCS_MSG_DATA, UFCS_DATA_VERIFY_REQUEST,
                                      vreq, 17u, tx_buf, sizeof(tx_buf));
            if (ufcs_sink_transact(eng, hal, tx_buf, tx_len, rx_buf, sizeof(rx_buf),
                                   NULL, &rtype, &rcmd, &rp, &rplen) &&
                rtype == UFCS_MSG_DATA && rcmd == UFCS_DATA_VERIFY_RESPONSE &&
                rp != NULL && rplen >= 48u) {
                uint8_t auth_in[32], expected[32];
                for (uint8_t i = 0u; i < 16u; ++i) {
                    auth_in[i]       = eng->ufcs_nonce[i];
                    auth_in[16u + i] = rp[32u + i];
                }
                fastchg_hmac_sha256(hal, keys->keys[FASTCHG_KEY_UFCS],
                                    keys->key_lens[FASTCHG_KEY_UFCS],
                                    auth_in, 32u, expected);
                eng->ufcs_auth_ok = fastchg_ct_memeq(rp, expected, 32u);
                fastchg_memzero_volatile(expected, sizeof(expected));
            }
            eng->stage = DPDM_STAGE_UFCS_READY;
            return 250u;
        }
#endif

        case DPDM_STAGE_UFCS_READY: {
            uint32_t hb_period = (eng->ufcs_wdog_ms > 400u) ? ((uint32_t)eng->ufcs_wdog_ms / 2u) : 500u;
            if (fastchg_time_elapsed(now_ms, eng->wdog_timer_ms, hb_period)) {
                uint8_t tx_buf[8];
                uint16_t tx_len = ufcs_build_frame(UFCS_ADDR_SOURCE, (uint8_t)(eng->ufcs_msg_num++ & 0x0Fu),
                                                   eng->ufcs_rev, UFCS_MSG_CTRL, UFCS_CTRL_PING,
                                                   NULL, 0u, tx_buf, sizeof(tx_buf));
                eng->wdog_timer_ms = now_ms;
                (void)hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_UFCS,
                                              tx_buf, tx_len, rx_buf, sizeof(rx_buf),
                                              &rx_len, 3000u);
            }
            return fastchg_time_remaining(now_ms, eng->wdog_timer_ms, hb_period);
        }
#else
        case DPDM_STAGE_UFCS_PROBE:
        case DPDM_STAGE_UFCS_NEGOTIATING:
        case DPDM_STAGE_UFCS_AUTH:
        case DPDM_STAGE_UFCS_READY:
            FASTCHG_UNUSED(keys);
            FASTCHG_UNUSED(cable);
            eng->stage = DPDM_STAGE_FCP_PROBE;
            return 10u;
#endif

        case DPDM_STAGE_FCP_PROBE:
            if (hal->onewire_transceive != NULL && eng->target_mv >= 9000u &&
                !fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                uint32_t fcp_mv = (eng->target_mv >= 12000u) ? 12000u : 9000u;
                uint8_t fcp_frame[4] = { 0x0Cu, 0x2Bu, (uint8_t)(fcp_mv / 100u), 0u };
                fcp_frame[3] = fastchg_crc8_scp(fcp_frame, 3u);
                if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_FCP_SCP,
                                            fcp_frame, 4u, rx_buf, sizeof(rx_buf),
                                            &rx_len, 5000u) == FASTCHG_OK &&
                    rx_len >= 2u && rx_buf[0] == 0x08u) {
                    eng->detected_proto = FASTCHG_PROTO_FCP;
                    eng->negotiated_mv  = fcp_mv;
                    eng->negotiated_ma  = (fcp_mv >= 12000u) ? 1500u : 2000u;
                    eng->stage          = DPDM_STAGE_FCP_READY;
                    fastchg_interlock_set(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
            }
            eng->stage = DPDM_STAGE_AFC_PROBE;
            eng->stage_timer_ms = now_ms;
            return 10u;

        case DPDM_STAGE_AFC_PROBE:
            if (hal->onewire_transceive != NULL && eng->target_mv >= 9000u &&
                !fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                uint32_t afc_mv = (eng->target_mv >= 12000u) ? 12000u : 9000u;
                uint8_t afc_vi = (afc_mv >= 12000u) ? 0x66u : 0x46u;
                if (hal->onewire_transceive(hal->user_ctx, FASTCHG_OW_PHY_AFC,
                                            &afc_vi, 1u, rx_buf, sizeof(rx_buf),
                                            &rx_len, 5000u) == FASTCHG_OK &&
                    rx_len >= 1u && rx_buf[0] == afc_vi) {
                    eng->detected_proto = FASTCHG_PROTO_AFC;
                    eng->negotiated_mv  = afc_mv;
                    eng->negotiated_ma  = 1650u;
                    eng->stage          = DPDM_STAGE_AFC_READY;
                    fastchg_interlock_set(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
                    return FASTCHG_WAIT_FOREVER_MS;
                }
            }
            if (hal->dpdm_set_mode != NULL) {
                hal->dpdm_set_mode(hal->user_ctx, FASTCHG_DPDM_ANALOG);
            }
            if (hal->dpdm_set_mv != NULL) {
                hal->dpdm_set_mv(hal->user_ctx, 600u, 0u);
            }
            eng->stage = DPDM_STAGE_QC_HVDCP_WAIT;
            eng->stage_timer_ms = now_ms;
            return 1300u;

        case DPDM_STAGE_QC_HVDCP_WAIT:
            if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 1300u)) {
                return fastchg_time_remaining(now_ms, eng->stage_timer_ms, 1300u);
            }
            if (dm_mv < 300u &&
                (eng->target_mv > 5000u || (eng->prefer_qc3_cont && eng->target_mv >= 3600u)) &&
                !fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                if (eng->target_mv > 5000u) {
                    fastchg_interlock_set(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
                }
                if (eng->prefer_qc3_cont ||
                    (eng->target_mv != 9000u && eng->target_mv != 12000u && eng->target_mv != 20000u)) {
                    if (hal->dpdm_set_mv != NULL) {
                        hal->dpdm_set_mv(hal->user_ctx, 600u, 3300u);
                    }
                    eng->qc_cont_mv     = 5000u;
                    eng->stage_timer_ms = now_ms;
                    eng->stage          = DPDM_STAGE_QC30_CONT;
                    return 10u;
                }
                qc20_drive_voltage(hal, eng->target_mv, true);
                eng->detected_proto = (eng->target_mv >= 20000u) ? FASTCHG_PROTO_QC20_B : FASTCHG_PROTO_QC20_A;
                eng->negotiated_mv  = (eng->target_mv >= 20000u) ? 20000u :
                                      (eng->target_mv >= 12000u) ? 12000u : 9000u;
                eng->negotiated_ma  = 2000u;
                eng->stage          = DPDM_STAGE_QC20_READY;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (eng->allow_pe_plus && eng->target_mv > 5000u &&
                !fastchg_interlock_has(il, FASTCHG_LOCK_SHARED_5V)) {
                eng->pe_pulse_idx   = 0u;
                eng->stage_timer_ms = now_ms;
                eng->stage          = DPDM_STAGE_PE_PLUS_PULSE;
                fastchg_interlock_set(il, FASTCHG_LOCK_DPDM_HV_ACTIVE);
                return 20u;
            }
            return FASTCHG_WAIT_FOREVER_MS;

        case DPDM_STAGE_QC30_CONT: {
            uint32_t tgt = qc3_clamped_target_mv(eng->target_mv);
            uint16_t step_mv = ((tgt % 200u) != 0u) ? 20u : 200u;
            uint32_t diff;
            if (hal->dpdm_set_mv == NULL) {
                eng->stage = DPDM_STAGE_QC20_READY;
                return FASTCHG_WAIT_FOREVER_MS;
            }
            if (!fastchg_time_elapsed(now_ms, eng->stage_timer_ms, 10u)) {
                return fastchg_time_remaining(now_ms, eng->stage_timer_ms, 10u);
            }
            eng->stage_timer_ms = now_ms;
            qc3_step_pulse(eng, hal);
            diff = (tgt >= eng->qc_cont_mv) ? (tgt - eng->qc_cont_mv) : ((uint32_t)eng->qc_cont_mv - tgt);
            if (diff < step_mv) {
                return FASTCHG_WAIT_FOREVER_MS;
            }
            return 10u;
        }

        case DPDM_STAGE_PE_PLUS_PULSE:
            return pe_plus_step_pulse(eng, hal, il, now_ms);

        case DPDM_STAGE_PE_PLUS_READY:
        default:
            return FASTCHG_WAIT_FOREVER_MS;
    }
}

#endif /* FASTCHG_ENABLE_DPDM */
