/**
 * @file sim_bus.c
 * @brief Dual-Peer Virtual USB-C / PD / E-Marker SOP' / D+D- Bus Simulator.
 */
#include "sim_bus.h"
#include "fastchg/crc.h"
#include "../src/internal/compiler_opt.h"

static uint32_t sim_get_ms(void *ctx)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    return ep->bus->now_ms;
}

static void sim_cc_get(void *ctx, fastchg_cc_level_t *cc1, fastchg_cc_level_t *cc2)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    sim_endpoint_t *peer = &ep->bus->ep[1u - ep->side];

    *cc1 = FASTCHG_CC_OPEN;
    *cc2 = FASTCHG_CC_OPEN;
    if (!ep->bus->connected) {
        return;
    }
    if (ep->pull == FASTCHG_CC_PULL_RP && peer->pull == FASTCHG_CC_PULL_RD) {
        *cc1 = FASTCHG_CC_SRC_RD;
        *cc2 = ep->bus->emarker_50v_5a ? FASTCHG_CC_SRC_RA : FASTCHG_CC_OPEN;
    } else if (ep->pull == FASTCHG_CC_PULL_RD && peer->pull == FASTCHG_CC_PULL_RP) {
        *cc1 = (peer->rp == FASTCHG_RP_3P0A) ? FASTCHG_CC_SNK_3P0 :
               (peer->rp == FASTCHG_RP_1P5A) ? FASTCHG_CC_SNK_1P5 : FASTCHG_CC_SNK_DEF;
        *cc2 = FASTCHG_CC_OPEN;
    }
}

static void sim_cc_set_pull(void *ctx, fastchg_cc_pull_t pull)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->pull = pull;
}

static void sim_cc_set_rp(void *ctx, fastchg_rp_level_t rp)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->rp = rp;
}

static void sim_vconn_en(void *ctx, uint8_t pin, bool en)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    if (pin >= 1u && pin <= 2u) {
        ep->vconn_on[pin - 1u] = en;
    }
}

static void sim_enqueue_pkt(sim_endpoint_t *dst, fastchg_ordered_set_t sop,
                            const uint8_t *buf, uint16_t len)
{
    sim_pd_pkt_t *slot;
    if (dst->rx_count >= SIM_MAX_QUEUE || len > 64u) {
        return;
    }
    slot = &dst->rx_q[dst->rx_tail];
    slot->sop = sop;
    slot->len = len;
    for (uint16_t i = 0u; i < len; ++i) {
        slot->buf[i] = buf[i];
    }
    dst->rx_tail = (uint8_t)((dst->rx_tail + 1u) % SIM_MAX_QUEUE);
    dst->rx_count++;
}

static fastchg_status_t sim_pd_send(void *ctx, fastchg_ordered_set_t sop,
                                    const uint8_t *buf, uint16_t len)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    sim_endpoint_t *peer = &ep->bus->ep[1u - ep->side];

    if (!ep->bus->connected || buf == NULL || len < 6u) {
        return FASTCHG_ERR_STATE;
    }

    /* Cable SOP' / SOP'' frames terminate at the cable E-Marker, never at the far port */
    if (sop == FASTCHG_ORD_SOP_PRIME || sop == FASTCHG_ORD_SOP_DPRIME) {
        uint16_t rx_hdr = fastchg_get_le16(&buf[0]);
        uint8_t rx_id = PD_HDR_GET_MSG_ID(rx_hdr);

        if (sop != FASTCHG_ORD_SOP_PRIME || !ep->bus->emarker_50v_5a) {
            return FASTCHG_OK;
        }
        /* Absorb Initiator's GoodCRC sent back to the E-Marker */
        if (PD_HDR_GET_NDO(rx_hdr) == 0u && PD_HDR_GET_TYPE(rx_hdr) == PD_CTRL_GOOD_CRC) {
            return FASTCHG_OK;
        }
        /* 1. E-Marker replies GoodCRC on SOP' */
        {
            uint8_t gcrc[6];
            uint16_t ghdr = PD_MAKE_HDR(PD_CTRL_GOOD_CRC, false, false, PD_SPEC_REV_3_0, rx_id, 0u, false);
            fastchg_put_le16(gcrc, ghdr);
            fastchg_put_le32(&gcrc[2], fastchg_crc32_pd_sw(gcrc, 2u));
            sim_enqueue_pkt(ep, FASTCHG_ORD_SOP_PRIME, gcrc, 6u);
        }
        /* 2. E-Marker Discover Identity ACK (5 VDOs: VDM Hdr + ID + Cert + Prod + Passive 50V/5A) */
        if (PD_HDR_GET_NDO(rx_hdr) >= 1u && PD_HDR_GET_TYPE(rx_hdr) == PD_DATA_VENDOR_DEFINED) {
            uint8_t ack[26];
            uint16_t ahdr = PD_MAKE_HDR(PD_DATA_VENDOR_DEFINED, false, false, PD_SPEC_REV_3_0, 0u, 5u, false);
            fastchg_put_le16(&ack[0], ahdr);
            fastchg_put_le32(&ack[2], PD_MAKE_SVDM_HDR(PD_SVID_PD_SID, PD_SVDM_VER_MAJ_2_X, PD_SVDM_VER_MIN_1, 0u, PD_SVDM_CMDT_ACK, PD_SVDM_CMD_DISC_ID));
            fastchg_put_le32(&ack[6], (3UL << 27) | 0x0483UL);
            fastchg_put_le32(&ack[10], 0u);
            fastchg_put_le32(&ack[14], 0x00010100UL);
            fastchg_put_le32(&ack[18], (3UL << 9) | (2UL << 5));
            fastchg_put_le32(&ack[22], fastchg_crc32_pd_sw(ack, 22u));
            sim_enqueue_pkt(ep, FASTCHG_ORD_SOP_PRIME, ack, 26u);
        }
        return FASTCHG_OK;
    }

    sim_enqueue_pkt(peer, sop, buf, len);
    return FASTCHG_OK;
}

static fastchg_status_t sim_pd_send_ord(void *ctx, fastchg_ordered_set_t ord)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    fastchg_port_t *peer_port = ep->bus->ports[1u - ep->side];
    if (ord == FASTCHG_ORD_HARD_RESET && peer_port != NULL) {
        fastchg_port_notify_isr(peer_port, FASTCHG_ISR_EVT_PD_HRST_RX);
    }
    return FASTCHG_OK;
}

static uint32_t sim_vbus_mv(void *ctx)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    return ep->bus->bus_vbus_mv;
}

static int32_t sim_ibus_ma(void *ctx)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    return ep->bus->bus_ibus_ma;
}

static void sim_vbus_disch(void *ctx, bool en)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->discharge_en = en;
    if (en && !ep->bus->ep[0].src_vbus_en && !ep->bus->ep[1].src_vbus_en) {
        ep->bus->bus_vbus_mv = 0u;
    }
}

static fastchg_status_t sim_src_set_vi(void *ctx, uint32_t mv, uint32_t ma)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->src_set_mv = mv;
    ep->src_set_ma = ma;
    if (ep->src_vbus_en) {
        ep->bus->bus_vbus_mv = mv;
        ep->bus->bus_ibus_ma = (int32_t)(ma / 2u);
    }
    return FASTCHG_OK;
}

static void sim_src_en(void *ctx, bool en)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->src_vbus_en = en;
    if (en) {
        ep->bus->bus_vbus_mv = (ep->src_set_mv > 0u) ? ep->src_set_mv : 5000u;
    } else if (!ep->bus->ep[1u - ep->side].src_vbus_en) {
        ep->bus->bus_vbus_mv = 0u;
        ep->bus->bus_ibus_ma = 0;
    }
}

static void sim_snk_en(void *ctx, bool en)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    ep->snk_path_en = en;
}

static int16_t sim_get_temp(void *ctx)
{
    sim_endpoint_t *ep = (sim_endpoint_t *)ctx;
    return ep->temp_deci_c;
}

void sim_bus_init(sim_bus_t *bus, bool emarker_50v_5a)
{
    for (size_t i = 0u; i < sizeof(*bus); ++i) {
        ((uint8_t *)bus)[i] = 0u;
    }
    bus->emarker_50v_5a = emarker_50v_5a;
    bus->ep[0].bus = bus;
    bus->ep[0].side = 0u;
    bus->ep[0].rp = FASTCHG_RP_3P0A;
    bus->ep[0].temp_deci_c = 280;
    bus->ep[1].bus = bus;
    bus->ep[1].side = 1u;
    bus->ep[1].rp = FASTCHG_RP_3P0A;
    bus->ep[1].temp_deci_c = 280;
}

void sim_bus_bind_port(sim_bus_t *bus, uint8_t side, fastchg_port_t *port, fastchg_hal_t *out_hal)
{
    bus->ports[side] = port;
    *out_hal = (fastchg_hal_t){0};
    out_hal->user_ctx               = &bus->ep[side];
    out_hal->get_time_ms            = sim_get_ms;
    out_hal->cc_get_state           = sim_cc_get;
    out_hal->cc_set_pull            = sim_cc_set_pull;
    out_hal->cc_set_rp_level        = sim_cc_set_rp;
    out_hal->vconn_enable           = sim_vconn_en;
    out_hal->pd_phy_send            = sim_pd_send;
    out_hal->pd_phy_send_ordered_set= sim_pd_send_ord;
    out_hal->vbus_get_mv            = sim_vbus_mv;
    out_hal->ibus_get_ma            = sim_ibus_ma;
    out_hal->vbus_discharge         = sim_vbus_disch;
    out_hal->src_set_vbus_mv_ma     = sim_src_set_vi;
    out_hal->src_enable_vbus        = sim_src_en;
    out_hal->snk_enable_path        = sim_snk_en;
    out_hal->get_temp_deci_c        = sim_get_temp;
}

void sim_bus_connect(sim_bus_t *bus, bool connected)
{
    bus->connected = connected;
    if (!connected) {
        bus->bus_vbus_mv = 0u;
        bus->bus_ibus_ma = 0;
    }
}

void sim_bus_pump(sim_bus_t *bus, uint32_t advance_ms)
{
    for (uint32_t step = 0u; step <= advance_ms; ++step) {
        if (step > 0u) {
            bus->now_ms++;
        }
        for (unsigned round = 0u; round < 16u; ++round) {
            bool any = false;
            for (uint8_t s = 0u; s < 2u; ++s) {
                sim_endpoint_t *ep = &bus->ep[s];
                while (ep->rx_count > 0u && bus->ports[s] != NULL) {
                    sim_pd_pkt_t pkt = ep->rx_q[ep->rx_head];
                    ep->rx_head = (uint8_t)((ep->rx_head + 1u) % SIM_MAX_QUEUE);
                    ep->rx_count--;
                    (void)fastchg_port_on_pd_rx_isr(bus->ports[s], pkt.sop,
                                                    pkt.buf, pkt.len, true, bus->now_ms);
                    any = true;
                }
            }
            for (uint8_t s = 0u; s < 2u; ++s) {
                if (bus->ports[s] != NULL) {
                    (void)fastchg_port_step(bus->ports[s], bus->now_ms);
                }
            }
            if (!any) {
                break;
            }
        }
    }
}
