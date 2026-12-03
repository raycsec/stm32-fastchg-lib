/**
 * @file test_vendors_and_dpdm.c
 * @brief End-to-End Bidirectional Sink <-> Source Verification for All 5
 *        Proprietary Protocols (Xiaomi 120W/210W, OPPO SuperVOOC 100W VDM &
 *        65W 2-Wire 4-Round CMAC, vivo SFC 120W, Huawei SCP 66W VDM & 1-Wire,
 *        Motorola 140W EPR), UFCS 2.0 Framing, and Active `FASTCHG_LOCK_SHARED_5V`
 *        Source Clamping + `FASTCHG_LOCK_DIRECT_CHARGE` Auto-Clear.
 */
#include <stdio.h>
#include "sim_bus.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"

#define TEST_ASSERT(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static unsigned g_checks = 0u;

static const uint8_t k_test_key[16] = {
    0x10u,0x21u,0x32u,0x43u,0x54u,0x65u,0x76u,0x87u,
    0x98u,0xA9u,0xBAu,0xCBu,0xDCu,0xEDu,0xFEu,0x0Fu
};

static int test_xiaomi_120w_and_210w_pair(void)
{
    sim_bus_t bus;
    fastchg_port_t src_port, snk_port;
    fastchg_hal_t src_hal, snk_hal;
    fastchg_key_store_t keys;

    fastchg_key_store_init(&keys);
    (void)fastchg_key_store_set(&keys, FASTCHG_KEY_XIAOMI, 1u, k_test_key, 16u);

    sim_bus_init(&bus, true);
    sim_bus_bind_port(&bus, 0u, &src_port, &src_hal);
    sim_bus_bind_port(&bus, 1u, &snk_port, &snk_hal);

    (void)fastchg_api_open_source_or_drp(&src_port, 0u, &src_hal, &keys,
                                         false, 210000u, PD_SVID_XIAOMI, 0x0210u, NULL, NULL);
    (void)fastchg_api_open_sink(&snk_port, 1u, &snk_hal, &keys,
                                20000u, 5000u, false, NULL, NULL);

    sim_bus_pump(&bus, 5u);
    sim_bus_connect(&bus, true);
    sim_bus_pump(&bus, 130u); /* Wait attach + SOP' cable probe */

    /* 1. 6A cable -> unlocks 120W (20V / 6A) */
    src_port.cable.present = true;
    src_port.cable.max_ibus_ma = 6000u;
    snk_port.cable = src_port.cable;

    sim_bus_pump(&bus, 380u);
    TEST_ASSERT(snk_port.contract.auth_verified);
    TEST_ASSERT(snk_port.contract.proto == FASTCHG_PROTO_MI_HYPER_120W);
    TEST_ASSERT(snk_port.contract.voltage_mv == 20000u);
    TEST_ASSERT(snk_port.contract.current_ma == 6000u);

    /* 2. Upgrade to 10A HyperCharge cable -> dual-track 210W (6.35A PPS RDO + 10.5A UVDM) */
    src_port.cable.max_ibus_ma = 10500u;
    snk_port.cable = src_port.cable;
    sim_bus_pump(&bus, 250u);
    TEST_ASSERT(snk_port.contract.proto == FASTCHG_PROTO_MI_HYPER_210W);
    TEST_ASSERT(snk_port.contract.current_ma == 10500u);
    TEST_ASSERT(src_port.contract.proto == FASTCHG_PROTO_MI_HYPER_210W);
    TEST_ASSERT(fastchg_interlock_has(&src_port.interlock, FASTCHG_LOCK_DIRECT_CHARGE));

    /* 3. Direct FASTCHG_LOCK_SHARED_5V on Source self-clamps to 5V/3A & clears DIRECT_CHARGE */
    fastchg_interlock_set(&src_port.interlock, FASTCHG_LOCK_SHARED_5V);
    sim_bus_pump(&bus, 120u);
    TEST_ASSERT(!fastchg_interlock_has(&src_port.interlock, FASTCHG_LOCK_DIRECT_CHARGE));
    TEST_ASSERT((src_port.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
    TEST_ASSERT(bus.bus_vbus_mv <= 5000u);
    TEST_ASSERT(src_port.contract.voltage_mv <= 5000u && src_port.contract.current_ma <= 3000u);
    return 0;
}

static int test_oppo_vivo_scp_moto_pd_vdm_pairs(void)
{
    struct {
        fastchg_key_slot_t key_slot;
        uint16_t           vid;
        uint32_t           src_mw;
        uint16_t           cable_ma;
        bool               vooc_id;
        fastchg_proto_t    first_p;
        fastchg_proto_t    last_p;
        fastchg_proto_t    expected_proto;
    } cases[4] = {
        { FASTCHG_KEY_VOOC, PD_SVID_OPPO_VOOC, 100000u, 6500u, true,
          FASTCHG_PROTO_VOOC_20W, FASTCHG_PROTO_SUPERVOOC_240W, FASTCHG_PROTO_SUPERVOOC_100W },
        { FASTCHG_KEY_VIVO, PD_SVID_VIVO,      120000u, 6000u, false,
          FASTCHG_PROTO_VIVO_FC_22P5W, FASTCHG_PROTO_VIVO_SFC_200W, FASTCHG_PROTO_VIVO_SFC_120W },
        { FASTCHG_KEY_SCP,  PD_SVID_HUAWEI,     66000u, 6000u, false,
          FASTCHG_PROTO_SCP_LV, FASTCHG_PROTO_SCP_HV, FASTCHG_PROTO_SCP_HV },
        { FASTCHG_KEY_MOTO, PD_SVID_MOTOROLA,  140000u, 6500u, false,
          FASTCHG_PROTO_MOTO_TURBO_68W, FASTCHG_PROTO_MOTO_TURBO_140W, FASTCHG_PROTO_MOTO_TURBO_140W }
    };

    for (unsigned c = 0u; c < 4u; ++c) {
        sim_bus_t bus;
        fastchg_port_t src_port, snk_port;
        fastchg_hal_t src_hal, snk_hal;
        fastchg_key_store_t keys;
        uint64_t mask = 0ULL;

        fastchg_key_store_init(&keys);
        (void)fastchg_key_store_set(&keys, cases[c].key_slot, 1u, k_test_key, 16u);
        for (unsigned p = (unsigned)cases[c].first_p; p <= (unsigned)cases[c].last_p; ++p) {
            mask |= FASTCHG_PROTO_BIT(p);
        }

        sim_bus_init(&bus, true);
        sim_bus_bind_port(&bus, 0u, &src_port, &src_hal);
        sim_bus_bind_port(&bus, 1u, &snk_port, &snk_hal);

        (void)fastchg_api_open_source_or_drp(&src_port, 0u, &src_hal, &keys,
                                             false, cases[c].src_mw, cases[c].vid, 1u, NULL, NULL);
        (void)fastchg_api_open_sink(&snk_port, 1u, &snk_hal, &keys,
                                    20000u, 5000u, true, NULL, NULL);

        sim_bus_pump(&bus, 5u);
        sim_bus_connect(&bus, true);
        sim_bus_pump(&bus, 130u);

        snk_port.scanner.enabled_protos = mask;
        src_port.cable.present          = true;
        src_port.cable.epr_capable      = true;
        src_port.cable.max_vbus_mv      = 50000u;
        src_port.cable.max_ibus_ma      = cases[c].cable_ma;
        src_port.cable.vooc_special_id  = cases[c].vooc_id;
        snk_port.cable                  = src_port.cable;

        sim_bus_pump(&bus, 480u);
        TEST_ASSERT(snk_port.contract.proto == cases[c].expected_proto);

        /* Verify direct FASTCHG_LOCK_SHARED_5V on Source across 600ms periodic Sink heartbeats */
        fastchg_interlock_set(&src_port.interlock, FASTCHG_LOCK_SHARED_5V);
        sim_bus_pump(&bus, 600u);
        TEST_ASSERT(!fastchg_interlock_has(&src_port.interlock, FASTCHG_LOCK_DIRECT_CHARGE));
        TEST_ASSERT((src_port.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
        TEST_ASSERT((snk_port.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
        TEST_ASSERT(bus.bus_vbus_mv <= 5000u);
        TEST_ASSERT(src_port.contract.voltage_mv <= 5000u && src_port.contract.current_ma <= 3000u);
    }
    return 0;
}

/* Mock 2-Wire SuperVOOC Bus connecting VOOC Sink <-> VOOC Source */
typedef struct {
    uint16_t snk_to_src;
    uint16_t src_to_snk;
    bool     has_req;
    bool     has_resp;
    uint32_t src_vbus_mv;
    uint32_t src_ibus_ma;
    fastchg_vendor_arena_t *src_arena;
    fastchg_interlock_t    *src_il;
    const fastchg_key_store_t *keys;
    fastchg_hal_t          *src_hal;
} mock_vooc_wire_t;

static fastchg_status_t mock_vooc_set_vbus(void *ctx, uint32_t mv, uint32_t ma)
{
    mock_vooc_wire_t *w = (mock_vooc_wire_t *)ctx;
    w->src_vbus_mv = mv;
    w->src_ibus_ma = ma;
    return FASTCHG_OK;
}

static bool mock_vooc_bat_tel(void *ctx, fastchg_bat_telemetry_t *out)
{
    (void)ctx;
    out->vbat_mv     = 8200u;
    out->ibat_ma     = 5000;
    out->tbat_deci_c = 300;
    out->soc_pct     = 50u;
    out->cell_count  = 2u;
    out->max_vbat_mv = 8900u;
    out->max_ibat_ma = 6500u;
    return true;
}

static fastchg_status_t mock_vooc_tw_xfer(void *ctx, bool is_source,
                                          uint16_t tx_word10, uint16_t *rx_word10,
                                          uint32_t timeout_us)
{
    mock_vooc_wire_t *w = (mock_vooc_wire_t *)ctx;
    (void)timeout_us;
    if (!is_source) {
        fastchg_proto_t sp = FASTCHG_PROTO_NONE;
        uint32_t smv = 0u, sma = 0u;
        w->snk_to_src = tx_word10;
        w->has_req    = true;
        w->has_resp   = false;
        (void)vendor_vooc_step(w->src_arena, NULL, NULL, w->src_hal, w->src_il,
                               w->keys, NULL, true, 10u, &sp, &smv, &sma);
        *rx_word10 = w->has_resp ? w->src_to_snk : (uint16_t)(65u / 5u);
        return FASTCHG_OK;
    }
    if (w->has_req) {
        w->has_req    = false;
        w->src_to_snk = tx_word10;
        w->has_resp   = true;
        *rx_word10    = w->snk_to_src;
        return FASTCHG_OK;
    }
    w->src_to_snk = tx_word10;
    w->has_resp   = true;
    *rx_word10    = 0u;
    return FASTCHG_OK;
}

/* Mock 1-Wire Huawei SCP Source Responder */
typedef struct {
    uint32_t set_mv;
    uint32_t set_ma;
} mock_scp_wire_t;

static fastchg_status_t mock_scp_ow_xfer(void *ctx, uint8_t phy_proto,
                                         const uint8_t *tx, uint16_t tx_len,
                                         uint8_t *rx, uint16_t rx_max,
                                         uint16_t *rx_actual, uint32_t timeout_us)
{
    mock_scp_wire_t *m = (mock_scp_wire_t *)ctx;
    (void)phy_proto;
    (void)rx_max;
    (void)timeout_us;
    if (tx == NULL || tx_len < 3u || rx == NULL || rx_actual == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    if (tx[0] == SCP_CMD_SBRRD) {
        uint8_t val = 0u;
        if (tx[1] == SCP_REG_ADP_TYPE0)   { val = 0x10u; }
        if (tx[1] == SCP_REG_MAX_PWR)     { val = 66u;   }
        if (tx[1] == SCP_REG_CABLE_R)     { val = 50u;   } /* 100 mOhm -> 7A capable */
        if (tx[1] == SCP_REG_INSIDE_TEMP) { val = 35u;   }
        rx[0] = SCP_ACK_OK;
        rx[1] = val;
        rx[2] = fastchg_crc8_scp(rx, 2u);
        *rx_actual = 3u;
        return FASTCHG_OK;
    }
    if (tx[0] == SCP_CMD_MBRWR && tx_len == 8u && tx[2] == 4u &&
        fastchg_crc8_scp(tx, 7u) == tx[7]) {
        m->set_mv = ((uint32_t)tx[3] << 8) | tx[4];
        m->set_ma = ((uint32_t)tx[5] << 8) | tx[6];
        rx[0] = SCP_ACK_OK;
        rx[1] = fastchg_crc8_scp(rx, 1u);
        *rx_actual = 2u;
        return FASTCHG_OK;
    }
    return FASTCHG_ERR_CRC;
}

static int test_vooc_2wire_scp_1wire_and_ufcs_20(void)
{
    /* 1. 2-Wire SuperVOOC 65W Sink <-> Source 4-round 32-bit CMAC + Closed-Loop VBAT */
    {
        mock_vooc_wire_t vw = {0};
        fastchg_hal_t snk_hal = {0}, src_hal = {0};
        fastchg_interlock_t snk_il, src_il;
        fastchg_vendor_arena_t snk_arena, src_arena;
        fastchg_key_store_t keys;
        fastchg_proto_t vp = FASTCHG_PROTO_NONE;
        uint32_t vmv = 0u, vma = 0u;

        fastchg_key_store_init(&keys);
        (void)fastchg_key_store_set(&keys, FASTCHG_KEY_VOOC, 1u, k_test_key, 16u);
        fastchg_interlock_init(&snk_il);
        fastchg_interlock_init(&src_il);

        vw.src_arena = &src_arena;
        vw.src_il    = &src_il;
        vw.keys      = &keys;
        vw.src_hal   = &src_hal;

        snk_hal.user_ctx          = &vw;
        snk_hal.twowire_vooc_xfer = mock_vooc_tw_xfer;
        snk_hal.get_bat_telemetry = mock_vooc_bat_tel;
        src_hal.user_ctx          = &vw;
        src_hal.twowire_vooc_xfer = mock_vooc_tw_xfer;
        src_hal.src_set_vbus_mv_ma= mock_vooc_set_vbus;

        vendor_vooc_start(&src_arena, &src_il, FASTCHG_ROLE_SRC, false, 65u, 0u);
        vendor_vooc_start(&snk_arena, &snk_il, FASTCHG_ROLE_SNK, false, 65u, 0u);

        /* Inquire + 4 CMAC rounds + Closed-Loop VBAT step */
        for (unsigned step = 0u; step < 6u; ++step) {
            (void)vendor_vooc_step(&snk_arena, NULL, NULL, &snk_hal, &snk_il,
                                   &keys, NULL, false, step * 10u, &vp, &vmv, &vma);
        }
        TEST_ASSERT(snk_arena.vooc.auth_ok && src_arena.vooc.auth_ok);
        TEST_ASSERT(vp == FASTCHG_PROTO_SUPERVOOC_65W);
        TEST_ASSERT(vmv == 10000u && vma == 6500u);
        TEST_ASSERT(vw.src_vbus_mv == 8550u && vw.src_ibus_ma == 6500u);
        TEST_ASSERT(fastchg_interlock_has(&src_il, FASTCHG_LOCK_DIRECT_CHARGE));

        /* Assert SHARED_5V on 2-Wire Source clamps VBUS/IBUS <= 5000mV/3000mA & clears DIRECT_CHARGE */
        fastchg_interlock_set(&src_il, FASTCHG_LOCK_SHARED_5V);
        (void)vendor_vooc_step(&snk_arena, NULL, NULL, &snk_hal, &snk_il,
                               &keys, NULL, false, 70u, &vp, &vmv, &vma);
        TEST_ASSERT(vw.src_vbus_mv == 5000u && vw.src_ibus_ma == 3000u);
        TEST_ASSERT(!fastchg_interlock_has(&src_il, FASTCHG_LOCK_DIRECT_CHARGE));
    }

    /* 2. Multi-step 1-Wire Huawei SCP 66W + IR-drop comp + Shared-5V clamp to 5000mV / 3000mA */
    {
        mock_scp_wire_t mw = {0};
        fastchg_hal_t hal = {0};
        fastchg_interlock_t il;
        fastchg_vendor_arena_t arena;
        fastchg_cable_info_t cable = {0};
        fastchg_proto_t vp = FASTCHG_PROTO_NONE;
        uint32_t vmv = 0u, vma = 0u;

        hal.user_ctx = &mw;
        hal.onewire_transceive = mock_scp_ow_xfer;
        fastchg_interlock_init(&il);

        vendor_scp_start(&arena, &il, FASTCHG_ROLE_SNK, false, 66u, 0u);
        (void)vendor_scp_step(&arena, NULL, NULL, &hal, &il, NULL, &cable, false, 250, 10u, &vp, &vmv, &vma);
        (void)vendor_scp_step(&arena, NULL, NULL, &hal, &il, NULL, &cable, false, 250, 25u, &vp, &vmv, &vma);

        TEST_ASSERT(vp == FASTCHG_PROTO_SCP_HV);
        TEST_ASSERT(vma == 6000u);
        TEST_ASSERT(vmv == 11450u && mw.set_mv == 11450u);
        TEST_ASSERT(fastchg_interlock_has(&il, FASTCHG_LOCK_DIRECT_CHARGE));

        /* Assert SHARED_5V dynamically writes exact 5000mV / 3000mA & clears DIRECT_CHARGE */
        fastchg_interlock_set(&il, FASTCHG_LOCK_SHARED_5V);
        (void)vendor_scp_step(&arena, NULL, NULL, &hal, &il, NULL, &cable, false, 250, 50u, &vp, &vmv, &vma);
        TEST_ASSERT(vmv == 5000u && mw.set_mv == 5000u && vp == FASTCHG_PROTO_SCP_LV);
        TEST_ASSERT(vma == 3000u && mw.set_ma == 3000u);
        TEST_ASSERT(!fastchg_interlock_has(&il, FASTCHG_LOCK_DIRECT_CHARGE));
    }

    /* 3. UFCS 2.0 Control / Data / 2-Byte Vendor Frame Codec & Reserved-Type Rejection */
    {
        uint8_t buf[64];
        uint8_t payload[8] = { 0x10u, 0u, 0u, 0u, 0x04u, 0x4Cu, 0x01u, 0xF4u };
        uint16_t len = ufcs_build_frame(UFCS_ADDR_SOURCE, 3u, UFCS_VER_2_0,
                                        UFCS_MSG_DATA, UFCS_DATA_REQUEST,
                                        payload, 8u, buf, sizeof(buf));
        uint8_t addr = 0u, mnum = 0u, rev = 0u, mtype = 0u, cmd = 0u, plen = 0u;
        const uint8_t *out_p = NULL;

        TEST_ASSERT(len == 13u);
        TEST_ASSERT(ufcs_parse_frame(buf, len, &addr, &mnum, &rev, &mtype, &cmd, &out_p, &plen));
        TEST_ASSERT(addr == UFCS_ADDR_SOURCE && mnum == 3u && rev == UFCS_VER_2_0);
        TEST_ASSERT(mtype == UFCS_MSG_DATA && cmd == UFCS_DATA_REQUEST && plen == 8u);

        /* Reserved mtype=5 MUST be rejected even with recalculated CRC */
        buf[1] = (uint8_t)((buf[1] & 0xF8u) | 0x05u);
        buf[len - 1u] = fastchg_crc8_ufcs(buf, (size_t)(len - 1u));
        TEST_ASSERT(!ufcs_parse_frame(buf, len, &addr, &mnum, &rev, &mtype, &cmd, &out_p, &plen));

        /* Vendor message (2B Vendor ID + 1B Length => 6 + plen bytes) */
        len = ufcs_build_vendor_frame(UFCS_ADDR_SOURCE, 5u, UFCS_VER_2_0, 0x2717u,
                                      payload, 4u, buf, sizeof(buf));
        TEST_ASSERT(len == 10u);
        TEST_ASSERT(ufcs_parse_frame(buf, len, &addr, &mnum, &rev, &mtype, NULL, &out_p, &plen));
        TEST_ASSERT(mtype == UFCS_MSG_VENDOR && plen == 4u);
    }

    /* 4. UFCS Source active step-down & DIRECT_CHARGE clear on FASTCHG_LOCK_SHARED_5V */
    {
        mock_vooc_wire_t uw = {0};
        fastchg_hal_t uhal = {0};
        fastchg_interlock_t uil;
        dpdm_engine_t ueng;

        uhal.user_ctx          = &uw;
        uhal.src_set_vbus_mv_ma= mock_vooc_set_vbus;
        fastchg_interlock_init(&uil);
        dpdm_engine_init(&ueng, FASTCHG_ROLE_SRC);
        ueng.negotiated_mv = 11000u;
        ueng.negotiated_ma = 4500u;
        fastchg_interlock_set(&uil, FASTCHG_LOCK_DIRECT_CHARGE | FASTCHG_LOCK_SHARED_5V);

        (void)dpdm_engine_step(&ueng, &uhal, &uil, NULL, NULL, 250, 10u);
        TEST_ASSERT(ueng.negotiated_mv == 5000u && ueng.negotiated_ma == 3000u);
        TEST_ASSERT(uw.src_vbus_mv == 5000u && uw.src_ibus_ma == 3000u);
        TEST_ASSERT(!fastchg_interlock_has(&uil, FASTCHG_LOCK_DIRECT_CHARGE));
    }
    return 0;
}

int main(void)
{
    if (test_xiaomi_120w_and_210w_pair()        != 0) { return 1; }
    if (test_oppo_vivo_scp_moto_pd_vdm_pairs()  != 0) { return 1; }
    if (test_vooc_2wire_scp_1wire_and_ufcs_20() != 0) { return 1; }
    printf("PASS: test_vendors_and_dpdm (%u assertions)\n", g_checks);
    return 0;
}
