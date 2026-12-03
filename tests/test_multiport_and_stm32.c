/**
 * @file test_multiport_and_stm32.c
 * @brief Verifies:
 *        1. Multi-Port Coordinator (140W Fixed Table, Zero-Reset & Zero-Fault
 *           Make-Before-Break 28V->20V across full 800ms EPR_Mode(EXIT)->SPR
 *           re-negotiation window, Pre-Attach Shared 5V Buck Lock 20V->5V with
 *           Zero OVP Fault, Automatic SVDM XID C-to-C Self-Loopback Guard,
 *           and Priority-Sorted Dual-Input Combining)
 *        2. Mock MMIO Register Verification across ALL 7 STM32 UCPD Families
 *           (incl. H5/N6 HSION bit0, H7RS/N6 RCC AHB3/AHB4 bits, TrustZone Secure
 *            GPDMA SECCFGR/SSEC/DSEC & L5 DMA TZ bits, and BIST CM2 UCPDEN toggle exit)
 *        3. 8,192-iteration Deterministic Malformed Frame Fuzzer (PRL + active PE + UFCS).
 */
#include <stdio.h>
#include <string.h>
#include "sim_bus.h"
#include "fastchg/crc.h"
#include "fastchg/stm32_ucpd_hal.h"
#include "../port/stm32_ucpd/stm32_ucpd_series.h"

#define TEST_ASSERT(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static unsigned g_checks = 0u;

static int test_multiport_coordinator(void)
{
    sim_bus_t bus0, bus1, loop_bus;
    fastchg_port_t src0, snk0, src1, snk1;
    fastchg_hal_t h_src0, h_snk0, h_src1, h_snk1;
    fastchg_key_store_t keys;
    fastchg_multiport_t mp;
    uint32_t min_vbus0_during_rebalance = 99999u;

    fastchg_key_store_init(&keys);
    sim_bus_init(&bus0, true);
    sim_bus_init(&bus1, true);
    sim_bus_bind_port(&bus0, 0u, &src0, &h_src0);
    sim_bus_bind_port(&bus0, 1u, &snk0, &h_snk0);
    sim_bus_bind_port(&bus1, 0u, &src1, &h_src1);
    sim_bus_bind_port(&bus1, 1u, &snk1, &h_snk1);

    (void)fastchg_api_open_source_or_drp(&src0, 0u, &h_src0, &keys, false, 140000u, 0x0483u, 1u, NULL, NULL);
    (void)fastchg_api_open_sink(&snk0, 1u, &h_snk0, &keys, 28000u, 5000u, true, NULL, NULL);
    (void)fastchg_api_open_source_or_drp(&src1, 2u, &h_src1, &keys, false, 100000u, 0x0483u, 2u, NULL, NULL);
    (void)fastchg_api_open_sink(&snk1, 3u, &h_snk1, &keys, 20000u, 5000u, false, NULL, NULL);

    fastchg_mp_init(&mp, 140000u, MP_POLICY_FIXED_TABLE, MP_INPUT_SINGLE_PRIO);
    (void)fastchg_mp_register_port(&mp, &src0, 0u, true, 0u, 140000u, 15000u);
    (void)fastchg_mp_register_port(&mp, &src1, 1u, true, 1u, 100000u, 15000u);

    /* 1. Port 0 attaches alone -> negotiates full 140W EPR (28V / 5A) and advertises 0 vendor SVIDs */
    sim_bus_pump(&bus0, 5u);
    sim_bus_connect(&bus0, true);
    for (uint32_t t = 0u; t < 400u; ++t) {
        sim_bus_pump(&bus0, 1u);
        (void)fastchg_mp_step(&mp, bus0.now_ms);
    }
    TEST_ASSERT(src0.pd_ext.local_svid_count == 0u);
    TEST_ASSERT(mp.slots[0].allocated_out_mw == 140000u);
    TEST_ASSERT(snk0.contract.voltage_mv == 28000u && snk0.contract.max_power_mw == 140000u);
    TEST_ASSERT(src0.contract.max_power_mw == 140000u);

    /* 2. Port 1 attaches -> Make-Before-Break shrinks Port 0 (28V->20V, 100W) via 7-slot
     *    EPR_Source_Cap + EPR_Mode(EXIT) + SPR Source_Cap across 800ms (>450ms tTypeCSinkWaitCap)
     *    with ZERO VBUS reset & ZERO OVP fault! */
    bus1.now_ms = bus0.now_ms;
    sim_bus_pump(&bus1, 1u);
    bus0.now_ms = bus1.now_ms;
    sim_bus_connect(&bus1, true);
    for (uint32_t t = 0u; t < 800u; ++t) {
        sim_bus_pump(&bus0, 1u);
        sim_bus_pump(&bus1, 1u);
        (void)fastchg_mp_step(&mp, bus0.now_ms);
        if (bus0.bus_vbus_mv < min_vbus0_during_rebalance) {
            min_vbus0_during_rebalance = bus0.bus_vbus_mv;
        }
    }
    TEST_ASSERT(min_vbus0_during_rebalance >= 20000u);
    TEST_ASSERT(!src0.pe.epr_mode_active && !snk0.pe.epr_mode_active);
    TEST_ASSERT(src0.pe.explicit_contract && snk0.pe.explicit_contract);
    TEST_ASSERT((src0.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
    TEST_ASSERT((snk0.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
    TEST_ASSERT(mp.slots[0].allocated_out_mw == 100000u);
    TEST_ASSERT(mp.slots[1].allocated_out_mw == 40000u);
    TEST_ASSERT(snk0.contract.voltage_mv == 20000u && snk0.contract.max_power_mw == 100000u);
    TEST_ASSERT(snk1.contract.voltage_mv == 20000u && snk1.contract.max_power_mw == 40000u);
    TEST_ASSERT(mp.total_allocated_out_mw == 140000u);

    /* 3. Shared Buck Rail Hot-Switch Prevention: Port A drops 20V->5V BEFORE Port B closes VBUS with ZERO fault! */
    {
        sim_bus_t sb0, sb1;
        fastchg_port_t sa, pa, sb, pb;
        fastchg_hal_t hsa, hpa, hsb, hpb;
        fastchg_multiport_t mp_shared;
        bool port_b_closed_while_hv = false;

        sim_bus_init(&sb0, false);
        sim_bus_init(&sb1, false);
        sim_bus_bind_port(&sb0, 0u, &sa, &hsa);
        sim_bus_bind_port(&sb0, 1u, &pa, &hpa);
        sim_bus_bind_port(&sb1, 0u, &sb, &hsb);
        sim_bus_bind_port(&sb1, 1u, &pb, &hpb);

        (void)fastchg_api_open_source_or_drp(&sa, 0u, &hsa, &keys, false, 60000u, 0x0483u, 3u, NULL, NULL);
        (void)fastchg_api_open_sink(&pa, 1u, &hpa, &keys, 20000u, 3000u, false, NULL, NULL);
        (void)fastchg_api_open_source_or_drp(&sb, 2u, &hsb, &keys, false, 60000u, 0x0483u, 4u, NULL, NULL);
        (void)fastchg_api_open_sink(&pb, 3u, &hpb, &keys, 20000u, 3000u, false, NULL, NULL);

        fastchg_mp_init(&mp_shared, 60000u, MP_POLICY_EQUAL, MP_INPUT_SINGLE_PRIO);
        (void)fastchg_mp_register_port(&mp_shared, &sa, 0u, false, 0u, 60000u, 15000u);
        (void)fastchg_mp_register_port(&mp_shared, &sb, 0u, false, 1u, 60000u, 15000u);

        sim_bus_pump(&sb0, 5u);
        sim_bus_connect(&sb0, true);
        for (uint32_t t = 0u; t < 300u; ++t) {
            sim_bus_pump(&sb0, 1u);
            (void)fastchg_mp_step(&mp_shared, sb0.now_ms);
        }
        TEST_ASSERT(sa.contract.voltage_mv == 20000u);

        sb1.now_ms = sb0.now_ms;
        sim_bus_pump(&sb1, 1u);
        sb0.now_ms = sb1.now_ms;
        sim_bus_connect(&sb1, true);
        for (uint32_t t = 0u; t < 300u; ++t) {
            sim_bus_pump(&sb0, 1u);
            sim_bus_pump(&sb1, 1u);
            (void)fastchg_mp_step(&mp_shared, sb0.now_ms);
            if (sb1.ep[0].src_vbus_en && sb0.bus_vbus_mv > 5500u) {
                port_b_closed_while_hv = true;
            }
        }
        TEST_ASSERT(!port_b_closed_while_hv);
        TEST_ASSERT((sa.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
        TEST_ASSERT((sb.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
        TEST_ASSERT(sb0.bus_vbus_mv == 5000u && sb1.bus_vbus_mv == 5000u);
        TEST_ASSERT(sa.contract.voltage_mv == 5000u && sb.contract.voltage_mv == 5000u);
    }

    /* 4. Automatic SVDM XID C-to-C Self-Loopback Detection between two local hub ports */
    {
        fastchg_port_t lp_src, lp_snk;
        fastchg_hal_t h_lsrc, h_lsnk;
        fastchg_multiport_t mp_loop;

        sim_bus_init(&loop_bus, false);
        sim_bus_bind_port(&loop_bus, 0u, &lp_src, &h_lsrc);
        sim_bus_bind_port(&loop_bus, 1u, &lp_snk, &h_lsnk);
        (void)fastchg_api_open_source_or_drp(&lp_src, 0u, &h_lsrc, &keys, false, 100000u, 0x0483u, 10u, NULL, NULL);
        (void)fastchg_api_open_sink(&lp_snk, 1u, &h_lsnk, &keys, 20000u, 3000u, false, NULL, NULL);

        fastchg_mp_init(&mp_loop, 100000u, MP_POLICY_PRIORITY, MP_INPUT_SINGLE_PRIO);
        (void)fastchg_mp_register_port(&mp_loop, &lp_src, 0u, true, 0u, 100000u, 15000u);
        (void)fastchg_mp_register_port(&mp_loop, &lp_snk, 1u, true, 1u, 100000u, 15000u);

        sim_bus_pump(&loop_bus, 5u);
        sim_bus_connect(&loop_bus, true);
        for (uint32_t t = 0u; t < 300u; ++t) {
            sim_bus_pump(&loop_bus, 1u);
            (void)fastchg_mp_step(&mp_loop, loop_bus.now_ms);
        }
        TEST_ASSERT(fastchg_interlock_has(&lp_src.interlock, FASTCHG_LOCK_LOOPBACK));
        TEST_ASSERT(fastchg_interlock_has(&lp_snk.interlock, FASTCHG_LOCK_LOOPBACK));
        TEST_ASSERT(!loop_bus.ep[0].src_vbus_en);
    }

    /* 5. Priority-Sorted Dual-Input Combining (Slot 1 rank=0 gets 100W first, Slot 0 rank=2 gets remaining 40W) */
    {
        fastchg_port_t in0, in1;
        fastchg_hal_t hin0, hin1;
        fastchg_multiport_t mp_in;

        memset(&hin0, 0, sizeof(hin0));
        memset(&hin1, 0, sizeof(hin1));
        (void)fastchg_api_open_sink(&in0, 0u, &hin0, &keys, 20000u, 5000u, false, NULL, NULL);
        (void)fastchg_api_open_sink(&in1, 1u, &hin1, &keys, 20000u, 5000u, false, NULL, NULL);
        in0.attached = true; in0.typec.state = TYPEC_ATTACHED_SNK; in0.pe.pwr_role = FASTCHG_ROLE_SNK;
        in1.attached = true; in1.typec.state = TYPEC_ATTACHED_SNK; in1.pe.pwr_role = FASTCHG_ROLE_SNK;
        in0.contract.max_power_mw = 100000u;
        in1.contract.max_power_mw = 100000u;

        fastchg_mp_init(&mp_in, 0u, MP_POLICY_EQUAL, MP_INPUT_DUAL_COMBINE);
        mp_in.max_combined_in_mw = 140000u;
        (void)fastchg_mp_register_port(&mp_in, &in0, 0u, true, 2u, 100000u, 15000u);
        (void)fastchg_mp_register_port(&mp_in, &in1, 1u, true, 0u, 100000u, 15000u);
        (void)fastchg_mp_step(&mp_in, 10u);
        TEST_ASSERT(mp_in.slots[1].allocated_in_mw == 100000u);
        TEST_ASSERT(mp_in.slots[0].allocated_in_mw == 40000u);
        TEST_ASSERT(mp_in.total_active_in_mw == 140000u);
    }
    return 0;
}

static int test_all_7_stm32_ucpd_families_mmio(void)
{
    uint32_t mock_ucpd[64];
    uint32_t mock_dma[256];
    uint32_t mock_dmamux[32];
    uint32_t mock_rcc[256];
    uint32_t mock_db[32];
    uint32_t mock_aes[256];
    uint32_t mock_crc[32];
    uint32_t mock_hash[256];
    stm32_ucpd_drv_t drv;

    for (unsigned fam = 0u; fam <= (unsigned)STM32_UCPD_FAM_N6; ++fam) {
        stm32_ucpd_port_cfg_t cfg;
        fastchg_hal_t hal;
        memset(&cfg, 0, sizeof(cfg));
        memset(&hal, 0, sizeof(hal));
        memset(mock_ucpd, 0, sizeof(mock_ucpd));
        memset(mock_dma, 0, sizeof(mock_dma));
        memset(mock_dmamux, 0, sizeof(mock_dmamux));
        memset(mock_rcc, 0, sizeof(mock_rcc));
        memset(mock_db, 0, sizeof(mock_db));

        if ((stm32_ucpd_family_t)fam == STM32_UCPD_FAM_N6) {
            mock_ucpd[UCPD_CR_OFFSET / 4u] = UCPD_CR_DBATTEN;
        }

        cfg.family                 = (stm32_ucpd_family_t)fam;
        cfg.ucpd_instance          = 1u;
        cfg.trustzone_secure       = (fam == (unsigned)STM32_UCPD_FAM_L5 || fam == (unsigned)STM32_UCPD_FAM_U5);
        cfg.dma_rx_channel         = 1u;
        cfg.dma_tx_channel         = 2u;
        cfg.hclk_hz                = 160000000UL;
        cfg.ucpd_base_override     = (uintptr_t)mock_ucpd;
        cfg.dma_base_override      = (uintptr_t)mock_dma;
        cfg.dmamux_base_override   = (uintptr_t)mock_dmamux;
        cfg.rcc_base_override      = (uintptr_t)mock_rcc;
        cfg.pwr_or_syscfg_override = (uintptr_t)mock_db;

        TEST_ASSERT(stm32_ucpd_phy_init(&drv, &cfg, NULL) == FASTCHG_OK);
        TEST_ASSERT((mock_ucpd[UCPD_CFG1_OFFSET / 4u] & UCPD_CFG1_UCPDEN) != 0u);
        TEST_ASSERT(((mock_ucpd[UCPD_CFG1_OFFSET / 4u] >> UCPD_CFG1_PSC_SHIFT) & 0x07u) == 1u);
        TEST_ASSERT((mock_ucpd[UCPD_CFG1_OFFSET / 4u] & 0x3Fu) == 13u);

        /* Verify HSION bit 0 on H5/H7RS/N6 vs bit 8 on G0/G4/L5/U5 */
        if (fam >= (unsigned)STM32_UCPD_FAM_H5) {
            TEST_ASSERT((mock_rcc[0] & (1UL << 0)) != 0u);
            TEST_ASSERT((mock_rcc[0] & (1UL << 8)) == 0u);
        } else {
            TEST_ASSERT((mock_rcc[0] & (1UL << 8)) != 0u);
        }

        stm32_ucpd_phy_bind_hal(&drv, &hal);
        hal.vconn_enable(hal.user_ctx, 2u, true);
        TEST_ASSERT((mock_ucpd[UCPD_CR_OFFSET / 4u] & UCPD_CR_CC2VCONNEN) != 0u);
        TEST_ASSERT((mock_ucpd[UCPD_CR_OFFSET / 4u] & UCPD_CR_CC2ENABLE) == 0u);

        /* Verify BIST Carrier Mode 2 enter & UCPDEN-toggle exit */
        hal.pd_phy_bist_cm2(hal.user_ctx, true);
        TEST_ASSERT((mock_ucpd[UCPD_CR_OFFSET / 4u] & UCPD_CR_TXMODE_MASK) == UCPD_CR_TXMODE_BIST_CM2);
        hal.pd_phy_bist_cm2(hal.user_ctx, false);
        TEST_ASSERT((mock_ucpd[UCPD_CR_OFFSET / 4u] & UCPD_CR_TXMODE_MASK) == 0u);
        TEST_ASSERT((mock_ucpd[UCPD_CFG1_OFFSET / 4u] & UCPD_CFG1_UCPDEN) != 0u);

        if ((stm32_ucpd_family_t)fam == STM32_UCPD_FAM_L5) {
            TEST_ASSERT((MMIO32((uintptr_t)mock_dma + DMA_CCR_OFFSET(1u)) & DMA_CCR_TZ_SECURE_ALL) == DMA_CCR_TZ_SECURE_ALL);
        }
        if ((stm32_ucpd_family_t)fam == STM32_UCPD_FAM_U5) {
            uintptr_t gch_rx = GPDMA_CH_BASE((uintptr_t)mock_dma, 1u);
            TEST_ASSERT((mock_dma[GPDMA_SECCFGR_OFFSET / 4u] & (1UL << 1)) != 0u);
            TEST_ASSERT((MMIO32(gch_rx + GPDMA_CTR1_OFFSET) & (GPDMA_CTR1_SSEC | GPDMA_CTR1_DSEC)) ==
                        (GPDMA_CTR1_SSEC | GPDMA_CTR1_DSEC));
        }
        if ((stm32_ucpd_family_t)fam == STM32_UCPD_FAM_N6) {
            TEST_ASSERT((mock_ucpd[UCPD_CR_OFFSET / 4u] & UCPD_CR_DBATTEN) == 0u);
        }
    }

    /* Verify H7RS & N6 HW Accelerator RCC bits & non-crypto STM32H563 fallback */
    {
        stm32_hw_accel_ctx_t acc;
        fastchg_hal_t hal;
        uint8_t key16[16] = {0}, out16[16] = {0};

        memset(&hal, 0, sizeof(hal));
        memset(mock_rcc, 0, sizeof(mock_rcc));
        memset(mock_crc, 0, sizeof(mock_crc));
        memset(mock_hash, 0, sizeof(mock_hash));
        stm32_hw_accel_init(&acc, STM32_UCPD_FAM_H7RS, false,
                            (uintptr_t)mock_rcc, (uintptr_t)mock_crc, (uintptr_t)mock_hash, 0u, 0u);
        TEST_ASSERT((mock_rcc[0x140u / 4u] & (1UL << 19)) != 0u);
        TEST_ASSERT((mock_rcc[0x158u / 4u] & (1UL << 1)) != 0u);

        memset(mock_rcc, 0, sizeof(mock_rcc));
        stm32_hw_accel_init(&acc, STM32_UCPD_FAM_N6, true,
                            (uintptr_t)mock_rcc, (uintptr_t)mock_crc, (uintptr_t)mock_hash, 0u, 0u);
        TEST_ASSERT((mock_rcc[0x25Cu / 4u] & (1UL << 19)) != 0u);
        TEST_ASSERT((mock_rcc[0x258u / 4u] & (1UL << 1)) != 0u);
        TEST_ASSERT(mock_rcc[0x24Cu / 4u] == 0u);

        memset(mock_aes, 0, sizeof(mock_aes));
        memset(mock_rcc, 0, sizeof(mock_rcc));
        stm32_ucpd_phy_bind_hal(&drv, &hal);
        stm32_hw_accel_init(&acc, STM32_UCPD_FAM_H5, false,
                            (uintptr_t)mock_rcc, 0u, 0u, (uintptr_t)mock_aes, 0u);
        stm32_hw_accel_bind_hal(&acc, &hal);
        TEST_ASSERT(hal.user_ctx == &drv);
        TEST_ASSERT(hal.accel_ctx == &acc);
        TEST_ASSERT(!acc.aes_verified);
        TEST_ASSERT(!stm32_hw_aes128_ecb(&acc, key16, key16, out16));
    }
    return 0;
}

static int test_fuzz_wire_frames(void)
{
    fastchg_port_t port;
    fastchg_hal_t hal;
    fastchg_key_store_t keys;
    uint32_t prng = 0xC0FFEE01UL;
    uint8_t raw[64] = { 0u };

    memset(&hal, 0, sizeof(hal));
    fastchg_key_store_init(&keys);
    (void)fastchg_api_open_sink(&port, 0u, &hal, &keys, 20000u, 5000u, true, NULL, NULL);
    port.attached = true;
#if FASTCHG_ENABLE_PD
    pd_pe_on_attach(&port.pe, &port.prl, &port.hal,
                    FASTCHG_ROLE_SNK, FASTCHG_DATA_UFP, 1u, false, 0u);
    port.pe.state             = PE_SNK_READY;
    port.pe.explicit_contract = true;
#endif

    for (unsigned iter = 0u; iter < 8192u; ++iter) {
        uint16_t flen;
#if FASTCHG_ENABLE_PD
        if ((iter & 63u) == 0u) {
            port.pe.state             = PE_SNK_READY;
            port.pe.explicit_contract = true;
        }
#endif
        prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5;
        flen = (uint16_t)(prng % 60u);
        for (uint16_t i = 0u; i < flen; ++i) {
            prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5;
            raw[i] = (uint8_t)(prng & 0xFFu);
        }
        if (flen >= 6u && (iter & 1u) != 0u) {
            uint32_t c = fastchg_crc32_pd_sw(raw, (size_t)(flen - 4u));
            raw[flen - 4u] = (uint8_t)(c & 0xFFu);
            raw[flen - 3u] = (uint8_t)((c >> 8) & 0xFFu);
            raw[flen - 2u] = (uint8_t)((c >> 16) & 0xFFu);
            raw[flen - 1u] = (uint8_t)((c >> 24) & 0xFFu);
        }
        (void)fastchg_port_on_pd_rx_isr(&port, FASTCHG_ORD_SOP, raw, flen, true, iter);
        (void)ufcs_parse_frame(raw, flen, NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    }
    TEST_ASSERT(port.initialized);
    return 0;
}

int main(void)
{
    if (test_multiport_coordinator() != 0)          { return 1; }
    if (test_all_7_stm32_ucpd_families_mmio() != 0) { return 1; }
    if (test_fuzz_wire_frames() != 0)               { return 1; }
    printf("PASS: test_multiport_and_stm32 (%u assertions + 8192 fuzz frames)\n", g_checks);
    return 0;
}
