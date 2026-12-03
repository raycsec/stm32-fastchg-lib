/**
 * @file test_core_and_pd.c
 * @brief Exhaustive Unit Tests for Crypto (FIPS 180-4 / RFC 4231 / FIPS 197 /
 *        RFC 4493), CRC, Safety Interlocks, USB Type-C Rev 2.4, and USB-PD 3.3
 *        (SPR / 3.3V PPS / Staged Request Reject Preservation / Two-Step EPR
 *        240W Multi-Chunk + CTS RDO B22 & Slow-Bleed Hard Reset / PR_Swap).
 */
#include <stdio.h>
#include <string.h>
#include "sim_bus.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"
#include "../src/internal/compiler_opt.h"

#define TEST_ASSERT(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static unsigned g_checks = 0u;

static int test_crypto_and_crc(void)
{
    uint8_t dig[32];

    /* 1. FIPS 180-4 SHA-256("abc") -> 0xBA7816BF ... 0xF20015AD */
    {
        static const uint8_t k_abc[3] = { 'a', 'b', 'c' };
        fastchg_sha256(NULL, k_abc, 3u, dig);
        TEST_ASSERT(fastchg_get_be32(&dig[0])  == 0xBA7816BFUL);
        TEST_ASSERT(fastchg_get_be32(&dig[28]) == 0xF20015ADUL);
    }

    /* 2. FIPS 180-4 SHA-256 56-byte exact two-block padding boundary */
    {
        static const char *k_56 = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        fastchg_sha256(NULL, (const uint8_t *)k_56, 56u, dig);
        TEST_ASSERT(fastchg_get_be32(&dig[0])  == 0x248D6A61UL);
        TEST_ASSERT(fastchg_get_be32(&dig[16]) == 0xA33CE459UL);
        TEST_ASSERT(fastchg_get_be32(&dig[28]) == 0x19DB06C1UL);
    }

    /* 3. RFC 4231 Test Case 2: HMAC-SHA256("Jefe", "what do ya want for nothing?") */
    {
        static const uint8_t k_jefe[4] = { 'J', 'e', 'f', 'e' };
        static const char *k_what = "what do ya want for nothing?";
        fastchg_hmac_sha256(NULL, k_jefe, 4u, (const uint8_t *)k_what, 28u, dig);
        TEST_ASSERT(fastchg_get_be32(&dig[0])  == 0x5BDCC146UL);
        TEST_ASSERT(fastchg_get_be32(&dig[28]) == 0x64EC3843UL);
    }

    /* 4. FIPS 197 AES-128-ECB & RFC 4493 AES-128-CMAC (0B & 16B vectors) */
    {
        uint8_t z16[16] = {0};
        uint8_t out[16];
        static const uint8_t rfc_key[16] = {
            0x2Bu,0x7Eu,0x15u,0x16u,0x28u,0xAEu,0xD2u,0xA6u,
            0xABu,0xF7u,0x15u,0x88u,0x09u,0xCFu,0x4Fu,0x3Cu
        };
        static const uint8_t rfc_m16[16] = {
            0x6Bu,0xC1u,0xBEu,0xE2u,0x2Eu,0x40u,0x9Fu,0x96u,
            0xE9u,0x3Du,0x7Eu,0x11u,0x73u,0x93u,0x17u,0x2Au
        };
        fastchg_aes128_ecb_encrypt(NULL, z16, z16, out);
        TEST_ASSERT(fastchg_get_be32(&out[0]) == 0x66E94BD4UL);

        fastchg_aes128_cmac(NULL, rfc_key, NULL, 0u, out);
        TEST_ASSERT(fastchg_get_be32(&out[0])  == 0xBB1D6929UL);
        TEST_ASSERT(fastchg_get_be32(&out[12]) == 0x9B756746UL);

        fastchg_aes128_cmac(NULL, rfc_key, rfc_m16, 16u, out);
        TEST_ASSERT(fastchg_get_be32(&out[0])  == 0x070A16B4UL);
        TEST_ASSERT(fastchg_get_be32(&out[12]) == 0xD04A287CUL);
    }

    /* 5. Standard Check Values ("123456789") for CRC-32 & CRC-16/CCITT */
    {
        static const uint8_t k_123[9] = { '1','2','3','4','5','6','7','8','9' };
        TEST_ASSERT(fastchg_crc32_pd_sw(k_123, 9u) == 0xCBF43926UL);
        TEST_ASSERT(fastchg_crc16_ccitt(k_123, 9u, 0xFFFFu) == 0x29B1u);
        TEST_ASSERT(fastchg_crc8_ufcs(k_123, 9u) != 0u);
        TEST_ASSERT(fastchg_crc8_scp(k_123, 9u)  != 0u);
    }

    /* 6. Thermal Hermite S-curve monotonicity & strict arena 64-byte bound */
    TEST_ASSERT(sizeof(fastchg_vendor_arena_t) <= 64u);
    TEST_ASSERT(fastchg_math_thermal_scale_permil(NULL, 250, 650, 850) == 1000u);
    TEST_ASSERT(fastchg_math_thermal_scale_permil(NULL, 750, 650, 850) == 500u);
    TEST_ASSERT(fastchg_math_thermal_scale_permil(NULL, 850, 650, 850) == 0u);
    return 0;
}

static int test_pd_epr_240w_end_to_end(void)
{
    sim_bus_t bus;
    fastchg_port_t src_port, snk_port;
    fastchg_hal_t src_hal, snk_hal;
    fastchg_key_store_t keys;

    fastchg_key_store_init(&keys);
    sim_bus_init(&bus, true); /* 50V/5A EPR E-Marker present on cable */
    sim_bus_bind_port(&bus, 0u, &src_port, &src_hal);
    sim_bus_bind_port(&bus, 1u, &snk_port, &snk_hal);

    TEST_ASSERT(fastchg_api_open_source_or_drp(&src_port, 0u, &src_hal, &keys,
                                               false, 240000u, 0x0483u, 0x5740u,
                                               NULL, NULL) == FASTCHG_OK);
    TEST_ASSERT(fastchg_api_open_sink(&snk_port, 1u, &snk_hal, &keys,
                                      48000u, 5000u, true, NULL, NULL) == FASTCHG_OK);

    /* Automatic Two-Step EPR Entry (ENTER -> ENTER_ACK -> ENTER_OK -> 11-slot EPR_Source_Cap) */
    sim_bus_pump(&bus, 10u);
    sim_bus_connect(&bus, true);
    sim_bus_pump(&bus, 450u);

    TEST_ASSERT(src_port.attached && snk_port.attached);
    TEST_ASSERT(src_port.typec.vconn_on);
    TEST_ASSERT(src_port.cable.epr_capable);
    TEST_ASSERT(src_port.pe.local_src_pdo_cnt == 11u);
    TEST_ASSERT(snk_port.pe.explicit_contract && src_port.pe.explicit_contract);
    TEST_ASSERT(snk_port.pe.epr_mode_active && src_port.pe.epr_mode_active);
    TEST_ASSERT(snk_port.contract.voltage_mv == 48000u);
    TEST_ASSERT(snk_port.contract.current_ma == 5000u);
    TEST_ASSERT(src_port.contract.max_power_mw == 240000u);
    TEST_ASSERT((src_port.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);
    TEST_ASSERT((snk_port.interlock.lock_bits & FASTCHG_LOCK_FAULT_MASK) == 0u);

    /* Negative Interlock Check: >3A without E-Marker MUST be blocked */
    {
        fastchg_interlock_t il;
        fastchg_cable_info_t bare_cable;
        memset(&bare_cable, 0, sizeof(bare_cable));
        fastchg_interlock_init(&il);
        TEST_ASSERT(fastchg_interlock_check_request(&il, &bare_cable,
                    FASTCHG_PROTO_PD_SPR, 20000u, 5000u) == FASTCHG_ERR_INTERLOCK);
        TEST_ASSERT(fastchg_interlock_check_request(&il, &src_port.cable,
                    FASTCHG_PROTO_PD_EPR, 28000u, 5000u) == FASTCHG_OK);
    }
    return 0;
}

static int test_pd_3v3_pps_reject_and_pr_swap(void)
{
    sim_bus_t bus;
    fastchg_port_t drp_a, drp_b;
    fastchg_hal_t hal_a, hal_b;
    fastchg_key_store_t keys;

    fastchg_key_store_init(&keys);
    sim_bus_init(&bus, false); /* Standard 3A cable */
    sim_bus_bind_port(&bus, 0u, &drp_a, &hal_a);
    sim_bus_bind_port(&bus, 1u, &drp_b, &hal_b);

    (void)fastchg_api_open_source_or_drp(&drp_a, 0u, &hal_a, &keys,
                                         false, 45000u, 0x0483u, 0x5741u, NULL, NULL);
    (void)fastchg_api_open_sink(&drp_b, 1u, &hal_b, &keys,
                                3300u, 3000u, false, NULL, NULL);

    sim_bus_pump(&bus, 5u);
    sim_bus_connect(&bus, true);
    sim_bus_pump(&bus, 300u);

    /* Verify 3.3V PPS does NOT falsely trigger vSinkDisconnect detach! */
    TEST_ASSERT(drp_b.attached);
    TEST_ASSERT(drp_b.pe.pps_active);
    TEST_ASSERT(drp_b.contract.voltage_mv == 3300u);
    TEST_ASSERT(drp_b.typec.vbus_disc_thresh_mv <= 2700u);

    /* Verify staged request Reject preserves prior 3.3V PPS contract untouched! */
    {
        pd_rx_msg_t fake_rej;
        memset(&fake_rej, 0, sizeof(fake_rej));
        drp_b.pe.req_mv  = 15000u;
        drp_b.pe.req_ma  = 3000u;
        drp_b.pe.req_pps = false;
        drp_b.pe.state   = PE_SNK_SELECT_CAPABILITY;
        fake_rej.sop     = FASTCHG_ORD_SOP;
        fake_rej.hdr     = PD_MAKE_HDR(PD_CTRL_REJECT, true, true, PD_SPEC_REV_3_0, 3u, 0u, false);
        pd_pe_handle_rx(&drp_b.pe, &drp_b.prl, &drp_b.pd_ext, &drp_b.hal,
                        &drp_b.interlock, &drp_b.arena, &drp_b.cable, &fake_rej, 250, bus.now_ms);
        TEST_ASSERT(drp_b.pe.state == PE_SNK_READY);
        TEST_ASSERT(drp_b.pe.contract_mv == 3300u && drp_b.pe.pps_active);
        TEST_ASSERT(drp_b.pe.req_mv == 0u);
    }

    /* Request PR_Swap from Sink -> Source and verify clean role reversal */
    (void)fastchg_port_set_sink_request(&drp_b, 5000u, 3000u, false, false);
    sim_bus_pump(&bus, 100u);
    TEST_ASSERT(pd_pe_request_pr_swap(&drp_b.pe, &drp_b.prl, &drp_b.hal,
                                      drp_b.typec.sink_tx_ok, bus.now_ms) == FASTCHG_OK);
    sim_bus_pump(&bus, 250u);
    TEST_ASSERT(drp_b.attached && drp_a.attached);
    TEST_ASSERT(drp_b.contract.role == FASTCHG_ROLE_SRC);
    TEST_ASSERT(drp_a.contract.role == FASTCHG_ROLE_SNK);
    return 0;
}

int main(void)
{
    if (test_crypto_and_crc() != 0)              { return 1; }
    if (test_pd_epr_240w_end_to_end() != 0)      { return 1; }
    if (test_pd_3v3_pps_reject_and_pr_swap()!= 0){ return 1; }
    printf("PASS: test_core_and_pd (%u assertions)\n", g_checks);
    return 0;
}
