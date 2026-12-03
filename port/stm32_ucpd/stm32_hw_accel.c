/**
 * @file stm32_hw_accel.c
 * @brief Silicon-Aware STM32 Hardware Accelerators with Automatic KAT Self-Test
 *        & Graceful Software Fallback:
 *        - Dedicated `hal->accel_ctx` separation (zero collision with `user_ctx`)
 *        - Exact RCC clock gating across G0/G4/L5/U5/H5/H7RS(RM0477)/N6(RM0486)
 *        - HW CRC-32 (IRQ-safe PRIMASK save/restore + 32-bit word burst + KAT)
 *        - HW HASH SHA-256 (L5, U5, H5, H7RS, N6; HR[0..7] at +0x310 + KAT)
 *        - HW AES-128-ECB (L5 v1 & U5/H573 v2 ICR +0x308; asymmetric FIPS-197
 *          KAT auto-detects non-crypto SKUs such as H563 without hanging)
 *        - HW CORDIC Q1.31 Cosine Smooth Derating Curve (G4, U5, H5, H7RS + KAT).
 */
#include "stm32_ucpd_series.h"
#include "fastchg/crc.h"
#include "fastchg/crypto.h"
#include "../../src/internal/compiler_opt.h"

#define HW_POLL_LIMIT 4096u

FASTCHG_INLINE uint32_t irq_save_disable(void)
{
#if (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__ARM_ARCH_6M__) || defined(__ARM_ARCH_7M__) || \
     defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8M_MAIN__) || \
     defined(__ARM_ARCH_8_1M_MAIN__))
    uint32_t primask;
    __asm__ volatile ("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
    return primask;
#else
    return 0u;
#endif
}

FASTCHG_INLINE void irq_restore(uint32_t primask)
{
#if (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__ARM_ARCH_6M__) || defined(__ARM_ARCH_7M__) || \
     defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8M_MAIN__) || \
     defined(__ARM_ARCH_8_1M_MAIN__))
    __asm__ volatile ("msr primask, %0" :: "r"(primask) : "memory");
#else
    FASTCHG_UNUSED(primask);
#endif
}

static uintptr_t resolve_accel_mmio(uintptr_t override_base, uintptr_t silicon_base)
{
    if (override_base != 0u) {
        return override_base;
    }
#if defined(__ARM_ARCH) || defined(__arm__)
    return silicon_base;
#else
    FASTCHG_UNUSED(silicon_base);
    return 0u;
#endif
}

static void hw_accel_enable_rcc(const stm32_hw_accel_ctx_t *acc)
{
    uintptr_t rcc = acc->rcc_base;
    volatile uint32_t rb = 0u;
    if (rcc == 0u) {
        return;
    }
    switch (acc->family) {
    case STM32_UCPD_FAM_G0:
        if (acc->crc_base != 0u) { MMIO32(rcc + 0x38u) |= (1UL << 12); } /* RCC_AHBENR CRCEN */
        rb = MMIO32(rcc + 0x38u);
        break;
    case STM32_UCPD_FAM_G4:
        if (acc->crc_base    != 0u) { MMIO32(rcc + 0x48u) |= (1UL << 12); } /* RCC_AHB1ENR CRCEN */
        if (acc->cordic_base != 0u) { MMIO32(rcc + 0x48u) |= (1UL << 3);  } /* RCC_AHB1ENR CORDICEN */
        rb = MMIO32(rcc + 0x48u);
        break;
    case STM32_UCPD_FAM_L5:
        if (acc->crc_base  != 0u) { MMIO32(rcc + 0x48u) |= (1UL << 12); } /* RCC_AHB1ENR CRCEN */
        if (acc->aes_base  != 0u) { MMIO32(rcc + 0x4Cu) |= (1UL << 16); } /* RCC_AHB2ENR AESEN */
        if (acc->hash_base != 0u) { MMIO32(rcc + 0x4Cu) |= (1UL << 17); } /* RCC_AHB2ENR HASHEN */
        rb = MMIO32(rcc + 0x48u) ^ MMIO32(rcc + 0x4Cu);
        break;
    case STM32_UCPD_FAM_U5:
        if (acc->crc_base    != 0u) { MMIO32(rcc + 0x88u) |= (1UL << 12); } /* RCC_AHB1ENR CRCEN */
        if (acc->cordic_base != 0u) { MMIO32(rcc + 0x88u) |= (1UL << 1);  } /* RCC_AHB1ENR CORDICEN */
        if (acc->aes_base    != 0u) { MMIO32(rcc + 0x8Cu) |= (1UL << 16); } /* RCC_AHB2ENR1 AESEN */
        if (acc->hash_base   != 0u) { MMIO32(rcc + 0x8Cu) |= (1UL << 17); } /* RCC_AHB2ENR1 HASHEN */
        rb = MMIO32(rcc + 0x88u) ^ MMIO32(rcc + 0x8Cu);
        break;
    case STM32_UCPD_FAM_H5:
        if (acc->crc_base    != 0u) { MMIO32(rcc + 0x88u) |= (1UL << 12); } /* RCC_AHB1ENR CRCEN */
        if (acc->cordic_base != 0u) { MMIO32(rcc + 0x88u) |= (1UL << 14); } /* RCC_AHB1ENR CORDICEN */
        if (acc->aes_base    != 0u) { MMIO32(rcc + 0x8Cu) |= (1UL << 16); } /* RCC_AHB2ENR AESEN */
        if (acc->hash_base   != 0u) { MMIO32(rcc + 0x8Cu) |= (1UL << 17); } /* RCC_AHB2ENR HASHEN */
        rb = MMIO32(rcc + 0x88u) ^ MMIO32(rcc + 0x8Cu);
        break;
    case STM32_UCPD_FAM_H7RS:
        /* RM0477 Sec 7: AHB4ENR(+0x140) CRCEN=bit19, AHB3ENR(+0x158) HASHEN=bit1, AHB2ENR(+0x13C) CORDICEN=bit9 */
        if (acc->crc_base    != 0u) { MMIO32(rcc + 0x140u) |= (1UL << 19); }
        if (acc->hash_base   != 0u) { MMIO32(rcc + 0x158u) |= (1UL << 1);  }
        if (acc->cordic_base != 0u) { MMIO32(rcc + 0x13Cu) |= (1UL << 9);  }
        rb = MMIO32(rcc + 0x140u) ^ MMIO32(rcc + 0x158u) ^ MMIO32(rcc + 0x13Cu);
        break;
    case STM32_UCPD_FAM_N6:
    default:
        /* RM0486 Sec 14 & AN5593 Table 45: AHB4ENR(+0x25C) CRCEN=bit19, AHB3ENR(+0x258) HASHEN=bit1 */
        if (acc->crc_base  != 0u) { MMIO32(rcc + 0x25Cu) |= (1UL << 19); }
        if (acc->hash_base != 0u) { MMIO32(rcc + 0x258u) |= (1UL << 1);  }
        rb = MMIO32(rcc + 0x25Cu) ^ MMIO32(rcc + 0x258u);
        break;
    }
    FASTCHG_UNUSED(rb);
    fastchg_dsb();
}

static uint32_t hw_crc32_pd_raw(uintptr_t base, const uint8_t *data, size_t len)
{
    uint32_t primask = irq_save_disable();
    uint32_t crc_out;
    size_t i = 0u;

    MMIO32(base + STM32_CRC_INIT_OFFSET) = 0xFFFFFFFFUL;
    MMIO32(base + STM32_CRC_POL_OFFSET)  = 0x04C11DB7UL;
    MMIO32(base + STM32_CRC_CR_OFFSET)   = STM32_CRC_CR_PD32_WORD;

    while (i + 4u <= len) {
        uint32_t w = fastchg_get_le32(&data[i]);
        MMIO32(base + STM32_CRC_DR_OFFSET) = w;
        i += 4u;
    }

    if (i < len) {
        MMIO32(base + STM32_CRC_CR_OFFSET) = STM32_CRC_CR_PD32_BYTE;
        while (i < len) {
            MMIO8(base + STM32_CRC_DR_OFFSET) = data[i++];
        }
    }

    crc_out = ~MMIO32(base + STM32_CRC_DR_OFFSET);
    irq_restore(primask);
    return crc_out;
}

uint32_t stm32_hw_crc32_pd(void *accel_ctx, const uint8_t *data, size_t len)
{
    stm32_hw_accel_ctx_t *acc = (stm32_hw_accel_ctx_t *)accel_ctx;
    if (acc == NULL || !acc->crc_ready || acc->crc_base == 0u || data == NULL) {
        return fastchg_crc32_pd_sw(data, len);
    }
    return hw_crc32_pd_raw(acc->crc_base, data, len);
}

static bool hw_aes128_try_raw(uintptr_t base, bool is_v2_icr,
                              const uint8_t key16[16],
                              const uint8_t in16[16],
                              uint8_t out16[16])
{
    uint32_t primask = irq_save_disable();
    unsigned guard = 0u;
    bool done = false;

    MMIO32(base + STM32_AES_CR_OFFSET)    = 0u;
    MMIO32(base + STM32_AES_KEYR3_OFFSET) = fastchg_get_be32(&key16[0]);
    MMIO32(base + STM32_AES_KEYR2_OFFSET) = fastchg_get_be32(&key16[4]);
    MMIO32(base + STM32_AES_KEYR1_OFFSET) = fastchg_get_be32(&key16[8]);
    MMIO32(base + STM32_AES_KEYR0_OFFSET) = fastchg_get_be32(&key16[12]);

    /* DATATYPE = 00b (32-bit big-endian NIST word order); clear CCF via ICR on v2 or CCFC on v1 */
    if (is_v2_icr) {
        MMIO32(base + STM32_AES_ICR_V2_OFFSET) = 0x01UL;
        MMIO32(base + STM32_AES_CR_OFFSET)     = 0x01UL; /* EN = 1 */
    } else {
        MMIO32(base + STM32_AES_CR_OFFSET) = (1UL << 7) | 0x01UL; /* CCFC | EN */
    }

    MMIO32(base + STM32_AES_DINR_OFFSET) = fastchg_get_be32(&in16[0]);
    MMIO32(base + STM32_AES_DINR_OFFSET) = fastchg_get_be32(&in16[4]);
    MMIO32(base + STM32_AES_DINR_OFFSET) = fastchg_get_be32(&in16[8]);
    MMIO32(base + STM32_AES_DINR_OFFSET) = fastchg_get_be32(&in16[12]);

    while (guard < HW_POLL_LIMIT) {
        uint32_t sr  = MMIO32(base + STM32_AES_SR_OFFSET);
        uint32_t isr = is_v2_icr ? MMIO32(base + STM32_AES_ISR_V2_OFFSET) : 0u;
        if (((sr | isr) & 0x01UL) != 0u) {
            done = true;
            break;
        }
        ++guard;
    }

    if (done) {
        fastchg_put_be32(&out16[0],  MMIO32(base + STM32_AES_DOUTR_OFFSET));
        fastchg_put_be32(&out16[4],  MMIO32(base + STM32_AES_DOUTR_OFFSET));
        fastchg_put_be32(&out16[8],  MMIO32(base + STM32_AES_DOUTR_OFFSET));
        fastchg_put_be32(&out16[12], MMIO32(base + STM32_AES_DOUTR_OFFSET));
        if (is_v2_icr) {
            MMIO32(base + STM32_AES_ICR_V2_OFFSET) = 0x01UL;
        }
    }

    MMIO32(base + STM32_AES_CR_OFFSET) = 0u;
    irq_restore(primask);
    return done;
}

bool stm32_hw_aes128_ecb(void *accel_ctx, const uint8_t key16[16],
                         const uint8_t in16[16], uint8_t out16[16])
{
    stm32_hw_accel_ctx_t *acc = (stm32_hw_accel_ctx_t *)accel_ctx;
    bool is_v2;
    if (acc == NULL || !acc->aes_verified || acc->aes_base == 0u) {
        return false;
    }
    is_v2 = (acc->family == STM32_UCPD_FAM_U5 || acc->family == STM32_UCPD_FAM_H5);
    return hw_aes128_try_raw(acc->aes_base, is_v2, key16, in16, out16);
}

static bool hw_sha256_try_raw(uintptr_t base, uint32_t algo_bits,
                              const uint8_t *data, size_t len, uint8_t out32[32])
{
    uint32_t primask = irq_save_disable();
    size_t i = 0u;
    uint8_t valid_last_bits = (uint8_t)((len & 3u) * 8u);
    unsigned guard = 0u;
    bool done = false;

    MMIO32(base + STM32_HASH_CR_OFFSET) = algo_bits | (2UL << 4) | (1UL << 2);

    while (i + 4u <= len) {
        MMIO32(base + STM32_HASH_DIN_OFFSET) = fastchg_get_le32(&data[i]);
        i += 4u;
    }
    if (i < len) {
        uint32_t tail = 0u;
        for (size_t b = 0u; i + b < len; ++b) {
            tail |= ((uint32_t)data[i + b] << (b * 8u));
        }
        MMIO32(base + STM32_HASH_DIN_OFFSET) = tail;
    }

    MMIO32(base + STM32_HASH_STR_OFFSET) = (1UL << 8) | (uint32_t)valid_last_bits;

    while (guard < HW_POLL_LIMIT) {
        if ((MMIO32(base + STM32_HASH_SR_OFFSET) & 0x02UL) != 0u) {
            done = true;
            break;
        }
        ++guard;
    }

    if (done) {
        for (unsigned w = 0u; w < 8u; ++w) {
            fastchg_put_be32(&out32[w * 4u],
                             MMIO32(base + STM32_HASH_HR0_OFFSET + w * 4u));
        }
    }
    irq_restore(primask);
    return done;
}

bool stm32_hw_sha256(void *accel_ctx, const uint8_t *data, size_t len, uint8_t out32[32])
{
    stm32_hw_accel_ctx_t *acc = (stm32_hw_accel_ctx_t *)accel_ctx;
    uint32_t algo;
    if (acc == NULL || !acc->hash_verified || acc->hash_base == 0u || out32 == NULL) {
        return false;
    }
    algo = (acc->family == STM32_UCPD_FAM_L5)
         ? ((1UL << 7) | (1UL << 18))
         : (3UL << 17);
    return hw_sha256_try_raw(acc->hash_base, algo, data, len, out32);
}

bool stm32_hw_hmac_sha256(void *accel_ctx, const uint8_t *key, size_t key_len,
                          const uint8_t *data, size_t data_len, uint8_t out32[32])
{
    FASTCHG_UNUSED(accel_ctx);
    FASTCHG_UNUSED(key);
    FASTCHG_UNUSED(key_len);
    FASTCHG_UNUSED(data);
    FASTCHG_UNUSED(data_len);
    FASTCHG_UNUSED(out32);
    return false;
}

static bool hw_cordic_eval_raw(uintptr_t base, int16_t temp_deci_c,
                               int16_t t_warn_deci_c, int16_t t_crit_deci_c,
                               uint16_t *out_permil)
{
    uint32_t span      = (uint32_t)((int32_t)t_crit_deci_c - (int32_t)t_warn_deci_c);
    uint32_t numer     = (uint32_t)((int32_t)temp_deci_c - (int32_t)t_warn_deci_c);
    uint32_t angle_q31 = (uint32_t)(((uint64_t)numer * 0x7FFFFFFFULL) / (uint64_t)span);
    uint32_t primask   = irq_save_disable();
    int32_t  cos_q31   = 0;
    unsigned guard     = 0u;
    bool ok            = false;

    MMIO32(base + STM32_CORDIC_CSR_OFFSET)   = STM32_CORDIC_CSR_COS_Q31;
    MMIO32(base + STM32_CORDIC_WDATA_OFFSET) = angle_q31;
    while (guard < HW_POLL_LIMIT) {
        if ((MMIO32(base + STM32_CORDIC_CSR_OFFSET) & STM32_CORDIC_CSR_RRDY) != 0u) {
            cos_q31 = (int32_t)MMIO32(base + STM32_CORDIC_RDATA_OFFSET);
            ok = true;
            break;
        }
        ++guard;
    }
    irq_restore(primask);
    if (!ok) {
        return false;
    }
    {
        uint64_t shifted = (uint64_t)((int64_t)cos_q31 + 2147483648LL);
        uint32_t pm = (uint32_t)((shifted * 1000ULL) >> 32);
        *out_permil = (pm > 1000u) ? 1000u : (uint16_t)pm;
    }
    return true;
}

uint16_t stm32_hw_cordic_thermal_permil(void *accel_ctx, int16_t temp_deci_c,
                                        int16_t t_warn_deci_c, int16_t t_crit_deci_c)
{
    stm32_hw_accel_ctx_t *acc = (stm32_hw_accel_ctx_t *)accel_ctx;
    uint16_t pm = 1000u;

    if (t_crit_deci_c <= t_warn_deci_c) {
        return (temp_deci_c >= t_crit_deci_c) ? 0u : 1000u;
    }
    if (temp_deci_c <= t_warn_deci_c) { return 1000u; }
    if (temp_deci_c >= t_crit_deci_c) { return 0u; }

    if (acc == NULL || !acc->cordic_ready || acc->cordic_base == 0u ||
        !hw_cordic_eval_raw(acc->cordic_base, temp_deci_c, t_warn_deci_c, t_crit_deci_c, &pm)) {
        return fastchg_math_thermal_scale_permil(NULL, temp_deci_c, t_warn_deci_c, t_crit_deci_c);
    }
    return pm;
}

void stm32_hw_accel_init(stm32_hw_accel_ctx_t *acc,
                         stm32_ucpd_family_t family,
                         bool trustzone_secure,
                         uintptr_t rcc_override,
                         uintptr_t crc_override,
                         uintptr_t hash_override,
                         uintptr_t aes_override,
                         uintptr_t cordic_override)
{
    stm32_family_map_t fmap;
    if (acc == NULL) {
        return;
    }
    *acc = (stm32_hw_accel_ctx_t){0};
    acc->family           = family;
    acc->trustzone_secure = trustzone_secure;

    stm32_get_family_map(family, trustzone_secure, &fmap);
    acc->rcc_base    = resolve_accel_mmio(rcc_override,    fmap.rcc_base);
    acc->crc_base    = resolve_accel_mmio(crc_override,    fmap.crc_base);
    acc->hash_base   = resolve_accel_mmio(hash_override,   fmap.hash_base);
    acc->aes_base    = resolve_accel_mmio(aes_override,    fmap.aes_base);
    acc->cordic_base = resolve_accel_mmio(cordic_override, fmap.cordic_base);

    hw_accel_enable_rcc(acc);

    /* 1. Live CRC-32 KAT ("123456789" -> 0xCBF43926) */
    if (acc->crc_base != 0u) {
        static const uint8_t k_123[9] = { '1','2','3','4','5','6','7','8','9' };
        if (hw_crc32_pd_raw(acc->crc_base, k_123, 9u) == 0xCBF43926UL) {
            acc->crc_ready = true;
        }
    }

    /* 2. Live CORDIC Midpoint KAT (75.0 C between 65.0 C and 85.0 C -> cos(pi/2) => ~500 permil) */
    if (acc->cordic_base != 0u) {
        uint16_t mid_pm = 0u;
        if (hw_cordic_eval_raw(acc->cordic_base, 750, 650, 850, &mid_pm) &&
            mid_pm >= 490u && mid_pm <= 510u) {
            acc->cordic_ready = true;
        }
    }

#if FASTCHG_ENABLE_CRYPTO
    /* 3. Live FIPS 180-4 SHA-256 KAT ("abc") */
    if (acc->hash_base != 0u) {
        static const uint8_t k_msg[3] = { 'a', 'b', 'c' };
        uint8_t hw_dig[32], sw_dig[32];
        uint32_t algo = (family == STM32_UCPD_FAM_L5) ? ((1UL << 7) | (1UL << 18)) : (3UL << 17);
        fastchg_sha256(NULL, k_msg, 3u, sw_dig);
        if (hw_sha256_try_raw(acc->hash_base, algo, k_msg, 3u, hw_dig) &&
            fastchg_ct_memeq(hw_dig, sw_dig, 32u)) {
            acc->hash_verified = true;
        }
    }

    /* 4. Live Asymmetric FIPS 197 Appendix C.1 AES-128 KAT (verifies endianness & SKU presence) */
    if (acc->aes_base != 0u) {
        uint8_t kat_k[16], kat_pt[16], hw_out[16], sw_out[16];
        bool is_v2 = (family == STM32_UCPD_FAM_U5 || family == STM32_UCPD_FAM_H5);
        for (uint8_t i = 0u; i < 16u; ++i) {
            kat_k[i]  = i;
            kat_pt[i] = (uint8_t)((i << 4) | i);
        }
        fastchg_aes128_ecb_encrypt_sw(kat_k, kat_pt, sw_out);
        if (hw_aes128_try_raw(acc->aes_base, is_v2, kat_k, kat_pt, hw_out) &&
            fastchg_ct_memeq(hw_out, sw_out, 16u)) {
            acc->aes_verified = true;
        }
    }
#endif
}

void stm32_hw_accel_bind_hal(stm32_hw_accel_ctx_t *acc, fastchg_hal_t *hal)
{
    if (acc == NULL || hal == NULL) {
        return;
    }
    hal->accel_ctx = acc;
    if (acc->crc_ready) {
        hal->hw_crc32_pd = stm32_hw_crc32_pd;
    }
    if (acc->hash_verified) {
        hal->hw_sha256 = stm32_hw_sha256;
    }
    if (acc->aes_verified) {
        hal->hw_aes128_ecb = stm32_hw_aes128_ecb;
    }
    if (acc->cordic_ready) {
        hal->hw_thermal_scale_permil = stm32_hw_cordic_thermal_permil;
    }
}
