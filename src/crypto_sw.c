/**
 * @file crypto_sw.c
 * @brief Zero-RAM-table, constant-time software cryptography & math:
 *        - UB-safe `rotr32`, branchless/multiply-free `gf256_xtime` & `cmac_subkey_dbl`
 *        - Dedicated `hal->accel_ctx` dispatch & non-aliasing AES-CMAC block buffer
 *        - Always-available `fastchg_memzero_volatile` & `fastchg_ct_memeq`.
 */
#include "fastchg/crypto.h"
#include "internal/compiler_opt.h"

void fastchg_memzero_volatile(void *ptr, size_t len)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    if (p == NULL) {
        return;
    }
    while (len > 0u) {
        *p++ = 0u;
        --len;
    }
}

bool fastchg_ct_memeq(const void *a, const void *b, size_t len)
{
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    uint8_t diff = 0u;
    if (pa == NULL || pb == NULL) {
        return false;
    }
    for (size_t i = 0u; i < len; ++i) {
        diff |= (uint8_t)(pa[i] ^ pb[i]);
    }
    return diff == 0u;
}

uint16_t fastchg_math_thermal_scale_permil(const fastchg_hal_t *hal,
                                           int16_t temp_deci_c,
                                           int16_t t_warn_deci_c,
                                           int16_t t_crit_deci_c)
{
    if (t_crit_deci_c <= t_warn_deci_c) {
        return (temp_deci_c >= t_crit_deci_c) ? 0u : 1000u;
    }
    if (temp_deci_c <= t_warn_deci_c) {
        return 1000u;
    }
    if (temp_deci_c >= t_crit_deci_c) {
        return 0u;
    }
#if FASTCHG_USE_HW_CORDIC
    if (hal != NULL && hal->hw_thermal_scale_permil != NULL) {
        return hal->hw_thermal_scale_permil(hal->accel_ctx, temp_deci_c,
                                            t_warn_deci_c, t_crit_deci_c);
    }
#else
    FASTCHG_UNUSED(hal);
#endif
    {
        uint32_t span     = (uint32_t)((int32_t)t_crit_deci_c - (int32_t)t_warn_deci_c);
        uint32_t numer    = (uint32_t)((int32_t)temp_deci_c   - (int32_t)t_warn_deci_c);
        uint32_t x_q10    = (numer * 1024u) / span;
        uint32_t x2       = x_q10 * x_q10;
        uint32_t drop_q30 = x2 * (3072u - 2u * x_q10);
        uint32_t drop_pm  = (uint32_t)(((uint64_t)drop_q30 * 1000ULL) >> 30);
        return (drop_pm >= 1000u) ? 0u : (uint16_t)(1000u - drop_pm);
    }
}

uint32_t fastchg_math_cable_comp_mv(uint32_t target_mv,
                                    uint32_t ibus_ma,
                                    uint16_t cable_mohm,
                                    uint32_t max_comp_mv)
{
    uint32_t drop_mv = (uint32_t)(((uint64_t)ibus_ma * (uint64_t)cable_mohm + 500ULL) / 1000ULL);
    if (drop_mv > max_comp_mv) {
        drop_mv = max_comp_mv;
    }
    return target_mv + drop_mv;
}

#if FASTCHG_ENABLE_CRYPTO

/* C99 Sec 6.5.7p3 UB-safe 32-bit rotate right (compiles to single ROR on ARM) */
FASTCHG_INLINE uint32_t rotr32(uint32_t x, unsigned n)
{
    n &= 31u;
    return (x >> n) | (x << ((32u - n) & 31u));
}

static void mul64_u128(uint64_t a, uint64_t b, uint64_t *out_hi, uint64_t *out_lo)
{
    uint64_t a_lo = (uint32_t)a;
    uint64_t a_hi = a >> 32;
    uint64_t b_lo = (uint32_t)b;
    uint64_t b_hi = b >> 32;

    uint64_t p0 = a_lo * b_lo;
    uint64_t p1 = a_lo * b_hi;
    uint64_t p2 = a_hi * b_lo;
    uint64_t p3 = a_hi * b_hi;

    uint64_t mid = (p0 >> 32) + (uint32_t)p1 + (uint32_t)p2;
    *out_hi = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
    *out_lo = (mid << 32) | (uint32_t)p0;
}

static uint16_t nth_prime(unsigned idx)
{
    unsigned count = 0u;
    for (uint16_t cand = 2u; ; ++cand) {
        bool is_p = true;
        for (uint16_t d = 2u; (uint32_t)d * (uint32_t)d <= (uint32_t)cand; ++d) {
            if ((cand % d) == 0u) {
                is_p = false;
                break;
            }
        }
        if (is_p) {
            if (count == idx) {
                return cand;
            }
            ++count;
        }
    }
}

static uint32_t sha256_h0_word(unsigned idx)
{
    uint32_t p = nth_prime(idx);
    uint32_t m = 1u;
    uint32_t h = 0u;
    while ((m + 1u) * (m + 1u) <= p) {
        ++m;
    }
    for (int bit = 31; bit >= 0; --bit) {
        uint32_t cand = h | (1UL << (unsigned)bit);
        uint64_t x = ((uint64_t)m << 32) | (uint64_t)cand;
        uint64_t sq_hi, sq_lo;
        mul64_u128(x, x, &sq_hi, &sq_lo);
        if (sq_hi < (uint64_t)p || (sq_hi == (uint64_t)p && sq_lo == 0ULL)) {
            h = cand;
        }
    }
    return h;
}

static uint32_t sha256_k_word(unsigned idx)
{
    uint32_t p = nth_prime(idx);
    uint32_t m = 1u;
    uint32_t k = 0u;
    uint64_t target_hi = (uint64_t)p << 32;
    while ((m + 1u) * (m + 1u) * (m + 1u) <= p) {
        ++m;
    }
    for (int bit = 31; bit >= 0; --bit) {
        uint32_t cand = k | (1UL << (unsigned)bit);
        uint64_t x = ((uint64_t)m << 32) | (uint64_t)cand;
        uint64_t s_hi, s_lo, p0_hi, p0_lo, c_hi;
        mul64_u128(x, x, &s_hi, &s_lo);
        mul64_u128(s_lo, x, &p0_hi, &p0_lo);
        c_hi = p0_hi + (s_hi * x);
        if (c_hi < target_hi || (c_hi == target_hi && p0_lo == 0ULL)) {
            k = cand;
        }
    }
    return k;
}

static void sha256_compress(uint32_t state[8], const uint8_t block[64])
{
    uint32_t w[16];
    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    uint32_t e = state[4], f = state[5], g = state[6], h = state[7];

    for (unsigned i = 0u; i < 64u; ++i) {
        uint32_t wi;
        if (i < 16u) {
            wi = fastchg_get_be32(&block[i * 4u]);
            w[i] = wi;
        } else {
            uint32_t w15 = w[(i - 15u) & 15u];
            uint32_t w2  = w[(i - 2u)  & 15u];
            uint32_t s0  = rotr32(w15, 7u)  ^ rotr32(w15, 18u) ^ (w15 >> 3);
            uint32_t s1  = rotr32(w2,  17u) ^ rotr32(w2,  19u) ^ (w2  >> 10);
            wi = w[i & 15u] + s0 + w[(i - 7u) & 15u] + s1;
            w[i & 15u] = wi;
        }
        {
            uint32_t S1  = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
            uint32_t ch  = (e & f) ^ ((~e) & g);
            uint32_t t1  = h + S1 + ch + sha256_k_word(i) + wi;
            uint32_t S0  = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2  = S0 + maj;

            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
    }

    state[0] += a; state[1] += b; state[2] += c; state[3] += d;
    state[4] += e; state[5] += f; state[6] += g; state[7] += h;
    fastchg_memzero_volatile(w, sizeof(w));
}

void fastchg_sha256_init(fastchg_sha256_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    for (unsigned i = 0u; i < 8u; ++i) {
        ctx->state[i] = sha256_h0_word(i);
    }
    ctx->total_bytes = 0ULL;
    ctx->buflen = 0u;
}

void fastchg_sha256_update(fastchg_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (ctx == NULL || (data == NULL && len > 0u)) {
        return;
    }
    ctx->total_bytes += (uint64_t)len;
    while (len > 0u) {
        size_t space = (size_t)(64u - ctx->buflen);
        size_t take  = (len < space) ? len : space;
        for (size_t i = 0u; i < take; ++i) {
            ctx->buf[ctx->buflen + i] = data[i];
        }
        ctx->buflen = (uint8_t)(ctx->buflen + take);
        data += take;
        len  -= take;
        if (ctx->buflen == 64u) {
            sha256_compress(ctx->state, ctx->buf);
            ctx->buflen = 0u;
        }
    }
}

void fastchg_sha256_final(fastchg_sha256_ctx_t *ctx, uint8_t digest[32])
{
    uint64_t total_bits;
    if (ctx == NULL || digest == NULL) {
        return;
    }
    total_bits = ctx->total_bytes << 3;
    ctx->buf[ctx->buflen++] = 0x80u;
    if (ctx->buflen > 56u) {
        while (ctx->buflen < 64u) {
            ctx->buf[ctx->buflen++] = 0x00u;
        }
        sha256_compress(ctx->state, ctx->buf);
        ctx->buflen = 0u;
    }
    while (ctx->buflen < 56u) {
        ctx->buf[ctx->buflen++] = 0x00u;
    }
    fastchg_put_be32(&ctx->buf[56], (uint32_t)(total_bits >> 32));
    fastchg_put_be32(&ctx->buf[60], (uint32_t)(total_bits & 0xFFFFFFFFULL));
    sha256_compress(ctx->state, ctx->buf);

    for (unsigned i = 0u; i < 8u; ++i) {
        fastchg_put_be32(&digest[i * 4u], ctx->state[i]);
    }
    fastchg_memzero_volatile(ctx, sizeof(*ctx));
}

void fastchg_sha256(const fastchg_hal_t *hal,
                    const uint8_t *data, size_t len,
                    uint8_t out32[32])
{
    fastchg_sha256_ctx_t ctx;
    if (out32 == NULL || (data == NULL && len > 0u)) {
        return;
    }
#if FASTCHG_USE_HW_CRYPTO
    if (hal != NULL && hal->hw_sha256 != NULL) {
        if (hal->hw_sha256(hal->accel_ctx, data, len, out32)) {
            return;
        }
    }
#else
    FASTCHG_UNUSED(hal);
#endif
    fastchg_sha256_init(&ctx);
    fastchg_sha256_update(&ctx, data, len);
    fastchg_sha256_final(&ctx, out32);
}

void fastchg_hmac_sha256(const fastchg_hal_t *hal,
                         const uint8_t *key, size_t key_len,
                         const uint8_t *data, size_t data_len,
                         uint8_t out32[32])
{
    uint8_t k_pad[64];
    uint8_t inner[32];
    fastchg_sha256_ctx_t ctx;

    if (out32 == NULL || (key == NULL && key_len > 0u) || (data == NULL && data_len > 0u)) {
        return;
    }
#if FASTCHG_USE_HW_CRYPTO
    if (hal != NULL && hal->hw_hmac_sha256 != NULL) {
        if (hal->hw_hmac_sha256(hal->accel_ctx, key, key_len, data, data_len, out32)) {
            return;
        }
    }
#endif
    fastchg_memzero_volatile(k_pad, sizeof(k_pad));
    if (key_len > 64u) {
        fastchg_sha256(hal, key, key_len, k_pad);
    } else {
        for (size_t i = 0u; i < key_len; ++i) {
            k_pad[i] = key[i];
        }
    }

    for (unsigned i = 0u; i < 64u; ++i) {
        k_pad[i] ^= 0x36u;
    }
    fastchg_sha256_init(&ctx);
    fastchg_sha256_update(&ctx, k_pad, 64u);
    fastchg_sha256_update(&ctx, data, data_len);
    fastchg_sha256_final(&ctx, inner);

    for (unsigned i = 0u; i < 64u; ++i) {
        k_pad[i] ^= (uint8_t)(0x36u ^ 0x5Cu);
    }
    fastchg_sha256_init(&ctx);
    fastchg_sha256_update(&ctx, k_pad, 64u);
    fastchg_sha256_update(&ctx, inner, 32u);
    fastchg_sha256_final(&ctx, out32);

    fastchg_memzero_volatile(k_pad, sizeof(k_pad));
    fastchg_memzero_volatile(inner, sizeof(inner));
}

/* Multiply-free bitwise mask (immune to Cortex-M0+ early-terminating MULS jitter) */
FASTCHG_INLINE uint8_t gf256_xtime(uint8_t x)
{
    uint8_t mask = (uint8_t)-(int8_t)((x >> 7) & 1u);
    return (uint8_t)(((uint8_t)(x << 1)) ^ (uint8_t)(0x1Bu & mask));
}

static uint8_t gf256_mul(uint8_t a, uint8_t b)
{
    uint8_t p = 0u;
    for (unsigned i = 0u; i < 8u; ++i) {
        uint8_t mask = (uint8_t)-(int8_t)(b & 1u);
        p ^= (uint8_t)(a & mask);
        a = gf256_xtime(a);
        b >>= 1;
    }
    return p;
}

static uint8_t aes_sbox_ct(uint8_t x)
{
    uint8_t x2   = gf256_mul(x, x);
    uint8_t x3   = gf256_mul(x2, x);
    uint8_t x6   = gf256_mul(x3, x3);
    uint8_t x12  = gf256_mul(x6, x6);
    uint8_t x15  = gf256_mul(x12, x3);
    uint8_t x30  = gf256_mul(x15, x15);
    uint8_t x60  = gf256_mul(x30, x30);
    uint8_t x120 = gf256_mul(x60, x60);
    uint8_t x127 = gf256_mul(x120, x6);
    uint8_t inv, r1, r2, r3, r4;

    x127 = gf256_mul(x127, x);
    inv  = gf256_mul(x127, x127);

    r1 = (uint8_t)((inv << 1) | (inv >> 7));
    r2 = (uint8_t)((inv << 2) | (inv >> 6));
    r3 = (uint8_t)((inv << 3) | (inv >> 5));
    r4 = (uint8_t)((inv << 4) | (inv >> 4));
    return (uint8_t)(inv ^ r1 ^ r2 ^ r3 ^ r4 ^ 0x63u);
}

void fastchg_aes128_ecb_encrypt_sw(const uint8_t key[16],
                                   const uint8_t in[16],
                                   uint8_t out[16])
{
    uint8_t s[16];
    uint8_t rk[16];
    uint8_t rcon = 0x01u;

    if (key == NULL || in == NULL || out == NULL) {
        return;
    }
    for (unsigned i = 0u; i < 16u; ++i) {
        rk[i] = key[i];
        s[i]  = (uint8_t)(in[i] ^ key[i]);
    }

    for (unsigned round = 1u; round <= 10u; ++round) {
        uint8_t tmp;

        for (unsigned i = 0u; i < 16u; ++i) {
            s[i] = aes_sbox_ct(s[i]);
        }

        tmp = s[1];  s[1]  = s[5];  s[5]  = s[9];  s[9]  = s[13]; s[13] = tmp;
        tmp = s[2];  s[2]  = s[10]; s[10] = tmp;
        tmp = s[6];  s[6]  = s[14]; s[14] = tmp;
        tmp = s[15]; s[15] = s[11]; s[11] = s[7];  s[7]  = s[3];  s[3]  = tmp;

        if (round < 10u) {
            for (unsigned c = 0u; c < 16u; c += 4u) {
                uint8_t a0 = s[c + 0u], a1 = s[c + 1u], a2 = s[c + 2u], a3 = s[c + 3u];
                uint8_t sum = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
                s[c + 0u] ^= (uint8_t)(sum ^ gf256_xtime((uint8_t)(a0 ^ a1)));
                s[c + 1u] ^= (uint8_t)(sum ^ gf256_xtime((uint8_t)(a1 ^ a2)));
                s[c + 2u] ^= (uint8_t)(sum ^ gf256_xtime((uint8_t)(a2 ^ a3)));
                s[c + 3u] ^= (uint8_t)(sum ^ gf256_xtime((uint8_t)(a3 ^ a0)));
            }
        }

        rk[0] ^= (uint8_t)(aes_sbox_ct(rk[13]) ^ rcon);
        rk[1] ^= aes_sbox_ct(rk[14]);
        rk[2] ^= aes_sbox_ct(rk[15]);
        rk[3] ^= aes_sbox_ct(rk[12]);
        for (unsigned i = 4u; i < 16u; ++i) {
            rk[i] ^= rk[i - 4u];
        }
        rcon = gf256_xtime(rcon);

        for (unsigned i = 0u; i < 16u; ++i) {
            s[i] ^= rk[i];
        }
    }

    for (unsigned i = 0u; i < 16u; ++i) {
        out[i] = s[i];
    }
    fastchg_memzero_volatile(s, sizeof(s));
    fastchg_memzero_volatile(rk, sizeof(rk));
}

void fastchg_aes128_ecb_encrypt(const fastchg_hal_t *hal,
                                const uint8_t key[16],
                                const uint8_t in[16],
                                uint8_t out[16])
{
#if FASTCHG_USE_HW_CRYPTO
    if (hal != NULL && hal->hw_aes128_ecb != NULL) {
        if (hal->hw_aes128_ecb(hal->accel_ctx, key, in, out)) {
            return;
        }
    }
#else
    FASTCHG_UNUSED(hal);
#endif
    fastchg_aes128_ecb_encrypt_sw(key, in, out);
}

static void cmac_subkey_dbl(const uint8_t in[16], uint8_t out[16])
{
    uint8_t carry = 0u;
    uint8_t msb   = (uint8_t)((in[0] >> 7) & 1u);
    uint8_t mask  = (uint8_t)-(int8_t)msb;
    for (int i = 15; i >= 0; --i) {
        uint8_t next_c = (uint8_t)((in[i] >> 7) & 1u);
        out[i] = (uint8_t)((in[i] << 1) | carry);
        carry  = next_c;
    }
    out[15] ^= (uint8_t)(0x87u & mask);
}

void fastchg_aes128_cmac(const fastchg_hal_t *hal,
                         const uint8_t key[16],
                         const uint8_t *msg, size_t msg_len,
                         uint8_t mac16[16])
{
    uint8_t zero16[16] = {0};
    uint8_t L[16], K1[16], K2[16], X[16], Y[16], M_last[16];
    size_t n_blocks;
    bool complete;

    if (key == NULL || mac16 == NULL || (msg == NULL && msg_len > 0u)) {
        return;
    }
    fastchg_aes128_ecb_encrypt(hal, key, zero16, L);
    cmac_subkey_dbl(L, K1);
    cmac_subkey_dbl(K1, K2);

    if (msg_len == 0u) {
        n_blocks = 1u;
        complete = false;
    } else {
        n_blocks = ((msg_len - 1u) / 16u) + 1u; /* Overflow-safe for all size_t */
        complete = ((msg_len % 16u) == 0u);
    }

    fastchg_memzero_volatile(M_last, sizeof(M_last));
    if (complete) {
        const uint8_t *last_ptr = &msg[(n_blocks - 1u) * 16u];
        for (unsigned i = 0u; i < 16u; ++i) {
            M_last[i] = (uint8_t)(last_ptr[i] ^ K1[i]);
        }
    } else {
        size_t rem = (msg_len == 0u) ? 0u : (msg_len % 16u);
        const uint8_t *last_ptr = (msg_len == 0u) ? NULL : &msg[(n_blocks - 1u) * 16u];
        for (size_t i = 0u; i < rem; ++i) {
            M_last[i] = last_ptr[i];
        }
        M_last[rem] = 0x80u;
        for (unsigned i = 0u; i < 16u; ++i) {
            M_last[i] ^= K2[i];
        }
    }

    fastchg_memzero_volatile(X, sizeof(X));
    for (size_t blk = 0u; blk + 1u < n_blocks; ++blk) {
        const uint8_t *p = &msg[blk * 16u];
        for (unsigned i = 0u; i < 16u; ++i) {
            X[i] ^= p[i];
        }
        fastchg_aes128_ecb_encrypt(hal, key, X, Y);
        for (unsigned i = 0u; i < 16u; ++i) {
            X[i] = Y[i];
        }
    }
    for (unsigned i = 0u; i < 16u; ++i) {
        X[i] ^= M_last[i];
    }
    fastchg_aes128_ecb_encrypt(hal, key, X, mac16);

    fastchg_memzero_volatile(L, sizeof(L));
    fastchg_memzero_volatile(K1, sizeof(K1));
    fastchg_memzero_volatile(K2, sizeof(K2));
    fastchg_memzero_volatile(X, sizeof(X));
    fastchg_memzero_volatile(Y, sizeof(Y));
    fastchg_memzero_volatile(M_last, sizeof(M_last));
}

#endif /* FASTCHG_ENABLE_CRYPTO */
