/**
 * @file vendor_keys.h
 * @brief Runtime-provisioned OEM/protocol authentication key store with strict
 *        algorithm key-length validation (zero hardcoded secrets).
 */
#ifndef FASTCHG_VENDOR_KEYS_H
#define FASTCHG_VENDOR_KEYS_H

#include <stdint.h>
#include <stdbool.h>
#include "crypto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FASTCHG_KEY_UFCS    = 0,
    FASTCHG_KEY_XIAOMI  = 1,
    FASTCHG_KEY_VOOC    = 2,
    FASTCHG_KEY_VIVO    = 3,
    FASTCHG_KEY_SCP     = 4,
    FASTCHG_KEY_MOTO    = 5,
    FASTCHG_KEY_COUNT   = 6
} fastchg_key_slot_t;

typedef struct {
    uint8_t  keys[FASTCHG_KEY_COUNT][32];
    uint8_t  key_lens[FASTCHG_KEY_COUNT];
    uint8_t  key_id[FASTCHG_KEY_COUNT];
    uint16_t valid_mask;
} fastchg_key_store_t;

static inline void fastchg_key_store_init(fastchg_key_store_t *ks)
{
    if (ks != NULL) {
        fastchg_memzero_volatile(ks, sizeof(*ks));
    }
}

static inline fastchg_status_t fastchg_key_store_set(fastchg_key_store_t *ks,
                                                     fastchg_key_slot_t slot,
                                                     uint8_t key_index,
                                                     const uint8_t *key_bytes,
                                                     uint8_t key_len)
{
    if (ks == NULL || key_bytes == NULL ||
        (unsigned)slot >= (unsigned)FASTCHG_KEY_COUNT ||
        key_len == 0u || key_len > 32u) {
        return FASTCHG_ERR_PARAM;
    }
    /* AES-128-CMAC slots strictly require 128-bit (16-byte) keys */
    if ((slot == FASTCHG_KEY_VOOC || slot == FASTCHG_KEY_VIVO) && key_len != 16u) {
        return FASTCHG_ERR_PARAM;
    }
    fastchg_memzero_volatile(ks->keys[slot], 32u);
    for (uint8_t i = 0u; i < key_len; ++i) {
        ks->keys[slot][i] = key_bytes[i];
    }
    ks->key_lens[slot] = key_len;
    ks->key_id[slot]   = key_index;
    ks->valid_mask    |= (uint16_t)(1u << (unsigned)slot);
    return FASTCHG_OK;
}

static inline bool fastchg_key_store_has(const fastchg_key_store_t *ks,
                                         fastchg_key_slot_t slot)
{
    if (ks == NULL || (unsigned)slot >= (unsigned)FASTCHG_KEY_COUNT) {
        return false;
    }
    return (ks->valid_mask & (uint16_t)(1u << (unsigned)slot)) != 0u;
}

static inline void fastchg_key_store_wipe(fastchg_key_store_t *ks)
{
    if (ks != NULL) {
        fastchg_memzero_volatile(ks, sizeof(*ks));
    }
}

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_VENDOR_KEYS_H */
