/**
 * @file crc_sw.c
 * @brief Zero-Flash-table deterministic CRC engines with `hal->accel_ctx`
 *        hardware accelerator dispatch and 16-bit-int-safe shifts.
 */
#include "fastchg/crc.h"
#include "internal/compiler_opt.h"

uint32_t fastchg_crc32_pd_sw(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    if (data == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1UL);
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

uint32_t fastchg_crc32_pd(const fastchg_hal_t *hal, const uint8_t *data, size_t len)
{
    if (data == NULL) {
        return 0u;
    }
#if FASTCHG_USE_HW_CRC
    if (hal != NULL && hal->hw_crc32_pd != NULL) {
        return hal->hw_crc32_pd(hal->accel_ctx, data, len);
    }
#else
    FASTCHG_UNUSED(hal);
#endif
    return fastchg_crc32_pd_sw(data, len);
}

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len, uint16_t init)
{
    uint16_t crc = init;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)(((uint32_t)data[i]) << 8);
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            uint32_t hi   = ((uint32_t)crc >> 15) & 1UL;
            uint16_t mask = (uint16_t)-(int16_t)hi;
            crc = (uint16_t)((((uint32_t)crc << 1) & 0xFFFFUL) ^ (uint32_t)(0x1021u & mask));
        }
    }
    return crc;
}

uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    if (data == NULL) {
        return 0x00u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            uint8_t mask = (uint8_t)-(int8_t)((crc >> 7) & 1u);
            crc = (uint8_t)(((uint8_t)(crc << 1)) ^ (uint8_t)(0x29u & mask));
        }
    }
    return crc;
}

uint8_t fastchg_crc8_scp(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    if (data == NULL) {
        return 0x00u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            uint8_t mask = (uint8_t)-(int8_t)(crc & 1u);
            crc = (uint8_t)((crc >> 1) ^ (uint8_t)(0x9Cu & mask));
        }
    }
    return crc;
}
