/**
 * @file crc.h
 * @brief Zero-table branchless bit-exact CRC engines + STM32 HW CRC dispatch for
 *        USB-PD (CRC-32), QC3+/VOOC (CRC-16/CCITT), UFCS (CRC-8 0x29), and
 *        Huawei FCP/SCP (reflected CRC-8 0x9C).
 */
#ifndef FASTCHG_CRC_H
#define FASTCHG_CRC_H

#include <stdint.h>
#include <stddef.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t fastchg_crc32_pd_sw(const uint8_t *data, size_t len);
uint32_t fastchg_crc32_pd(const fastchg_hal_t *hal, const uint8_t *data, size_t len);

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len, uint16_t init);

uint8_t  fastchg_crc8_ufcs(const uint8_t *data, size_t len);
uint8_t  fastchg_crc8_scp(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_CRC_H */
