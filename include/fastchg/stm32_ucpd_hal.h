/**
 * @file stm32_ucpd_hal.h
 * @brief Universal STM32 UCPD PHY + DMA/GPDMA + Hardware Accelerator HAL
 *        supporting all 7 STM32 UCPD MCU families (G0, G4, L5, U5, H5, H7RS, N6)
 *        across GCC, Clang/AC6, IAR EWARM, and Keil ARMCC v5.
 */
#ifndef FASTCHG_STM32_UCPD_HAL_H
#define FASTCHG_STM32_UCPD_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__) || defined(__CC_ARM) || \
    (defined(__ICCARM__) && (__VER__ >= 7080000))
#  define STM32_DMA_BUF_DECL(name, sz)  uint8_t name[sz] __attribute__((aligned(32)))
#else
#  define STM32_DMA_BUF_DECL(name, sz)  uint8_t name[sz]
#endif

typedef enum {
    STM32_UCPD_FAM_G0   = 0,
    STM32_UCPD_FAM_G4   = 1,
    STM32_UCPD_FAM_L5   = 2,
    STM32_UCPD_FAM_U5   = 3,
    STM32_UCPD_FAM_H5   = 4,
    STM32_UCPD_FAM_H7RS = 5,
    STM32_UCPD_FAM_N6   = 6
} stm32_ucpd_family_t;

typedef struct stm32_ucpd_port_cfg {
    stm32_ucpd_family_t family;
    uint8_t             ucpd_instance;
    bool                trustzone_secure;
    uint8_t             dma_rx_channel;
    uint8_t             dma_tx_channel;
    uint32_t            hclk_hz;

    uintptr_t           ucpd_base_override;
    uintptr_t           dma_base_override;
    uintptr_t           dmamux_base_override;
    uintptr_t           rcc_base_override;
    uintptr_t           pwr_or_syscfg_override;
} stm32_ucpd_port_cfg_t;

/* 32B-aligned driver struct; rx_dma_buf[64] (@0) and tx_dma_buf[64] (@64) occupy
 * dedicated 32B D-Cache lines isolated from scalar state fields (@128+), and
 * C99 member alignment guarantees sizeof(stm32_ucpd_drv_t) is a 32B multiple. */
typedef struct stm32_ucpd_drv {
    STM32_DMA_BUF_DECL(rx_dma_buf, 64);
    STM32_DMA_BUF_DECL(tx_dma_buf, 64);

    stm32_ucpd_port_cfg_t cfg;
    fastchg_port_t       *bound_port;

    uintptr_t             ucpd_base;
    uintptr_t             dma_base;
    uintptr_t             dmamux_base;
    uintptr_t             rcc_base;
    uintptr_t             db_ctrl_base;
    uint32_t              saved_cfg1;
    bool                  uses_gpdma;
    bool                  rx_sop_prime_en;
    uint8_t               rx_req_id;
    uint8_t               tx_req_id;

    uint8_t               active_cc_pin;
    fastchg_cc_pull_t     cur_pull;
    fastchg_rp_level_t    cur_rp;
    bool                  tx_in_flight;
} stm32_ucpd_drv_t;

typedef struct stm32_hw_accel_ctx {
    stm32_ucpd_family_t family;
    bool                trustzone_secure;
    bool                crc_ready;
    bool                hash_verified;
    bool                aes_verified;
    bool                cordic_ready;

    uintptr_t           rcc_base;
    uintptr_t           crc_base;
    uintptr_t           hash_base;
    uintptr_t           aes_base;
    uintptr_t           cordic_base;
} stm32_hw_accel_ctx_t;

fastchg_status_t stm32_ucpd_phy_init(stm32_ucpd_drv_t *drv,
                                     const stm32_ucpd_port_cfg_t *cfg,
                                     fastchg_port_t *port);

void stm32_ucpd_phy_bind_hal(stm32_ucpd_drv_t *drv, fastchg_hal_t *hal);

void stm32_ucpd_irq_handler(stm32_ucpd_drv_t *drv, uint32_t now_ms);

void stm32_hw_accel_init(stm32_hw_accel_ctx_t *acc,
                         stm32_ucpd_family_t family,
                         bool trustzone_secure,
                         uintptr_t rcc_override,
                         uintptr_t crc_override,
                         uintptr_t hash_override,
                         uintptr_t aes_override,
                         uintptr_t cordic_override);

void stm32_hw_accel_bind_hal(stm32_hw_accel_ctx_t *acc, fastchg_hal_t *hal);

uint32_t stm32_hw_crc32_pd(void *accel_ctx, const uint8_t *data, size_t len);
bool     stm32_hw_sha256(void *accel_ctx, const uint8_t *data, size_t len, uint8_t out32[32]);
bool     stm32_hw_hmac_sha256(void *accel_ctx, const uint8_t *key, size_t key_len,
                              const uint8_t *data, size_t data_len, uint8_t out32[32]);
bool     stm32_hw_aes128_ecb(void *accel_ctx, const uint8_t key16[16],
                             const uint8_t in16[16], uint8_t out16[16]);
uint16_t stm32_hw_cordic_thermal_permil(void *accel_ctx, int16_t temp_deci_c,
                                        int16_t t_warn_deci_c, int16_t t_crit_deci_c);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_STM32_UCPD_HAL_H */
