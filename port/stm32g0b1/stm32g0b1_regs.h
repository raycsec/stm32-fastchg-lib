/**
 * @file stm32g0b1_regs.h
 * @brief 100% Backward-Compatible STM32G0B1 Register & API Header (Fixed v0.2.0
 *        UCPD2_BASE = 0x4000A400, DMAMUX UCPD1/2 IDs 58..61, and SYSCFG
 *        CFGR1 UCPD1/2_STROBE Dead-Battery release bits).
 */
#ifndef FASTCHG_STM32G0B1_REGS_H
#define FASTCHG_STM32G0B1_REGS_H

#include "../stm32_ucpd/stm32_ucpd_series.h"

#ifdef __cplusplus
extern "C" {
#endif

#define G0B1_SYSCFG_BASE               0x40010000UL
#define G0B1_UCPD1_BASE                0x4000A000UL
#define G0B1_UCPD2_BASE                0x4000A400UL
#define G0B1_DMA1_BASE                 0x40020000UL
#define G0B1_DMAMUX1_BASE              0x40020800UL
#define G0B1_RCC_BASE                  0x40021000UL
#define G0B1_CRC_BASE                  0x40023000UL

#define G0B1_DMAMUX_REQ_UCPD1_RX       58u
#define G0B1_DMAMUX_REQ_UCPD1_TX       59u
#define G0B1_DMAMUX_REQ_UCPD2_RX       60u
#define G0B1_DMAMUX_REQ_UCPD2_TX       61u

#define G0B1_SYSCFG_CFGR1_UCPD1_STROBE (1UL << 9)
#define G0B1_SYSCFG_CFGR1_UCPD2_STROBE (1UL << 10)

fastchg_status_t stm32g0b1_ucpd_init(stm32_ucpd_drv_t *drv,
                                     uint8_t instance,
                                     uint8_t dma_rx_ch,
                                     uint8_t dma_tx_ch,
                                     uint32_t hclk_hz,
                                     fastchg_port_t *port);

void stm32g0b1_hw_crc_init(stm32_hw_accel_ctx_t *acc, fastchg_hal_t *hal);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_STM32G0B1_REGS_H */
