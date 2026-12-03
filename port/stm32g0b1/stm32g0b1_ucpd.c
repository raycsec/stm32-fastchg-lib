/**
 * @file stm32g0b1_ucpd.c
 * @brief Backward-compatible STM32G0B1 UCPD1 / UCPD2 wrapper delegating to the
 *        unified 7-family `stm32_ucpd_phy` driver.
 */
#include "stm32g0b1_regs.h"

fastchg_status_t stm32g0b1_ucpd_init(stm32_ucpd_drv_t *drv,
                                     uint8_t instance,
                                     uint8_t dma_rx_ch,
                                     uint8_t dma_tx_ch,
                                     uint32_t hclk_hz,
                                     fastchg_port_t *port)
{
    stm32_ucpd_port_cfg_t cfg = {0};
    if (instance < 1u || instance > 2u) {
        return FASTCHG_ERR_PARAM;
    }
    cfg.family          = STM32_UCPD_FAM_G0;
    cfg.ucpd_instance   = instance;
    cfg.dma_rx_channel  = dma_rx_ch;
    cfg.dma_tx_channel  = dma_tx_ch;
    cfg.hclk_hz         = (hclk_hz == 0u) ? 64000000UL : hclk_hz;
    return stm32_ucpd_phy_init(drv, &cfg, port);
}
