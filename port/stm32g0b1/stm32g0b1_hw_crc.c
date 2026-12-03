/**
 * @file stm32g0b1_hw_crc.c
 * @brief Backward-compatible STM32G0B1 IRQ-safe 32-bit burst Hardware CRC-32
 *        adapter (delegates to `stm32_hw_accel_init` & `stm32_hw_crc32_pd`).
 */
#include "stm32g0b1_regs.h"

void stm32g0b1_hw_crc_init(stm32_hw_accel_ctx_t *acc, fastchg_hal_t *hal)
{
    stm32_hw_accel_init(acc, STM32_UCPD_FAM_G0, false, 0u, 0u, 0u, 0u, 0u);
    stm32_hw_accel_bind_hal(acc, hal);
}
