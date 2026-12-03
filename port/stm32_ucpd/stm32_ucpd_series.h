/**
 * @file stm32_ucpd_series.h
 * @brief Silicon-verified MMIO register offsets (including UCPD +0x08 RESERVED0/CFG3
 *        slot, exact 20-bit 4B5B K-code Ordered Sets, AES v2 ICR +0x308,
 *        GPDMA dual-port SAP/DAP, and TrustZone Secure DMA attributes) across
 *        all 7 STM32 UCPD MCU families.
 */
#ifndef FASTCHG_STM32_UCPD_SERIES_H
#define FASTCHG_STM32_UCPD_SERIES_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/stm32_ucpd_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MMIO32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define MMIO8(addr)  (*(volatile uint8_t *)(uintptr_t)(addr))

#define UCPD_CFG1_OFFSET      0x00u
#define UCPD_CFG2_OFFSET      0x04u
#define UCPD_CFG3_OFFSET      0x08u
#define UCPD_CR_OFFSET        0x0Cu
#define UCPD_IMR_OFFSET       0x10u
#define UCPD_SR_OFFSET        0x14u
#define UCPD_ICR_OFFSET       0x18u
#define UCPD_TX_ORDSET_OFFSET 0x1Cu
#define UCPD_TX_PAYSZ_OFFSET  0x20u
#define UCPD_TXDR_OFFSET      0x24u
#define UCPD_RX_ORDSET_OFFSET 0x28u
#define UCPD_RX_PAYSZ_OFFSET  0x2Cu
#define UCPD_RXDR_OFFSET      0x30u

#define UCPD_CFG1_HBITCLKDIV_SHIFT 0u
#define UCPD_CFG1_IFRGAP_SHIFT     6u
#define UCPD_CFG1_TRANSWIN_SHIFT   11u
#define UCPD_CFG1_PSC_SHIFT        17u
#define UCPD_CFG1_RXORDSETEN_SHIFT 20u
#define UCPD_CFG1_TXDMAEN          (1UL << 29)
#define UCPD_CFG1_RXDMAEN          (1UL << 30)
#define UCPD_CFG1_UCPDEN           (1UL << 31)

#define UCPD_CR_TXMODE_MASK        0x03UL
#define UCPD_CR_TXMODE_NORMAL      0x00UL
#define UCPD_CR_TXMODE_CABLE_RST   0x01UL
#define UCPD_CR_TXMODE_BIST_CM2    0x02UL
#define UCPD_CR_TXSEND             (1UL << 2)
#define UCPD_CR_TXHRST             (1UL << 3)
#define UCPD_CR_RXMODE             (1UL << 4)
#define UCPD_CR_PHYRXEN            (1UL << 5)
#define UCPD_CR_PHYCCSEL           (1UL << 6)
#define UCPD_CR_ANASUBMODE_SHIFT   7u
#define UCPD_CR_ANASUBMODE_MASK    (3UL << 7)
#define UCPD_CR_ANAMODE            (1UL << 9)
#define UCPD_CR_CCENABLE_SHIFT     10u
#define UCPD_CR_CC1ENABLE          (1UL << 10)
#define UCPD_CR_CC2ENABLE          (1UL << 11)
#define UCPD_CR_CCENABLE_MASK      (3UL << 10)
#define UCPD_CR_CC1VCONNEN         (1UL << 13)
#define UCPD_CR_CC2VCONNEN         (1UL << 14)
#define UCPD_CR_DBATTEN            (1UL << 15)
#define UCPD_CR_FRSRXEN            (1UL << 16)
#define UCPD_CR_CC1TCDIS           (1UL << 20)
#define UCPD_CR_CC2TCDIS           (1UL << 21)

#define UCPD_SR_TXIS               (1UL << 0)
#define UCPD_SR_TXMSGDISC          (1UL << 1)
#define UCPD_SR_TXMSGSENT          (1UL << 2)
#define UCPD_SR_TXMSGABT           (1UL << 3)
#define UCPD_SR_HRSTDISC           (1UL << 4)
#define UCPD_SR_HRSTSENT           (1UL << 5)
#define UCPD_SR_TXUND              (1UL << 6)
#define UCPD_SR_RXNE               (1UL << 8)
#define UCPD_SR_RXORDDET           (1UL << 9)
#define UCPD_SR_RXHRSTDET          (1UL << 10)
#define UCPD_SR_RXOVR              (1UL << 11)
#define UCPD_SR_RXMSGEND           (1UL << 12)
#define UCPD_SR_RXERR              (1UL << 13)
#define UCPD_SR_TYPECEVT1          (1UL << 14)
#define UCPD_SR_TYPECEVT2          (1UL << 15)
#define UCPD_SR_TYPEC_VSTATE_CC1_SH 16u
#define UCPD_SR_TYPEC_VSTATE_CC2_SH 18u
#define UCPD_SR_FRSEVT             (1UL << 20)

#define UCPD_ICR_ALL_VALID_MASK    0x0010DE7EUL

#define UCPD_ORDSET_SOP            0x8E318UL
#define UCPD_ORDSET_SOP_PRIME      0x31B18UL
#define UCPD_ORDSET_SOP_DPRIME     0x360D8UL
#define UCPD_ORDSET_CABLE_RESET    0x31F07UL

/* Legacy DMA1 + DMAMUX1 Offsets (G0 / G4 / L5) */
#define DMA_ISR_OFFSET             0x00u
#define DMA_IFCR_OFFSET            0x04u
#define DMA_CH_STRIDE              0x14u
#define DMA_CCR_OFFSET(ch1)        (0x08u + ((uint32_t)((ch1) - 1u) * DMA_CH_STRIDE))
#define DMA_CNDTR_OFFSET(ch1)      (0x0Cu + ((uint32_t)((ch1) - 1u) * DMA_CH_STRIDE))
#define DMA_CPAR_OFFSET(ch1)       (0x10u + ((uint32_t)((ch1) - 1u) * DMA_CH_STRIDE))
#define DMA_CMAR_OFFSET(ch1)       (0x14u + ((uint32_t)((ch1) - 1u) * DMA_CH_STRIDE))
#define DMAMUX_CCR_OFFSET(ch1)     (((uint32_t)((ch1) - 1u) * 4u))

#define DMA_CCR_EN                 (1UL << 0)
#define DMA_CCR_DIR_MEM2PER        (1UL << 4)
#define DMA_CCR_MINC               (1UL << 7)
#define DMA_CCR_TZ_SECURE_ALL      ((1UL << 17) | (1UL << 18) | (1UL << 19)) /* L5 SECM|SSEC|DSEC */

/* GPDMA1 Global & Channel Offsets (U5 / H5 / H7RS / N6) */
#define GPDMA_SECCFGR_OFFSET       0x00u
#define GPDMA_CH_BASE(base, ch0)   ((uintptr_t)(base) + 0x50u + ((uintptr_t)(ch0) * 0x80u))
#define GPDMA_CFCR_OFFSET          0x0Cu
#define GPDMA_CSR_OFFSET           0x10u
#define GPDMA_CCR_OFFSET           0x14u
#define GPDMA_CTR1_OFFSET          0x40u
#define GPDMA_CTR2_OFFSET          0x44u
#define GPDMA_CBR1_OFFSET          0x48u
#define GPDMA_CSAR_OFFSET          0x4Cu
#define GPDMA_CDAR_OFFSET          0x50u
#define GPDMA_CLLR_OFFSET          0x7Cu

#define GPDMA_CCR_EN               (1UL << 0)
#define GPDMA_CCR_RESET            (1UL << 1)
#define GPDMA_CCR_SUSP             (1UL << 2)
#define GPDMA_CSR_SUSPF            (1UL << 13)
#define GPDMA_CTR1_SINC            (1UL << 3)
#define GPDMA_CTR1_SAP_PORT1       (1UL << 14)
#define GPDMA_CTR1_SSEC            (1UL << 15)
#define GPDMA_CTR1_DINC            (1UL << 19)
#define GPDMA_CTR1_DAP_PORT1       (1UL << 30)
#define GPDMA_CTR1_DSEC            (1UL << 31)
#define GPDMA_CTR2_DREQ            (1UL << 10)

/* CRC, CORDIC, AES & HASH Offsets */
#define STM32_CRC_DR_OFFSET        0x00u
#define STM32_CRC_CR_OFFSET        0x08u
#define STM32_CRC_INIT_OFFSET      0x10u
#define STM32_CRC_POL_OFFSET       0x14u
#define STM32_CRC_CR_PD32_WORD     0x000000E1UL
#define STM32_CRC_CR_PD32_BYTE     0x000000A0UL

#define STM32_CORDIC_CSR_OFFSET    0x00u
#define STM32_CORDIC_WDATA_OFFSET  0x04u
#define STM32_CORDIC_RDATA_OFFSET  0x08u
#define STM32_CORDIC_CSR_COS_Q31   0x00000060UL
#define STM32_CORDIC_CSR_RRDY      (1UL << 31)

#define STM32_AES_CR_OFFSET        0x00u
#define STM32_AES_SR_OFFSET        0x04u
#define STM32_AES_DINR_OFFSET      0x08u
#define STM32_AES_DOUTR_OFFSET     0x0Cu
#define STM32_AES_KEYR0_OFFSET     0x10u
#define STM32_AES_KEYR1_OFFSET     0x14u
#define STM32_AES_KEYR2_OFFSET     0x18u
#define STM32_AES_KEYR3_OFFSET     0x1Cu
#define STM32_AES_ISR_V2_OFFSET    0x304u
#define STM32_AES_ICR_V2_OFFSET    0x308u

#define STM32_HASH_CR_OFFSET       0x00u
#define STM32_HASH_DIN_OFFSET      0x04u
#define STM32_HASH_STR_OFFSET      0x08u
#define STM32_HASH_SR_OFFSET       0x24u
#define STM32_HASH_HR0_OFFSET      0x310u

typedef struct {
    uintptr_t ucpd1_base;
    uintptr_t ucpd2_base;
    uintptr_t dma_base;
    uintptr_t dmamux_base;
    uintptr_t rcc_base;
    uintptr_t db_ctrl_base;
    uintptr_t crc_base;
    uintptr_t cordic_base;
    uintptr_t hash_base;
    uintptr_t aes_base;
    bool      uses_gpdma;
    uint8_t   rx1_req_id;
    uint8_t   tx1_req_id;
    uint8_t   rx2_req_id;
    uint8_t   tx2_req_id;
} stm32_family_map_t;

void stm32_get_family_map(stm32_ucpd_family_t fam, bool tz_sec, stm32_family_map_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_STM32_UCPD_SERIES_H */
