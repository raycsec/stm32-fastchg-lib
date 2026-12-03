/**
 * @file stm32_ucpd_phy.c
 * @brief Universal Bare-Metal STM32 UCPD PHY + DMA/DMAMUX + GPDMA + D-Cache
 *        Driver supporting all 7 STM32 UCPD families:
 *        STM32G0, STM32G4, STM32L5, STM32U5, STM32H5, STM32H7RS, and STM32N6.
 *
 * Silicon-verified per RM0444 / RM0440 / RM0438 / RM0456 / RM0481 / RM0477 /
 * RM0486, AN5593 (GPDMA), and Zephyr ucpd_stm32.c:
 *   - Fixed 16 MHz HSI16 kernel clock (HSION bit8 on G0/G4/L5/U5, bit0 on H5/H7RS/N6)
 *   - Host MMIO safety guard when compiled on non-ARM hosts without overrides
 *   - TrustZone Secure DMA attributes (GPDMA_SECCFGR + SSEC/DSEC & L5 SECM/SSEC/DSEC)
 *   - Silicon-exact BIST Carrier Mode 2 exit via `UCPDEN=0 -> saved_cfg1 -> UCPDEN=1`
 *   - STM32G0 SYSCFG_CFGR1 UCPDx_STROBE & STM32N6 DBATTEN explicit clear.
 */
#include "stm32_ucpd_series.h"
#include "../../src/internal/compiler_opt.h"

static uintptr_t resolve_phy_mmio(uintptr_t override_base, uintptr_t silicon_base)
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

void stm32_get_family_map(stm32_ucpd_family_t fam, bool tz_sec, stm32_family_map_t *out)
{
    uintptr_t tz = tz_sec ? 0x50000000UL : 0x40000000UL;
    if (out == NULL) {
        return;
    }
    *out = (stm32_family_map_t){0};

    switch (fam) {
    case STM32_UCPD_FAM_G0:
        out->ucpd1_base  = 0x4000A000UL;
        out->ucpd2_base  = 0x4000A400UL;
        out->dma_base    = 0x40020000UL;
        out->dmamux_base = 0x40020800UL;
        out->rcc_base    = 0x40021000UL;
        out->db_ctrl_base= 0x40010000UL; /* SYSCFG */
        out->crc_base    = 0x40023000UL;
        out->uses_gpdma  = false;
        out->rx1_req_id  = 58u; out->tx1_req_id = 59u;
        out->rx2_req_id  = 60u; out->tx2_req_id = 61u;
        break;

    case STM32_UCPD_FAM_G4:
        out->ucpd1_base  = 0x4000A000UL;
        out->dma_base    = 0x40020000UL;
        out->dmamux_base = 0x40020800UL;
        out->rcc_base    = 0x40021000UL;
        out->db_ctrl_base= 0x40007000UL; /* PWR */
        out->crc_base    = 0x40023000UL;
        out->cordic_base = 0x40020C00UL;
        out->uses_gpdma  = false;
        out->rx1_req_id  = 114u; out->tx1_req_id = 115u;
        break;

    case STM32_UCPD_FAM_L5:
        out->ucpd1_base  = tz + 0x0000DC00UL;
        out->dma_base    = tz + 0x00020000UL;
        out->dmamux_base = tz + 0x00020800UL;
        out->rcc_base    = tz + 0x00021000UL;
        out->db_ctrl_base= tz + 0x00007000UL; /* PWR */
        out->crc_base    = tz + 0x00023000UL;
        out->aes_base    = tz + 0x020C0000UL;
        out->hash_base   = tz + 0x020C0400UL;
        out->uses_gpdma  = false;
        out->tx1_req_id  = 93u; out->rx1_req_id = 94u;
        break;

    case STM32_UCPD_FAM_U5:
        out->ucpd1_base  = tz + 0x0000DC00UL;
        out->dma_base    = tz + 0x00020000UL; /* GPDMA1 */
        out->cordic_base = tz + 0x00021000UL;
        out->crc_base    = tz + 0x00023000UL;
        out->aes_base    = tz + 0x020C0000UL;
        out->hash_base   = tz + 0x020C0400UL;
        out->db_ctrl_base= tz + 0x06020800UL; /* PWR */
        out->rcc_base    = tz + 0x06020C00UL;
        out->uses_gpdma  = true;
        out->tx1_req_id  = 90u; out->rx1_req_id = 91u;
        break;

    case STM32_UCPD_FAM_H5:
        out->ucpd1_base  = tz + 0x0000DC00UL;
        out->dma_base    = tz + 0x00020000UL; /* GPDMA1 */
        out->crc_base    = tz + 0x00023000UL;
        out->cordic_base = tz + 0x00023800UL;
        out->aes_base    = tz + 0x020C0000UL; /* H573 crypto SKU */
        out->hash_base   = tz + 0x020C0400UL;
        out->db_ctrl_base= tz + 0x04020800UL; /* PWR */
        out->rcc_base    = tz + 0x04020C00UL;
        out->uses_gpdma  = true;
        out->rx1_req_id  = 112u; out->tx1_req_id = 113u;
        break;

    case STM32_UCPD_FAM_H7RS:
        out->ucpd1_base  = 0x4000EC00UL;
        out->dma_base    = 0x40021000UL; /* GPDMA1 */
        out->cordic_base = 0x48004400UL;
        out->hash_base   = 0x48020400UL;
        out->rcc_base    = 0x58024400UL;
        out->db_ctrl_base= 0x58024800UL; /* PWR */
        out->crc_base    = 0x58024C00UL;
        out->uses_gpdma  = true;
        out->tx1_req_id  = 98u; out->rx1_req_id = 99u;
        break;

    case STM32_UCPD_FAM_N6:
    default:
        out->ucpd1_base  = tz + 0x0000FC00UL;
        out->dma_base    = tz + 0x00021000UL; /* GPDMA1 */
        out->hash_base   = tz + 0x04020400UL;
        out->db_ctrl_base= tz + 0x06024800UL; /* PWR */
        out->crc_base    = tz + 0x06024C00UL;
        out->rcc_base    = tz + 0x06028000UL;
        out->uses_gpdma  = true;
        out->tx1_req_id  = 138u; out->rx1_req_id = 139u;
        break;
    }
}

static void ucpd_pulse_g0_strobe(const stm32_ucpd_drv_t *drv)
{
    if (drv->cfg.family == STM32_UCPD_FAM_G0 && drv->db_ctrl_base != 0u) {
        MMIO32(drv->db_ctrl_base + 0x00u) |=
            (drv->cfg.ucpd_instance == 2u) ? (1UL << 10) : (1UL << 9);
        fastchg_dsb();
    }
}

static void ucpd_enable_clocks(const stm32_ucpd_drv_t *drv)
{
    uintptr_t rcc = drv->rcc_base;
    volatile uint32_t rb;
    if (rcc == 0u) {
        return;
    }
    switch (drv->cfg.family) {
    case STM32_UCPD_FAM_G0:
        MMIO32(rcc + 0x00u) |= (1UL << 8); /* RCC_CR HSION bit 8 */
        MMIO32(rcc + 0x38u) |= (1UL << 0); /* DMA1EN */
        MMIO32(rcc + 0x40u) |= (1UL << 0); /* SYSCFGEN */
        MMIO32(rcc + 0x3Cu) |= (drv->cfg.ucpd_instance == 2u) ? (1UL << 26) : (1UL << 25);
        rb = MMIO32(rcc + 0x3Cu);
        break;
    case STM32_UCPD_FAM_G4:
        MMIO32(rcc + 0x00u) |= (1UL << 8);               /* HSION bit 8 */
        MMIO32(rcc + 0x48u) |= (1UL << 0) | (1UL << 2);  /* DMA1EN | DMAMUX1EN */
        MMIO32(rcc + 0x58u) |= (1UL << 28);              /* PWREN */
        MMIO32(rcc + 0x5Cu) |= (1UL << 8);               /* UCPD1EN */
        rb = MMIO32(rcc + 0x5Cu);
        break;
    case STM32_UCPD_FAM_L5:
        MMIO32(rcc + 0x00u) |= (1UL << 8);               /* HSION bit 8 */
        MMIO32(rcc + 0x48u) |= (1UL << 0) | (1UL << 2);
        MMIO32(rcc + 0x58u) |= (1UL << 28);
        MMIO32(rcc + 0x5Cu) |= (1UL << 23);              /* UCPD1EN */
        rb = MMIO32(rcc + 0x5Cu);
        break;
    case STM32_UCPD_FAM_U5:
        MMIO32(rcc + 0x00u) |= (1UL << 8);  /* HSION bit 8 */
        MMIO32(rcc + 0x88u) |= (1UL << 0);  /* GPDMA1EN */
        MMIO32(rcc + 0x94u) |= (1UL << 2);  /* PWREN */
        MMIO32(rcc + 0xA0u) |= (1UL << 23); /* UCPD1EN */
        rb = MMIO32(rcc + 0xA0u);
        break;
    case STM32_UCPD_FAM_H5:
        MMIO32(rcc + 0x00u) |= (1UL << 0);  /* RCC_CR HSION bit 0 (RM0481 Sec 11.11.1) */
        MMIO32(rcc + 0x88u) |= (1UL << 0);  /* GPDMA1EN */
        MMIO32(rcc + 0xA0u) |= (1UL << 23); /* UCPD1EN */
        rb = MMIO32(rcc + 0xA0u);
        break;
    case STM32_UCPD_FAM_H7RS:
        MMIO32(rcc + 0x00u)  |= (1UL << 0);  /* RCC_CR HSION bit 0 (RM0477 Sec 7) */
        MMIO32(rcc + 0x138u) |= (1UL << 4);  /* GPDMA1EN */
        MMIO32(rcc + 0x14Cu) |= (1UL << 27); /* UCPD1EN */
        rb = MMIO32(rcc + 0x14Cu);
        break;
    case STM32_UCPD_FAM_N6:
    default:
        MMIO32(rcc + 0x00u)  |= (1UL << 0);  /* RCC_CR HSION bit 0 (RM0486 Sec 14) */
        MMIO32(rcc + 0x250u) |= (1UL << 4);  /* GPDMA1EN */
        MMIO32(rcc + 0x25Cu) |= (1UL << 18); /* PWREN */
        MMIO32(rcc + 0x268u) |= (1UL << 18); /* UCPD1EN */
        rb = MMIO32(rcc + 0x268u);
        break;
    }
    FASTCHG_UNUSED(rb);
    fastchg_dsb();
}

static void ucpd_disable_dead_battery(const stm32_ucpd_drv_t *drv)
{
    switch (drv->cfg.family) {
    case STM32_UCPD_FAM_G0:
        ucpd_pulse_g0_strobe(drv);
        break;
    case STM32_UCPD_FAM_G4:
    case STM32_UCPD_FAM_L5:
        if (drv->db_ctrl_base != 0u) {
            MMIO32(drv->db_ctrl_base + 0x08u) |= (1UL << 14); /* PWR_CR3 UCPD_DBDIS */
        }
        break;
    case STM32_UCPD_FAM_U5:
    case STM32_UCPD_FAM_H5:
    case STM32_UCPD_FAM_H7RS:
        if (drv->db_ctrl_base != 0u) {
            MMIO32(drv->db_ctrl_base + 0x2Cu) |= (1UL << 0);  /* PWR_UCPDR UCPD_DBDIS */
        }
        break;
    case STM32_UCPD_FAM_N6:
        if (drv->ucpd_base != 0u) {
            MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) &= ~UCPD_CR_DBATTEN;
        }
        break;
    }
}

/* Safe AN5593 GPDMA channel stop/reset: suspend first if active, wait SUSPF, then RESET */
static void gpdma_reset_channel(uintptr_t gch)
{
    if ((MMIO32(gch + GPDMA_CCR_OFFSET) & GPDMA_CCR_EN) != 0u) {
        unsigned guard = 0u;
        MMIO32(gch + GPDMA_CCR_OFFSET) |= GPDMA_CCR_SUSP;
        while ((MMIO32(gch + GPDMA_CSR_OFFSET) & GPDMA_CSR_SUSPF) == 0u && guard < 1024u) {
            ++guard;
        }
    }
    MMIO32(gch + GPDMA_CCR_OFFSET)  = GPDMA_CCR_RESET;
    MMIO32(gch + GPDMA_CFCR_OFFSET) = 0x00007F00UL;
}

static void ucpd_arm_rx_dma(stm32_ucpd_drv_t *drv)
{
    uintptr_t rxdr_addr = drv->ucpd_base + UCPD_RXDR_OFFSET;
    uintptr_t dst_addr  = (uintptr_t)drv->rx_dma_buf;

    if (drv->dma_base == 0u || drv->ucpd_base == 0u) {
        return;
    }
    fastchg_dcache_invalidate_by_addr(drv->rx_dma_buf, sizeof(drv->rx_dma_buf));

    if (!drv->uses_gpdma) {
        uint8_t ch = (drv->cfg.dma_rx_channel == 0u) ? 1u : drv->cfg.dma_rx_channel;
        uint32_t ccr = DMA_CCR_MINC | DMA_CCR_EN;
        if (drv->cfg.trustzone_secure && drv->cfg.family == STM32_UCPD_FAM_L5) {
            ccr |= DMA_CCR_TZ_SECURE_ALL;
        }
        MMIO32(drv->dma_base + DMA_CCR_OFFSET(ch))   = 0u;
        MMIO32(drv->dma_base + DMA_IFCR_OFFSET)      = (0x0FUL << ((uint32_t)(ch - 1u) * 4u));
        MMIO32(drv->dma_base + DMA_CPAR_OFFSET(ch))  = (uint32_t)rxdr_addr;
        MMIO32(drv->dma_base + DMA_CMAR_OFFSET(ch))  = (uint32_t)dst_addr;
        MMIO32(drv->dma_base + DMA_CNDTR_OFFSET(ch)) = sizeof(drv->rx_dma_buf);
        if (drv->dmamux_base != 0u) {
            MMIO32(drv->dmamux_base + DMAMUX_CCR_OFFSET(ch)) = drv->rx_req_id;
        }
        MMIO32(drv->dma_base + DMA_CCR_OFFSET(ch)) = ccr;
    } else {
        uint8_t ch = (drv->cfg.dma_rx_channel > 15u) ? 0u : drv->cfg.dma_rx_channel;
        uintptr_t gch = GPDMA_CH_BASE(drv->dma_base, ch);
        uint32_t ctr1 = GPDMA_CTR1_DINC | GPDMA_CTR1_DAP_PORT1;
        if (drv->cfg.trustzone_secure) {
            MMIO32(drv->dma_base + GPDMA_SECCFGR_OFFSET) |= (1UL << ch);
            ctr1 |= GPDMA_CTR1_SSEC | GPDMA_CTR1_DSEC;
        }
        gpdma_reset_channel(gch);
        MMIO32(gch + GPDMA_CTR1_OFFSET) = ctr1;
        MMIO32(gch + GPDMA_CTR2_OFFSET) = (uint32_t)drv->rx_req_id;
        MMIO32(gch + GPDMA_CBR1_OFFSET) = sizeof(drv->rx_dma_buf);
        MMIO32(gch + GPDMA_CSAR_OFFSET) = (uint32_t)rxdr_addr;
        MMIO32(gch + GPDMA_CDAR_OFFSET) = (uint32_t)dst_addr;
        MMIO32(gch + GPDMA_CLLR_OFFSET) = 0u;
        MMIO32(gch + GPDMA_CCR_OFFSET)  = GPDMA_CCR_EN;
    }
}

static void ucpd_arm_tx_dma(stm32_ucpd_drv_t *drv, uint16_t len)
{
    uintptr_t txdr_addr = drv->ucpd_base + UCPD_TXDR_OFFSET;
    uintptr_t src_addr  = (uintptr_t)drv->tx_dma_buf;

    if (drv->dma_base == 0u || drv->ucpd_base == 0u) {
        return;
    }
    fastchg_dcache_clean_by_addr(drv->tx_dma_buf, sizeof(drv->tx_dma_buf));

    if (!drv->uses_gpdma) {
        uint8_t ch = (drv->cfg.dma_tx_channel == 0u) ? 2u : drv->cfg.dma_tx_channel;
        uint32_t ccr = DMA_CCR_DIR_MEM2PER | DMA_CCR_MINC | DMA_CCR_EN;
        if (drv->cfg.trustzone_secure && drv->cfg.family == STM32_UCPD_FAM_L5) {
            ccr |= DMA_CCR_TZ_SECURE_ALL;
        }
        MMIO32(drv->dma_base + DMA_CCR_OFFSET(ch))   = 0u;
        MMIO32(drv->dma_base + DMA_IFCR_OFFSET)      = (0x0FUL << ((uint32_t)(ch - 1u) * 4u));
        MMIO32(drv->dma_base + DMA_CPAR_OFFSET(ch))  = (uint32_t)txdr_addr;
        MMIO32(drv->dma_base + DMA_CMAR_OFFSET(ch))  = (uint32_t)src_addr;
        MMIO32(drv->dma_base + DMA_CNDTR_OFFSET(ch)) = len;
        if (drv->dmamux_base != 0u) {
            MMIO32(drv->dmamux_base + DMAMUX_CCR_OFFSET(ch)) = drv->tx_req_id;
        }
        MMIO32(drv->dma_base + DMA_CCR_OFFSET(ch)) = ccr;
    } else {
        uint8_t ch = (drv->cfg.dma_tx_channel > 15u) ? 1u : drv->cfg.dma_tx_channel;
        uintptr_t gch = GPDMA_CH_BASE(drv->dma_base, ch);
        uint32_t ctr1 = GPDMA_CTR1_SINC | GPDMA_CTR1_SAP_PORT1;
        if (drv->cfg.trustzone_secure) {
            MMIO32(drv->dma_base + GPDMA_SECCFGR_OFFSET) |= (1UL << ch);
            ctr1 |= GPDMA_CTR1_SSEC | GPDMA_CTR1_DSEC;
        }
        gpdma_reset_channel(gch);
        MMIO32(gch + GPDMA_CTR1_OFFSET) = ctr1;
        MMIO32(gch + GPDMA_CTR2_OFFSET) = GPDMA_CTR2_DREQ | (uint32_t)drv->tx_req_id;
        MMIO32(gch + GPDMA_CBR1_OFFSET) = len;
        MMIO32(gch + GPDMA_CSAR_OFFSET) = (uint32_t)src_addr;
        MMIO32(gch + GPDMA_CDAR_OFFSET) = (uint32_t)txdr_addr;
        MMIO32(gch + GPDMA_CLLR_OFFSET) = 0u;
        MMIO32(gch + GPDMA_CCR_OFFSET)  = GPDMA_CCR_EN;
    }
}

fastchg_status_t stm32_ucpd_phy_init(stm32_ucpd_drv_t *drv,
                                     const stm32_ucpd_port_cfg_t *cfg,
                                     fastchg_port_t *port)
{
    stm32_family_map_t fmap;
    uintptr_t silicon_ucpd;
    uint32_t cfg1, cr_init;

    if (drv == NULL || cfg == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    for (size_t i = 0u; i < sizeof(*drv); ++i) {
        ((uint8_t *)drv)[i] = 0u;
    }
    drv->cfg        = *cfg;
    drv->bound_port = port;
    drv->cur_rp     = FASTCHG_RP_3P0A;
    drv->cur_pull   = FASTCHG_CC_PULL_RD;

    stm32_get_family_map(cfg->family, cfg->trustzone_secure, &fmap);

    if (cfg->ucpd_instance == 2u && fmap.ucpd2_base == 0u && cfg->ucpd_base_override == 0u) {
        return FASTCHG_ERR_UNSUPPORTED;
    }

    silicon_ucpd      = (cfg->ucpd_instance == 2u) ? fmap.ucpd2_base : fmap.ucpd1_base;
    drv->ucpd_base    = resolve_phy_mmio(cfg->ucpd_base_override,      silicon_ucpd);
    drv->dma_base     = resolve_phy_mmio(cfg->dma_base_override,       fmap.dma_base);
    drv->dmamux_base  = resolve_phy_mmio(cfg->dmamux_base_override,    fmap.dmamux_base);
    drv->rcc_base     = resolve_phy_mmio(cfg->rcc_base_override,       fmap.rcc_base);
    drv->db_ctrl_base = resolve_phy_mmio(cfg->pwr_or_syscfg_override,  fmap.db_ctrl_base);
    drv->uses_gpdma   = fmap.uses_gpdma;
    drv->rx_req_id    = (cfg->ucpd_instance == 2u) ? fmap.rx2_req_id : fmap.rx1_req_id;
    drv->tx_req_id    = (cfg->ucpd_instance == 2u) ? fmap.tx2_req_id : fmap.tx1_req_id;

    if (drv->ucpd_base == 0u) {
        return FASTCHG_ERR_UNSUPPORTED;
    }

    ucpd_enable_clocks(drv);

    /* UCPD kernel clock is fixed 16 MHz HSI16 on all STM32 families:
     * PSC = 1 (8 MHz ucpd_clk), HBITCLKDIV = 13 (~285.7 kbps BMC within 300 kbps +-10%),
     * IFRGAP = 17, TRANSWIN = 8, RXORDSETEN = 0x1B (SOP | SOP' | HardReset | CableReset).
     * CFG1 bits [30:0] MUST be written while UCPDEN = 0! */
    MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = 0u;
    cfg1 = (13UL << UCPD_CFG1_HBITCLKDIV_SHIFT) |
           (17UL << UCPD_CFG1_IFRGAP_SHIFT)     |
           (8UL  << UCPD_CFG1_TRANSWIN_SHIFT)   |
           (1UL  << UCPD_CFG1_PSC_SHIFT)        |
           (0x1BUL << UCPD_CFG1_RXORDSETEN_SHIFT) |
           UCPD_CFG1_TXDMAEN | UCPD_CFG1_RXDMAEN;
    drv->saved_cfg1 = cfg1;
    MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = cfg1;
    MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = cfg1 | UCPD_CFG1_UCPDEN;

    /* Preserve reset bits via RMW while explicitly clearing DBATTEN via ucpd_disable_dead_battery */
    cr_init = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET);
    cr_init &= ~(UCPD_CR_ANAMODE | UCPD_CR_ANASUBMODE_MASK | UCPD_CR_CCENABLE_MASK |
                 UCPD_CR_CC1VCONNEN | UCPD_CR_CC2VCONNEN);
    cr_init |= UCPD_CR_ANAMODE | UCPD_CR_CCENABLE_MASK;
    MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) = cr_init;
    ucpd_disable_dead_battery(drv);

    MMIO32(drv->ucpd_base + UCPD_ICR_OFFSET) = UCPD_ICR_ALL_VALID_MASK;
    MMIO32(drv->ucpd_base + UCPD_IMR_OFFSET) =
        UCPD_SR_TXMSGDISC | UCPD_SR_TXMSGSENT | UCPD_SR_TXMSGABT |
        UCPD_SR_HRSTSENT  | UCPD_SR_RXHRSTDET | UCPD_SR_RXMSGEND |
        UCPD_SR_TYPECEVT1 | UCPD_SR_TYPECEVT2 | UCPD_SR_FRSEVT;

    ucpd_arm_rx_dma(drv);
    return FASTCHG_OK;
}

static fastchg_cc_level_t decode_vstate(uint32_t vstate, fastchg_cc_pull_t pull)
{
    if (pull == FASTCHG_CC_PULL_RP) {
        if (vstate == 0u) { return FASTCHG_CC_SRC_RA; }
        if (vstate == 1u) { return FASTCHG_CC_SRC_RD; }
        return FASTCHG_CC_OPEN;
    }
    switch (vstate & 0x03u) {
    case 1u: return FASTCHG_CC_SNK_DEF;
    case 2u: return FASTCHG_CC_SNK_1P5;
    case 3u: return FASTCHG_CC_SNK_3P0;
    default: return FASTCHG_CC_OPEN;
    }
}

static void hal_cc_get_state(void *ctx, fastchg_cc_level_t *cc1, fastchg_cc_level_t *cc2)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t sr;
    if (drv == NULL || drv->ucpd_base == 0u) {
        if (cc1 != NULL) { *cc1 = FASTCHG_CC_OPEN; }
        if (cc2 != NULL) { *cc2 = FASTCHG_CC_OPEN; }
        return;
    }
    sr = MMIO32(drv->ucpd_base + UCPD_SR_OFFSET);
    if (cc1 != NULL) {
        *cc1 = decode_vstate((sr >> UCPD_SR_TYPEC_VSTATE_CC1_SH) & 0x03u, drv->cur_pull);
    }
    if (cc2 != NULL) {
        *cc2 = decode_vstate((sr >> UCPD_SR_TYPEC_VSTATE_CC2_SH) & 0x03u, drv->cur_pull);
    }
}

static void hal_cc_set_pull(void *ctx, fastchg_cc_pull_t pull)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t cr;
    if (drv == NULL || drv->ucpd_base == 0u) {
        return;
    }
    cr = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET);
    drv->cur_pull = pull;
    cr &= ~(UCPD_CR_ANAMODE | UCPD_CR_ANASUBMODE_MASK | UCPD_CR_CCENABLE_MASK |
            UCPD_CR_CC1VCONNEN | UCPD_CR_CC2VCONNEN | UCPD_CR_DBATTEN);
    if (pull == FASTCHG_CC_PULL_RD) {
        cr |= UCPD_CR_ANAMODE | UCPD_CR_CCENABLE_MASK;
    } else if (pull == FASTCHG_CC_PULL_RP) {
        uint32_t sub = (drv->cur_rp == FASTCHG_RP_3P0A) ? 3UL :
                       (drv->cur_rp == FASTCHG_RP_1P5A) ? 2UL : 1UL;
        cr |= (sub << UCPD_CR_ANASUBMODE_SHIFT) | UCPD_CR_CCENABLE_MASK;
    }
    MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) = cr;
    ucpd_pulse_g0_strobe(drv);
}

static void hal_cc_set_rp_level(void *ctx, fastchg_rp_level_t rp)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    if (drv == NULL) {
        return;
    }
    drv->cur_rp = rp;
    if (drv->cur_pull == FASTCHG_CC_PULL_RP) {
        hal_cc_set_pull(ctx, FASTCHG_CC_PULL_RP);
    }
}

/* Silicon-exact VCONN control: disable Rp/Rd on the VCONN CC pin & assert CCxVCONNEN */
static void hal_vconn_enable(void *ctx, uint8_t cc_pin, bool enable)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t cr;
    uint32_t cc_en_bit    = (cc_pin == 1u) ? UCPD_CR_CC1ENABLE  : UCPD_CR_CC2ENABLE;
    uint32_t vconn_en_bit = (cc_pin == 1u) ? UCPD_CR_CC1VCONNEN : UCPD_CR_CC2VCONNEN;

    if (drv == NULL || drv->ucpd_base == 0u) {
        return;
    }
    cr = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) & ~UCPD_CR_DBATTEN;
    if (enable) {
        cr &= ~cc_en_bit;
        cr |= vconn_en_bit;
    } else {
        cr &= ~vconn_en_bit;
        if (drv->cur_pull != FASTCHG_CC_PULL_OPEN) {
            cr |= cc_en_bit;
        }
    }
    MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) = cr;
    ucpd_pulse_g0_strobe(drv);
}

static void hal_pd_phy_set_rx_roles(void *ctx, fastchg_role_t pwr_role,
                                    fastchg_data_role_t data_role, uint8_t active_cc_pin,
                                    bool enable_sop_prime)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t cr;
    FASTCHG_UNUSED(pwr_role);
    FASTCHG_UNUSED(data_role);

    if (drv == NULL || drv->ucpd_base == 0u) {
        return;
    }
    cr = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) & ~UCPD_CR_DBATTEN;
    drv->active_cc_pin   = active_cc_pin;
    drv->rx_sop_prime_en = enable_sop_prime;
    if (active_cc_pin == 2u) {
        cr |= UCPD_CR_PHYCCSEL;
    } else {
        cr &= ~UCPD_CR_PHYCCSEL;
    }
    cr |= UCPD_CR_PHYRXEN;
    MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) = cr;
    ucpd_pulse_g0_strobe(drv);
}

static fastchg_status_t hal_pd_phy_send(void *ctx, fastchg_ordered_set_t sop,
                                        const uint8_t *buf, uint16_t len)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint16_t pay_len;
    if (drv == NULL || drv->ucpd_base == 0u ||
        buf == NULL || len < 6u || (len - 4u) > sizeof(drv->tx_dma_buf)) {
        return FASTCHG_ERR_PARAM;
    }
    pay_len = (uint16_t)(len - 4u);
    for (uint16_t i = 0u; i < pay_len; ++i) {
        drv->tx_dma_buf[i] = buf[i];
    }

    MMIO32(drv->ucpd_base + UCPD_TX_ORDSET_OFFSET) =
        (sop == FASTCHG_ORD_SOP_PRIME)  ? UCPD_ORDSET_SOP_PRIME  :
        (sop == FASTCHG_ORD_SOP_DPRIME) ? UCPD_ORDSET_SOP_DPRIME : UCPD_ORDSET_SOP;
    MMIO32(drv->ucpd_base + UCPD_TX_PAYSZ_OFFSET) = pay_len;
    ucpd_arm_tx_dma(drv, pay_len);

    drv->tx_in_flight = true;
    MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) =
        (MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) & ~(UCPD_CR_TXMODE_MASK | UCPD_CR_DBATTEN)) |
        UCPD_CR_TXMODE_NORMAL | UCPD_CR_TXSEND;
    return FASTCHG_OK;
}

static fastchg_status_t hal_pd_phy_send_ordered_set(void *ctx, fastchg_ordered_set_t ord)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t cr;
    if (drv == NULL || drv->ucpd_base == 0u) {
        return FASTCHG_ERR_PARAM;
    }
    cr = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) & ~UCPD_CR_DBATTEN;
    if (ord == FASTCHG_ORD_HARD_RESET) {
        MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) = cr | UCPD_CR_TXHRST;
        return FASTCHG_OK;
    }
    if (ord == FASTCHG_ORD_CABLE_RESET) {
        MMIO32(drv->ucpd_base + UCPD_TX_ORDSET_OFFSET) = UCPD_ORDSET_CABLE_RESET;
        MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) =
            (cr & ~UCPD_CR_TXMODE_MASK) | UCPD_CR_TXMODE_CABLE_RST | UCPD_CR_TXSEND;
        return FASTCHG_OK;
    }
    return FASTCHG_ERR_UNSUPPORTED;
}

/* Silicon-exact BIST Carrier Mode 2 control (RM0444 Sec 38.4.6):
 * Continuous CM2 carrier stops ONLY when UCPDEN is cleared and re-enabled! */
static void hal_pd_phy_bist_cm2(void *ctx, bool enable)
{
    stm32_ucpd_drv_t *drv = (stm32_ucpd_drv_t *)ctx;
    uint32_t cr;
    if (drv == NULL || drv->ucpd_base == 0u) {
        return;
    }
    cr = MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) & ~UCPD_CR_DBATTEN;
    if (enable) {
        MMIO32(drv->ucpd_base + UCPD_CR_OFFSET) =
            (cr & ~UCPD_CR_TXMODE_MASK) | UCPD_CR_TXMODE_BIST_CM2 | UCPD_CR_TXSEND;
    } else if ((cr & UCPD_CR_TXMODE_MASK) == UCPD_CR_TXMODE_BIST_CM2) {
        uint32_t saved_imr = MMIO32(drv->ucpd_base + UCPD_IMR_OFFSET);
        uint32_t clean_cr  = cr & ~(UCPD_CR_TXMODE_MASK | UCPD_CR_TXSEND | UCPD_CR_TXHRST);
        MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = 0u;
        fastchg_dsb();
        MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = drv->saved_cfg1;
        MMIO32(drv->ucpd_base + UCPD_CFG1_OFFSET) = drv->saved_cfg1 | UCPD_CFG1_UCPDEN;
        MMIO32(drv->ucpd_base + UCPD_CR_OFFSET)   = clean_cr;
        ucpd_disable_dead_battery(drv);
        MMIO32(drv->ucpd_base + UCPD_ICR_OFFSET)  = UCPD_ICR_ALL_VALID_MASK;
        MMIO32(drv->ucpd_base + UCPD_IMR_OFFSET)  = saved_imr;
        ucpd_arm_rx_dma(drv);
    }
}

void stm32_ucpd_phy_bind_hal(stm32_ucpd_drv_t *drv, fastchg_hal_t *hal)
{
    if (drv == NULL || hal == NULL) {
        return;
    }
    hal->user_ctx               = drv;
    hal->cc_get_state           = hal_cc_get_state;
    hal->cc_set_pull            = hal_cc_set_pull;
    hal->cc_set_rp_level        = hal_cc_set_rp_level;
    hal->vconn_enable           = hal_vconn_enable;
    hal->pd_phy_set_rx_roles    = hal_pd_phy_set_rx_roles;
    hal->pd_phy_send            = hal_pd_phy_send;
    hal->pd_phy_send_ordered_set= hal_pd_phy_send_ordered_set;
    hal->pd_phy_bist_cm2        = hal_pd_phy_bist_cm2;
}

void stm32_ucpd_irq_handler(stm32_ucpd_drv_t *drv, uint32_t now_ms)
{
    uint32_t sr;
    uint32_t evts = 0u;

    if (drv == NULL || drv->ucpd_base == 0u) {
        return;
    }
    sr = MMIO32(drv->ucpd_base + UCPD_SR_OFFSET);
    MMIO32(drv->ucpd_base + UCPD_ICR_OFFSET) = sr & UCPD_ICR_ALL_VALID_MASK;

    if ((sr & (UCPD_SR_TYPECEVT1 | UCPD_SR_TYPECEVT2)) != 0u) {
        evts |= FASTCHG_ISR_EVT_CC_CHANGE;
    }
    if ((sr & UCPD_SR_TXMSGSENT) != 0u) {
        drv->tx_in_flight = false;
        evts |= FASTCHG_ISR_EVT_PD_TX_DONE;
    }
    if ((sr & (UCPD_SR_TXMSGDISC | UCPD_SR_TXMSGABT | UCPD_SR_TXUND)) != 0u) {
        drv->tx_in_flight = false;
        evts |= FASTCHG_ISR_EVT_PD_TX_DISCARD;
    }
    if ((sr & UCPD_SR_HRSTSENT) != 0u) {
        evts |= FASTCHG_ISR_EVT_PD_HRST_SENT;
    }
    if ((sr & UCPD_SR_RXHRSTDET) != 0u) {
        evts |= FASTCHG_ISR_EVT_PD_HRST_RX;
    }
    if ((sr & UCPD_SR_FRSEVT) != 0u) {
        evts |= FASTCHG_ISR_EVT_FRS_SIGNAL;
    }
    if ((sr & UCPD_SR_RXMSGEND) != 0u) {
        if ((sr & UCPD_SR_RXERR) == 0u && drv->bound_port != NULL) {
            uint16_t paysz  = (uint16_t)(MMIO32(drv->ucpd_base + UCPD_RX_PAYSZ_OFFSET) & 0x3FFu);
            uint32_t rx_ord = MMIO32(drv->ucpd_base + UCPD_RX_ORDSET_OFFSET) & 0x07u;
            fastchg_ordered_set_t sop =
                (rx_ord == 1u) ? FASTCHG_ORD_SOP_PRIME  :
                (rx_ord == 2u) ? FASTCHG_ORD_SOP_DPRIME : FASTCHG_ORD_SOP;

            if (sop == FASTCHG_ORD_SOP || drv->rx_sop_prime_en) {
                fastchg_dcache_invalidate_by_addr(drv->rx_dma_buf, sizeof(drv->rx_dma_buf));
                if (paysz >= 2u && paysz <= sizeof(drv->rx_dma_buf)) {
                    (void)fastchg_port_on_pd_rx_isr(drv->bound_port, sop,
                                                    drv->rx_dma_buf, paysz, false, now_ms);
                    evts |= FASTCHG_ISR_EVT_PD_RX_MSG;
                }
            }
        }
        ucpd_arm_rx_dma(drv);
    }

    if (evts != 0u && drv->bound_port != NULL) {
        fastchg_port_notify_isr(drv->bound_port, evts);
    }
}
