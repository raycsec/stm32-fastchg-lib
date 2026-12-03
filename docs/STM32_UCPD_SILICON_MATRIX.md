# # STM32 全系列 UCPD 硬件寄存器、时钟、DMA 与加速器映射矩阵

## 1. 七大 STM32 UCPD 家族基址与硬件特性对照表

| STM32 家族 | 内核架构 | UCPD 基址 (NS / S) | DMA 控制器与请求 ID | 死电池 Rd 控制位 | RCC 时钟与硬件加速外设 |

| :--- | :--- | :--- | :--- | :--- | :--- |

| **STM32G0** (G071/G081/G0B1/G0C1) | Cortex-M0+ (64 MHz) | `UCPD1`: `0x4000A000`, `UCPD2`: `0x4000A400` | `DMA1 + DMAMUX1` (`RX1=58, TX1=59, RX2=60, TX2=61`) | `SYSCFG->CFGR1` `UCPD1_STROBE(bit9)` / `UCPD2_STROBE(bit10)` | `HSION=CR.bit8`; `CRCEN=AHBENR(+0x38).bit12` |

| **STM32G4** (G431/G474/G491) | Cortex-M4F (170 MHz) | `UCPD1`: `0x4000A000` | `DMA1 + DMAMUX1` (`RX1=114, TX1=115`) | `PWR->CR3 (+0x08)` `UCPD_DBDIS (bit14)` | `HSION=CR.bit8`; `CRCEN=AHB1ENR(+0x48).bit12`, `CORDICEN=bit3` |

| **STM32L5** (L552/L562) | Cortex-M33 TZ (110 MHz) | `UCPD1`: `0x4000DC00` (`S: 0x5000DC00`) | `DMA1 + DMAMUX1` (`TX1=93, RX1=94`, TZ `SECM|SSEC|DSEC`) | `PWR->CR3 (+0x08)` `UCPD_DBDIS (bit14)` | `HSION=CR.bit8`; `CRCEN=AHB1ENR(+0x48).bit12`, `AESEN/HASHEN=AHB2ENR(+0x4C).bit16/17` |

| **STM32U5** (U575/U585/U5A5/U5G9) | Cortex-M33 TZ (160 MHz) | `UCPD1`: `0x4000DC00` (`S: 0x5000DC00`) | `GPDMA1` (`TX1=90, RX1=91`, Port 1 SRAM, TZ `SECCFGR` + `SSEC|DSEC`) | `PWR->UCPDR (+0x2C)` `UCPD_DBDIS (bit0)` | `HSION=CR.bit8`; `CRC/CORDIC=AHB1ENR(+0x88).bit12/1`, `AES/HASH=AHB2ENR1(+0x8C).bit16/17` |

| **STM32H5** (H503/H523/H533/H563/H573) | Cortex-M33 TZ (250 MHz) | `UCPD1`: `0x4000DC00` (`S: 0x5000DC00`) | `GPDMA1` (`RX1=112, TX1=113`, Port 1 SRAM, TZ `SECCFGR` + `SSEC|DSEC`) | `PWR->UCPDR (+0x2C)` `UCPD_DBDIS (bit0)` | `HSION=CR.bit0`; `CRC/CORDIC=AHB1ENR(+0x88).bit12/14`, `AES/HASH=AHB2ENR(+0x8C).bit16/17` (H563 自动回退软件) |

| **STM32H7RS** (H7R3/H7S3/H7R7/H7S7) | Cortex-M7 D-Cache (600 MHz) | `UCPD1`: `0x4000EC00` | `GPDMA1` (`TX1=98, RX1=99`) + SCB 32B D-Cache 维护 | `PWR->UCPDR (+0x2C)` `UCPD_DBDIS (bit0)` | `HSION=CR.bit0`; `CORDIC=AHB2ENR(+0x13C).bit9`, `HASH=AHB3ENR(+0x158).bit1`, `CRC=AHB4ENR(+0x140).bit19` |

| **STM32N6** (N647/N657) | Cortex-M55 D-Cache TZ (800 MHz) | `UCPD1`: `0x4000FC00` (`S: 0x5000FC00`) | `GPDMA1` (`TX1=138, RX1=139`, TZ `SECCFGR` + `SSEC|DSEC`) + SCB 32B D-Cache | RMW 显式清零 `UCPD1->CR (+0x0C)` `DBATTEN (bit15 = 0)` | `HSION=CR.bit0`; `HASH=AHB3ENR(+0x258).bit1`, `CRC=AHB4ENR(+0x25C).bit19` |

## 2. 关键硅片级寄存器核验要点

1. **UCPD 寄存器偏移 (`UCPD_TypeDef`)**：`CFG1=0x00`, `CFG2=0x04`, `RESERVED0/CFG3=0x08`, `CR=0x0C`, `IMR=0x10`, `SR=0x14`, `ICR=0x18`（合法清零掩码 `0x0010DE7EUL`，覆盖 `TYPECEVT2CF=bit15` 与 `TXUNDCF=bit6`）, `TX_ORDSET=0x1C`, `TX_PAYSZ=0x20`, `TXDR=0x24`, `RX_ORDSET=0x28`, `RX_PAYSZ=0x2C`, `RXDR=0x30`。

2. **固定 16 MHz HSI16 内核时钟**：全系列 STM32 的 `ucpd_ker_ck` 均固定源自 16 MHz `HSI16`（`G0/G4/L5/U5` 为 `RCC_CR.bit8`，`H5/H7RS/N6` 为 `RCC_CR.bit0`），驱动统一配置 `PSC_USBPDCLK = 1 (8 MHz)`、`HBITCLKDIV = 13 (285.7 kbps BMC)`，并在 `UCPDEN = 0` 期间完成 `CFG1` 写入。

3. **BIST Carrier Mode 2 退出序列 (`RM0444 Sec 38.4.6`)**：连续 BIST 载波模式必须通过清零 `UCPDEN = 0` -> 恢复 `saved_cfg1` -> 置位 `UCPDEN = 1` -> 恢复 `CR`/`IMR` 与重装 RX DMA 才能可靠终止。

4. **TrustZone 安全态 DMA 属性 (`AN5593`)**：`trustzone_secure == true` 时，`GPDMA` 自动置位 `GPDMA_SECCFGR.SECx` 与 `GPDMA_CTR1.(SSEC | DSEC)`，`STM32L5` `DMA1` 自动置位 `DMA_CCR.(SECM | SSEC | DSEC)`。

5. **独立 `hal->accel_ctx` 与开机 KAT 自检**：硬件加速器上下文 `hal->accel_ctx` 与每口 PHY 上下文 `hal->user_ctx` 完全解耦，开机自动执行 CRC-32 (`0xCBF43926`)、SHA-256 (`"abc"`)、非对称 FIPS-197 AES-128（兼容 v2 `AES_ICR = +0x308`）及 CORDIC 中点余弦自检。
