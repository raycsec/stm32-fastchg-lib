# Changelog

[1.0.0] — Production Multi-Port & 7-Family STM32 Release

## Added

5 Bidirectional (Sink + Source) Proprietary Protocol Engines: Xiaomi Mi Turbo / HyperCharge (33W–210W), OPPO/OnePlus/Realme VOOC/Warp/SuperVOOC (20W–240W), vivo/iQOO FlashCharge & Super FlashCharge (22.5W–200W), Huawei/Honor LV-SCP & HV-SCP (22.5W–135W), and Motorola TurboPower (68W–140W).

Universal 7-Family STM32 UCPD Port (port/stm32_ucpd/): Full bare-metal support for STM32G0, STM32G4, STM32L5, STM32U5, STM32H5, STM32H7RS, and STM32N6 across Legacy DMA+DMAMUX and GPDMA (AN5593 dual-port SAP/DAP & SUSP->SUSPF->RESET), plus SCB 32-byte D-Cache maintenance.

Hardware Acceleration (stm32_hw_accel.c): Dedicated hal->accel_ctx context with live boot KAT self-tests for CRC, HASH (SHA-256), AES (v1 & v2 AES_ICR +0x308), and CORDIC Q1.31 thermal cosine derating, plus constant-time FIPS 180-4 / FIPS 197 / RFC 2104 / RFC 4493 software fallbacks.

Multi-Port Coordinator (fastchg_multiport_t): 1..8 port output policies (PROPORTIONAL, PRIORITY, FIXED_TABLE, EQUAL), zero-reset Make-Before-Break two-phase re-budgeting with Phase-A 15W pre-clamping, shared 5V buck rail lock & restoration, automatic SVDM XID C-to-C self-loopback guard, multi-input failover/combining, and Charge-Through accounting.

Complete Spec Parity: USB Type-C R2.4 (Try.SRC/SNK, dynamic vSinkDisconnectPD for 3.3V PPS), USB-PD 3.3 (SPR AVS, EPR AVS, 240W EPR_Request Copy-PDO, deferred chunking, SVDM 1.0/2.0/2.1, bidirectional PR_Swap), UFCS 2.0 (T/TAF 083-2022 two-frame handshake + 48B HMAC verification + 2B Vendor frames), QC 3.0/3+, and MTK PE+ 1.1/2.0.

## Fixed (from v0.2.0)

Fixed STM32G0B1 UCPD2_BASE (0x4000A400), DMAMUX IDs 58..61, UCPD_TypeDef +0x08 RESERVED0/CFG3 offset alignment, fixed 16 MHz HSI16 UCPD kernel clock prescaling, 20-bit 4B5B TX_ORDSET K-codes, and SYSCFG_CFGR1 UCPDx_STROBE dead-battery / CC latching.

Eliminated Ra VCONN voltage-shift oscillation, 260-byte stack buffer spikes in extended PD messages, Request_Chunk buffer overwrite hazards, and ISO C99 strict-aliasing violations (fastchg_vendor_arena_t union).
