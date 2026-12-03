# stm32-fastchg-lib v1.0.0 — Universal STM32 UCPD Multi-Port Fast-Charging Stack

stm32-fastchg-lib v1.0.0 is a strict ISO C99, zero-heap, zero-mutable-globals (0 B .data / 0 B .bss) bidirectional (Sink + Source + DRP) fast-charging protocol stack and multi-port power coordinator engineered for all 7 STM32 MCU families featuring UCPD peripherals.

## Key Capabilities

All 7 STM32 UCPD Families: STM32G0 (dual UCPD1/UCPD2 + UCPDx_STROBE), STM32G4, STM32L5 (TrustZone), STM32U5, STM32H5 (auto KAT fallback on non-crypto H563), STM32H7RS (Cortex-M7 D-Cache coherency), and STM32N6 (Cortex-M55 D-Cache + UCPD_CR DBATTEN RMW clear).

Hardware Accelerators with Live KAT Self-Test: Dedicated hal->accel_ctx separated from per-port hal->user_ctx, driving STM32 CRC (IRQ-safe 32-bit burst), HASH (SHA-256), AES (v1 & v2 ICR +0x308), and CORDIC (Q1.31 cosine thermal derating).

5 Bidirectional Proprietary Fast-Charging Engines:

Xiaomi Mi Turbo / HyperCharge (SVID 0x2717, 33W..210W dual-track PD PPS + UVDM, HMAC-SHA256, 2s/6s watchdog)

OPPO / OnePlus / Realme VOOC / Warp / SuperVOOC (10-bit 2-Wire + SVID 0x22D9, 20W..240W, AES-128-CMAC)

vivo / iQOO FlashCharge & Super FlashCharge (120 us 1-Wire + SVID 0x2D95, 22.5W..200W, AES-128-CMAC)

Huawei / Honor SCP (1-Wire SBR/MBR + SVID 0x12D1, LV-SCP 22.5W/25W & HV-SCP 40W..135W, SCP_REG_CABLE_R IR-drop compensation)

Motorola TurboPower / Ready For (SVID 0x22B8, 68W / 125W / 140W EPR, HMAC-SHA256)

100% Standard Specification Parity: USB Type-C Rev 2.4, USB-PD 2.0–3.3 (SPR, EPR 240W, PPS 3.3–21V, SPR AVS, EPR AVS, deferred multi-chunk Extended Messages, SVDM 1.0/2.0/2.1, bidirectional PR_Swap), UFCS 1.0/2.0 (T/TAF 083-2022), BC1.2, Apple 2.4A, Samsung AFC / SFC 2.0, Huawei FCP, QC 2.0 / 3.0 / 3+ / 4 / 5, MTK PE+ 1.1 / 2.0.

Multi-Port Input & Output Coordinator (1..8 ports): Zero-reset Make-Before-Break two-phase output re-budgeting, shared DC-rail 5V lock (FASTCHG_LOCK_SHARED_5V), automatic SVDM XID C-to-C self-loopback protection (FASTCHG_LOCK_LOOPBACK), multi-input failover/combining, and Charge-Through accounting.

## Build & Verification

make test

make asan

make profile_matrix

make arm_matrix


