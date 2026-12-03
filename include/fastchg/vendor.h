/**
 * @file vendor.h
 * @brief Bidirectional (Sink + Source) Proprietary Fast-Charging Engine APIs:
 *        Xiaomi (33-210W), OPPO/VOOC/SuperVOOC (20-240W), vivo (22.5-200W),
 *        Huawei SCP (LV 22.5/25W & HV 40-135W), and Motorola (68-140W).
 */
#ifndef FASTCHG_VENDOR_H
#define FASTCHG_VENDOR_H

#include <stdint.h>
#include <stdbool.h>
#include "pd_pe.h"
#include "dpdm.h"
#include "vendor_keys.h"
#include "interlock.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline void vendor_fill_nonce8(const fastchg_hal_t *hal, uint32_t now_ms,
                                      uint32_t salt, uint8_t out_nonce[8])
{
    uint32_t w0, w1;
    if (hal != NULL && hal->get_random_bytes != NULL &&
        hal->get_random_bytes(hal->user_ctx, out_nonce, 8u)) {
        return;
    }
    w0 = now_ms ^ salt;
    w1 = ((now_ms << 13) | (now_ms >> 19)) ^ (salt * 0x9E3779B1UL);
    out_nonce[0] = (uint8_t)(w0 & 0xFFu);
    out_nonce[1] = (uint8_t)((w0 >> 8) & 0xFFu);
    out_nonce[2] = (uint8_t)((w0 >> 16) & 0xFFu);
    out_nonce[3] = (uint8_t)((w0 >> 24) & 0xFFu);
    out_nonce[4] = (uint8_t)(w1 & 0xFFu);
    out_nonce[5] = (uint8_t)((w1 >> 8) & 0xFFu);
    out_nonce[6] = (uint8_t)((w1 >> 16) & 0xFFu);
    out_nonce[7] = (uint8_t)((w1 >> 24) & 0xFFu);
}

/* 1. Xiaomi Mi Turbo / HyperCharge (SVID 0x2717) */
#define MI_UVDM_CMD_GET_ADAPTER_ID  0x01u
#define MI_UVDM_CMD_GET_CAP_TIER    0x02u
#define MI_UVDM_CMD_AUTH_CHALLENGE  0x03u
#define MI_UVDM_CMD_AUTH_RESPONSE   0x04u
#define MI_UVDM_CMD_PPS_UNLOCK      0x05u
#define MI_UVDM_CMD_HEARTBEAT       0x06u

#define MI_SNK_HEARTBEAT_MS  2000u
#define MI_SRC_WATCHDOG_MS   6000u

void vendor_xiaomi_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                         fastchg_role_t role, uint8_t max_src_tier_w, uint32_t now_ms);

bool vendor_xiaomi_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                           const fastchg_hal_t *hal, fastchg_interlock_t *il,
                           const fastchg_key_store_t *keys,
                           const fastchg_cable_info_t *cable, bool sink_tx_ok,
                           const uint32_t *vdos, uint8_t count, uint32_t now_ms);

uint32_t vendor_xiaomi_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                            const fastchg_hal_t *hal, fastchg_interlock_t *il,
                            const fastchg_key_store_t *keys,
                            const fastchg_cable_info_t *cable, bool sink_tx_ok,
                            uint32_t now_ms, fastchg_proto_t *out_proto,
                            uint32_t *out_mv, uint32_t *out_ma);

/* 2. OPPO / OnePlus / Realme VOOC / Warp / SuperVOOC (2-Wire + VDM 0x22D9) */
#define VOOC_CMD_ADAPTER_INQUIRE  0xA1u
#define VOOC_CMD_CABLE_CHECK      0xA2u
#define VOOC_CMD_AUTH_CHALLENGE   0xA3u
#define VOOC_CMD_BAT_CELL_INFO    0xA4u
#define VOOC_CMD_TELEMETRY_LOOP   0xA5u
#define VOOC_CMD_STOP_FASTCHG     0xA6u

void vendor_vooc_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, bool use_pd_vdm,
                       uint16_t max_tier_watts, uint32_t now_ms);

bool vendor_vooc_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms);

uint32_t vendor_vooc_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma);

/* 3. vivo / iQOO FlashCharge & Super FlashCharge (1-Wire + VDM 0x2D95) */
#define VIVO_CMD_HANDSHAKE      0x51u
#define VIVO_CMD_GET_MAX_POWER  0x52u
#define VIVO_CMD_AUTH_NONCE     0x53u
#define VIVO_CMD_SET_VI_STEP    0x54u
#define VIVO_CMD_KEEPALIVE      0x55u

void vendor_vivo_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, bool use_pd_vdm,
                       uint16_t max_tier_dw, uint32_t now_ms);

bool vendor_vivo_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms);

uint32_t vendor_vivo_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma);

/* 4. Huawei / Honor SCP (1-Wire SBR/MBR + VDM 0x12D1) */
#define SCP_CMD_SBRRD   0x0Bu
#define SCP_CMD_SBRWR   0x0Cu
#define SCP_CMD_MBRRD   0x1Bu
#define SCP_CMD_MBRWR   0x1Cu
#define SCP_ACK_OK      0x08u
#define SCP_ACK_NACK    0x04u

#define SCP_REG_ADP_TYPE0    0x80u
#define SCP_REG_ADP_TYPE1    0x81u
#define SCP_REG_MAX_PWR      0x90u
#define SCP_REG_MAX_VOUT     0x92u
#define SCP_REG_MIN_VOUT     0x94u
#define SCP_REG_MAX_IOUT     0x96u
#define SCP_REG_VSTEP        0x98u
#define SCP_REG_ISTEP        0x99u
#define SCP_REG_CTRL_BYTE0   0xA0u
#define SCP_REG_STATUS_BYTE0 0xA2u
#define SCP_REG_INSIDE_TEMP  0xA6u
#define SCP_REG_CABLE_R      0xA8u
#define SCP_REG_VOUT_SET_H   0xB8u
#define SCP_REG_IOUT_SET_H   0xBAu
#define SCP_REG_VOUT_MEAS_H  0xC8u
#define SCP_REG_IOUT_MEAS_H  0xCAu
#define SCP_REG_KEY_NONCE    0xD0u

void vendor_scp_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                      fastchg_role_t role, bool use_pd_vdm,
                      uint16_t max_tier_watts, uint32_t now_ms);

bool vendor_scp_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                        const fastchg_hal_t *hal, fastchg_interlock_t *il,
                        const fastchg_key_store_t *keys,
                        const fastchg_cable_info_t *cable, bool sink_tx_ok,
                        const uint32_t *vdos, uint8_t count, uint32_t now_ms);

uint32_t vendor_scp_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         fastchg_cable_info_t *cable, bool sink_tx_ok,
                         int16_t local_temp_deci_c, uint32_t now_ms,
                         fastchg_proto_t *out_proto, uint32_t *out_mv, uint32_t *out_ma);

/* 5. Motorola TurboPower / Ready For (SVID 0x22B8) */
#define MOTO_VDM_CMD_QUERY_CAP    0x11u
#define MOTO_VDM_CMD_AUTH_REQ     0x12u
#define MOTO_VDM_CMD_AUTH_RESP    0x13u
#define MOTO_VDM_CMD_TURBO_ENABLE 0x14u

void vendor_moto_start(fastchg_vendor_arena_t *arena, fastchg_interlock_t *il,
                       fastchg_role_t role, uint8_t max_tier_watts, uint32_t now_ms);

bool vendor_moto_on_uvdm(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                         const fastchg_hal_t *hal, fastchg_interlock_t *il,
                         const fastchg_key_store_t *keys,
                         const fastchg_cable_info_t *cable, bool sink_tx_ok,
                         const uint32_t *vdos, uint8_t count, uint32_t now_ms);

uint32_t vendor_moto_step(fastchg_vendor_arena_t *arena, pd_pe_t *pe, pd_prl_t *prl,
                          const fastchg_hal_t *hal, fastchg_interlock_t *il,
                          const fastchg_key_store_t *keys,
                          const fastchg_cable_info_t *cable, bool sink_tx_ok,
                          uint32_t now_ms, fastchg_proto_t *out_proto,
                          uint32_t *out_mv, uint32_t *out_ma);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_VENDOR_H */
