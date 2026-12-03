/**
 * @file pd_defs.h
 * @brief USB Power Delivery 2.0 / 3.0 / 3.1 / 3.2 / 3.3 wire constants,
 *        SPR/EPR/PPS/SPR-AVS/EPR-AVS macros, SVDM 1.0/2.0/2.1 bitfields,
 *        BIST modes, and Type-C / PD timers (tDRP = 70 ms per Type-C R2.4).
 */
#ifndef FASTCHG_PD_DEFS_H
#define FASTCHG_PD_DEFS_H

#include <stdint.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PD_SPEC_REV_1_0             0u
#define PD_SPEC_REV_2_0             1u
#define PD_SPEC_REV_3_0             2u

#define PD_HDR_EXTENDED             (1u << 15)
#define PD_HDR_NDO_SHIFT            12u
#define PD_HDR_NDO_MASK             0x7000u
#define PD_HDR_MSG_ID_SHIFT         9u
#define PD_HDR_MSG_ID_MASK          0x0E00u
#define PD_HDR_PWR_ROLE_SRC         (1u << 8)
#define PD_HDR_SPEC_REV_SHIFT       6u
#define PD_HDR_SPEC_REV_MASK        0x00C0u
#define PD_HDR_DATA_ROLE_DFP        (1u << 5)
#define PD_HDR_MSG_TYPE_MASK        0x001Fu

#define PD_MAKE_HDR(type, pwr_src, data_dfp, rev, msg_id, ndo, ext) \
    ((uint16_t)( \
        ((uint16_t)((type) & 0x1Fu)) | \
        ((data_dfp) ? PD_HDR_DATA_ROLE_DFP : 0u) | \
        ((uint16_t)(((rev) & 0x03u) << PD_HDR_SPEC_REV_SHIFT)) | \
        ((pwr_src)  ? PD_HDR_PWR_ROLE_SRC  : 0u) | \
        ((uint16_t)(((msg_id) & 0x07u) << PD_HDR_MSG_ID_SHIFT)) | \
        ((uint16_t)(((ndo) & 0x07u) << PD_HDR_NDO_SHIFT)) | \
        ((ext)      ? PD_HDR_EXTENDED      : 0u)))

#define PD_HDR_GET_TYPE(h)          ((uint8_t)((h) & PD_HDR_MSG_TYPE_MASK))
#define PD_HDR_GET_NDO(h)           ((uint8_t)(((h) >> PD_HDR_NDO_SHIFT) & 0x07u))
#define PD_HDR_GET_MSG_ID(h)        ((uint8_t)(((h) >> PD_HDR_MSG_ID_SHIFT) & 0x07u))
#define PD_HDR_GET_SPEC_REV(h)      ((uint8_t)(((h) >> PD_HDR_SPEC_REV_SHIFT) & 0x03u))
#define PD_HDR_IS_EXT(h)            (((h) & PD_HDR_EXTENDED) != 0u)

#define PD_EXT_HDR_CHUNKED          (1u << 15)
#define PD_EXT_HDR_CHUNK_NUM_SHIFT  11u
#define PD_EXT_HDR_REQ_CHUNK        (1u << 10)
#define PD_EXT_HDR_DATA_SIZE_MASK   0x01FFu
#define PD_EXT_MAX_CHUNK_LEN        26u

#define PD_MAKE_EXT_HDR(chunked, chunk_num, req_chunk, data_size) \
    ((uint16_t)( \
        ((chunked)   ? PD_EXT_HDR_CHUNKED   : 0u) | \
        ((uint16_t)(((chunk_num) & 0x0Fu) << PD_EXT_HDR_CHUNK_NUM_SHIFT)) | \
        ((req_chunk) ? PD_EXT_HDR_REQ_CHUNK : 0u) | \
        ((uint16_t)((data_size) & PD_EXT_HDR_DATA_SIZE_MASK))))

/* Control Message Types */
#define PD_CTRL_GOOD_CRC            0x01u
#define PD_CTRL_GOTO_MIN            0x02u
#define PD_CTRL_ACCEPT              0x03u
#define PD_CTRL_REJECT              0x04u
#define PD_CTRL_PING                0x05u
#define PD_CTRL_PS_RDY              0x06u
#define PD_CTRL_GET_SOURCE_CAP      0x07u
#define PD_CTRL_GET_SINK_CAP        0x08u
#define PD_CTRL_DR_SWAP             0x09u
#define PD_CTRL_PR_SWAP             0x0Au
#define PD_CTRL_VCONN_SWAP          0x0Bu
#define PD_CTRL_WAIT                0x0Cu
#define PD_CTRL_SOFT_RESET          0x0Du
#define PD_CTRL_DATA_RESET          0x0Eu
#define PD_CTRL_DATA_RESET_COMPLETE 0x0Fu
#define PD_CTRL_NOT_SUPPORTED       0x10u
#define PD_CTRL_GET_SOURCE_CAP_EXT  0x11u
#define PD_CTRL_GET_STATUS          0x12u
#define PD_CTRL_FR_SWAP             0x13u
#define PD_CTRL_GET_PPS_STATUS      0x14u
#define PD_CTRL_GET_COUNTRY_CODES   0x15u
#define PD_CTRL_GET_SINK_CAP_EXT    0x16u
#define PD_CTRL_GET_SOURCE_INFO     0x17u
#define PD_CTRL_GET_REVISION        0x18u

/* Data Message Types */
#define PD_DATA_SOURCE_CAP          0x01u
#define PD_DATA_REQUEST             0x02u
#define PD_DATA_BIST                0x03u
#define PD_DATA_SINK_CAP            0x04u
#define PD_DATA_BATTERY_STATUS      0x05u
#define PD_DATA_ALERT               0x06u
#define PD_DATA_GET_COUNTRY_INFO    0x07u
#define PD_DATA_ENTER_USB           0x08u
#define PD_DATA_EPR_REQUEST         0x09u
#define PD_DATA_EPR_MODE            0x0Au
#define PD_DATA_SOURCE_INFO         0x0Bu
#define PD_DATA_REVISION            0x0Cu
#define PD_DATA_VENDOR_DEFINED      0x0Fu

/* Extended Message Types */
#define PD_EXT_SOURCE_CAP_EXT       0x01u
#define PD_EXT_STATUS               0x02u
#define PD_EXT_GET_BATTERY_CAP      0x03u
#define PD_EXT_GET_BATTERY_STATUS   0x04u
#define PD_EXT_BATTERY_CAP          0x05u
#define PD_EXT_GET_MFR_INFO         0x06u
#define PD_EXT_MFR_INFO             0x07u
#define PD_EXT_SECURITY_REQ         0x08u
#define PD_EXT_SECURITY_RESP        0x09u
#define PD_EXT_FW_UPDATE_REQ        0x0Au
#define PD_EXT_FW_UPDATE_RESP       0x0Bu
#define PD_EXT_PPS_STATUS           0x0Cu
#define PD_EXT_COUNTRY_INFO         0x0Du
#define PD_EXT_COUNTRY_CODES        0x0Eu
#define PD_EXT_SINK_CAP_EXT         0x0Fu
#define PD_EXT_EXTENDED_CONTROL     0x10u
#define PD_EXT_EPR_SOURCE_CAP       0x11u
#define PD_EXT_EPR_SINK_CAP         0x12u
#define PD_EXT_VENDOR_DEFINED_EXT   0x1Eu

#define PD_EXT_CTRL_EPR_GET_SRC_CAP 0x01u
#define PD_EXT_CTRL_EPR_GET_SNK_CAP 0x02u
#define PD_EXT_CTRL_EPR_KEEP_ALIVE  0x03u
#define PD_EXT_CTRL_EPR_KEEP_ACK    0x04u

#define PD_EPR_ACTION_ENTER         0x01u
#define PD_EPR_ACTION_ENTER_ACK     0x02u
#define PD_EPR_ACTION_ENTER_OK      0x03u
#define PD_EPR_ACTION_ENTER_FAILED  0x04u
#define PD_EPR_ACTION_EXIT          0x05u

#define PD_BDO_MODE_CARRIER_2       5u
#define PD_BDO_MODE_TEST_DATA       8u

#define PD_PDO_TYPE_FIXED           0u
#define PD_PDO_TYPE_BATTERY         1u
#define PD_PDO_TYPE_VARIABLE        2u
#define PD_PDO_TYPE_APDO            3u

#define PD_APDO_SUBTYPE_SPR_PPS     0u
#define PD_APDO_SUBTYPE_EPR_AVS     1u
#define PD_APDO_SUBTYPE_SPR_AVS     2u

#define PD_PDO_GET_TYPE(pdo)        (((pdo) >> 30) & 0x03u)
#define PD_PDO_GET_APDO_SUB(pdo)    (((pdo) >> 28) & 0x03u)

#define PD_PDO_FIXED_MAKE(mv, ma, flags) \
    (((uint32_t)(flags) & 0x3FF00000UL) | \
     ((((uint32_t)(mv) / 50u) & 0x3FFUL) << 10) | \
     (((uint32_t)(ma) / 10u) & 0x3FFUL))

#define PD_PDO_FIXED_MV(pdo)        ((((pdo) >> 10) & 0x3FFu) * 50u)
#define PD_PDO_FIXED_MA(pdo)        (((pdo) & 0x3FFu) * 10u)

#define PD_APDO_PPS_MAKE(min_mv, max_mv, max_ma, pwr_limited) \
    ((3UL << 30) | \
     ((pwr_limited) ? (1UL << 27) : 0UL) | \
     ((((uint32_t)(max_mv) / 100u) & 0xFFUL) << 17) | \
     ((((uint32_t)(min_mv) / 100u) & 0xFFUL) << 8)  | \
     (((uint32_t)(max_ma) / 50u) & 0x7FUL))

#define PD_APDO_PPS_MAX_MV(pdo)     ((((pdo) >> 17) & 0xFFu) * 100u)
#define PD_APDO_PPS_MIN_MV(pdo)     ((((pdo) >> 8)  & 0xFFu) * 100u)
#define PD_APDO_PPS_MAX_MA(pdo)     (((pdo) & 0x7Fu) * 50u)
#define PD_APDO_PPS_PWR_LIM(pdo)    (((pdo) & (1UL << 27)) != 0u)

/* USB-PD 3.2 SPR AVS APDO (Subtype = 10b): MaxI_9_15V[19:10]*10mA, MaxI_15_20V[9:0]*10mA */
#define PD_APDO_SPR_AVS_MAKE(ma_9_15v, ma_15_20v) \
    ((3UL << 30) | (2UL << 28) | \
     ((((uint32_t)(ma_9_15v) / 10u) & 0x3FFUL) << 10) | \
     (((uint32_t)(ma_15_20v) / 10u) & 0x3FFUL))

#define PD_APDO_SPR_AVS_MA_15V(pdo) ((((pdo) >> 10) & 0x3FFu) * 10u)
#define PD_APDO_SPR_AVS_MA_20V(pdo) (((pdo) & 0x3FFu) * 10u)

/* EPR AVS APDO (Subtype = 01b) */
#define PD_APDO_EPR_AVS_MAKE(min_mv, max_mv, pdp_w) \
    ((3UL << 30) | (1UL << 28) | \
     ((((uint32_t)(max_mv) / 100u) & 0x1FFUL) << 17) | \
     ((((uint32_t)(min_mv) / 100u) & 0xFFUL) << 8)   | \
     ((uint32_t)(pdp_w) & 0xFFUL))

#define PD_APDO_EPR_AVS_MAX_MV(pdo) ((((pdo) >> 17) & 0x1FFu) * 100u)
#define PD_APDO_EPR_AVS_MIN_MV(pdo) ((((pdo) >> 8)  & 0xFFu)  * 100u)
#define PD_APDO_EPR_AVS_PDP_W(pdo)  ((pdo) & 0xFFu)

#define PD_RDO_FIXED_MAKE(pos, op_ma, max_ma, mismatch, epr_cap, unchunked) \
    ((((uint32_t)(pos) & 0x0FUL) << 28) | \
     ((mismatch)  ? (1UL << 26) : 0UL) | \
     (1UL << 25) | (1UL << 24) | \
     ((unchunked) ? (1UL << 23) : 0UL) | \
     ((epr_cap)   ? (1UL << 22) : 0UL) | \
     ((((uint32_t)(op_ma) / 10u) & 0x3FFUL) << 10) | \
     (((uint32_t)(max_ma) / 10u) & 0x3FFUL))

#define PD_RDO_PPS_MAKE(pos, out_mv, op_ma, epr_cap, unchunked) \
    ((((uint32_t)(pos) & 0x0FUL) << 28) | \
     (1UL << 25) | (1UL << 24) | \
     ((unchunked) ? (1UL << 23) : 0UL) | \
     ((epr_cap)   ? (1UL << 22) : 0UL) | \
     ((((uint32_t)(out_mv) / 20u) & 0xFFFUL) << 9) | \
     (((uint32_t)(op_ma) / 50u) & 0x7FUL))

#define PD_RDO_AVS_MAKE(pos, out_mv_100step, op_ma, epr_cap, unchunked) \
    ((((uint32_t)(pos) & 0x0FUL) << 28) | \
     (1UL << 25) | (1UL << 24) | \
     ((unchunked) ? (1UL << 23) : 0UL) | \
     ((epr_cap)   ? (1UL << 22) : 0UL) | \
     ((((((uint32_t)(out_mv_100step) / 100u) * 4u)) & 0xFFFUL) << 9) | \
     (((uint32_t)(op_ma) / 50u) & 0x7FUL))

/* SVDM Constants — USB-PD 3.2 Table 6-41: B14:13 = Major (00b=1.0, 01b=2.x), B12:11 = Minor (00b=.0, 01b=.1) */
#define PD_SVID_PD_SID              0xFF00u
#define PD_SVID_DISPLAYPORT         0xFF01u
#define PD_SVID_THUNDERBOLT         0x8087u
#define PD_SVID_XIAOMI              0x2717u
#define PD_SVID_OPPO_VOOC           0x22D9u
#define PD_SVID_VIVO                0x2D95u
#define PD_SVID_HUAWEI              0x12D1u
#define PD_SVID_MOTOROLA            0x22B8u

#define PD_VDM_STRUCTURED           (1UL << 15)
#define PD_SVDM_VER_MAJ_1_0         0u
#define PD_SVDM_VER_MAJ_2_X         1u
#define PD_SVDM_VER_MIN_0           0u
#define PD_SVDM_VER_MIN_1           1u

#define PD_SVDM_CMD_DISC_ID         0x01u
#define PD_SVDM_CMD_DISC_SVIDS      0x02u
#define PD_SVDM_CMD_DISC_MODES      0x03u
#define PD_SVDM_CMD_ENTER_MODE      0x04u
#define PD_SVDM_CMD_EXIT_MODE       0x05u
#define PD_SVDM_CMD_ATTENTION       0x06u

#define PD_SVDM_CMDT_REQ            0u
#define PD_SVDM_CMDT_ACK            1u
#define PD_SVDM_CMDT_NAK            2u
#define PD_SVDM_CMDT_BUSY           3u

#define PD_MAKE_SVDM_HDR(svid, ver_maj, ver_min, obj_pos, cmd_type, cmd) \
    ((((uint32_t)(svid) & 0xFFFFUL) << 16) | \
     PD_VDM_STRUCTURED | \
     (((uint32_t)(ver_maj)  & 0x03UL) << 13) | \
     (((uint32_t)(ver_min)  & 0x03UL) << 11) | \
     (((uint32_t)(obj_pos)  & 0x07UL) << 8)  | \
     (((uint32_t)(cmd_type) & 0x03UL) << 6)  | \
     ((uint32_t)(cmd) & 0x1FUL))

/* Timers (PD_T_DRP_TOGGLE_MS = 35 ms => full tDRP cycle = 70 ms in [50..100 ms]) */
#define PD_T_CC_DEBOUNCE_MS         120u
#define PD_T_PD_DEBOUNCE_MS         15u
#define PD_T_ERROR_RECOVERY_MS      30u
#define PD_T_SRC_RECOVER_MS         750u
#define PD_T_DRP_TOGGLE_MS          35u
#define PD_T_DRP_TRY_MS             100u
#define PD_T_DRP_TRY_WAIT_MS        450u
#define PD_T_VSAFE0V_MAX_MV         800u
#define PD_T_VSAFE5V_MIN_MV         4750u
#define PD_T_SAFE_0V_MS             650u

#define PD_T_RECEIVE_MS             1u
#define PD_T_RETRY_TIMEOUT_MS       2u
#define PD_T_SENDER_RESPONSE_MS     27u
#define PD_T_TYPEC_SEND_SRC_CAP_MS  150u
#define PD_T_TYPEC_SINK_WAIT_CAP_MS 450u
#define PD_T_PS_TRANSITION_MS       500u
#define PD_T_PS_TRANSITION_EPR_MS   900u
#define PD_T_PS_SOURCE_OFF_MS       800u
#define PD_T_PS_SOURCE_ON_MS        440u
#define PD_T_PS_HARD_RESET_MS       30u
#define PD_T_SINK_REQUEST_MS        100u
#define PD_T_PPS_REQUEST_MS         7500u
#define PD_T_PPS_TIMEOUT_MS         13000u
#define PD_T_EPR_KEEP_ALIVE_MS      350u
#define PD_T_EPR_SOURCE_TIMEOUT_MS  900u
#define PD_T_CHUNK_SENDER_REQ_MS    27u
#define PD_T_CHUNK_SENDER_RSP_MS    27u
#define PD_T_BIST_CONT_MODE_MS      45u

#define PD_N_RETRY_COUNT_PD3        2u
#define PD_N_RETRY_COUNT_PD2        3u
#define PD_N_CAPS_COUNT             50u
#define PD_N_HARD_RESET_COUNT       2u

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_PD_DEFS_H */
