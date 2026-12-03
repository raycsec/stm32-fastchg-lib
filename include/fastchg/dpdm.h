/**
 * @file dpdm.h
 * @brief Complete D+/D-, VBUS Current-Pulse & UFCS 1.0/2.0 Bidirectional Engine:
 *        BC1.2, Apple 1.0A/2.1A/2.4A, Samsung 2A, QC 2.0 Class A/B, QC 3.0 (200mV),
 *        QC 3+ (20mV), Samsung AFC (9V/12V), Huawei FCP (9V/12V), MTK PE+ 1.1/2.0,
 *        and UFCS 1.0/2.0 (T/TAF 083-2022 full Control 0x00..0x0F + Data 0x01..0x0E
 *        + Vendor 2-byte VendorID framing).
 */
#ifndef FASTCHG_DPDM_H
#define FASTCHG_DPDM_H

#include <stdint.h>
#include <stdbool.h>
#include "types.h"
#include "interlock.h"
#include "vendor_keys.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FASTCHG_OW_PHY_UFCS         0x01u
#define FASTCHG_OW_PHY_FCP_SCP      0x02u
#define FASTCHG_OW_PHY_AFC          0x03u
#define FASTCHG_OW_PHY_VIVO         0x04u

#define UFCS_ADDR_SOURCE            0x01u
#define UFCS_ADDR_SINK              0x02u
#define UFCS_ADDR_CABLE             0x03u

#define UFCS_VER_1_0                0x01u
#define UFCS_VER_2_0                0x02u

#define UFCS_MSG_CTRL               0x00u
#define UFCS_MSG_DATA               0x01u
#define UFCS_MSG_VENDOR             0x02u

/* UFCS Control Commands 0x00..0x0F */
#define UFCS_CTRL_PING              0x00u
#define UFCS_CTRL_ACK               0x01u
#define UFCS_CTRL_NCK               0x02u
#define UFCS_CTRL_ACCEPT            0x03u
#define UFCS_CTRL_SOFT_RESET        0x04u
#define UFCS_CTRL_POWER_READY       0x05u
#define UFCS_CTRL_GET_OUTPUT_CAP    0x06u
#define UFCS_CTRL_GET_SOURCE_INFO   0x07u
#define UFCS_CTRL_GET_SINK_INFO     0x08u
#define UFCS_CTRL_GET_CABLE_INFO    0x09u
#define UFCS_CTRL_GET_DEVICE_INFO   0x0Au
#define UFCS_CTRL_GET_ERROR_INFO    0x0Bu
#define UFCS_CTRL_DETECT_CABLE_INFO 0x0Cu
#define UFCS_CTRL_START_CABLE_DET   0x0Du
#define UFCS_CTRL_END_CABLE_DET     0x0Eu
#define UFCS_CTRL_EXIT_UFCS_MODE    0x0Fu

/* UFCS Data Commands 0x01..0x0E */
#define UFCS_DATA_OUTPUT_CAP        0x01u
#define UFCS_DATA_REQUEST           0x02u
#define UFCS_DATA_SOURCE_INFO       0x03u
#define UFCS_DATA_SINK_INFO         0x04u
#define UFCS_DATA_CABLE_INFO        0x05u
#define UFCS_DATA_DEVICE_INFO       0x06u
#define UFCS_DATA_ERROR_INFO        0x07u
#define UFCS_DATA_CONFIG_WATCHDOG   0x08u
#define UFCS_DATA_REFUSE            0x09u
#define UFCS_DATA_VERIFY_REQUEST    0x0Au
#define UFCS_DATA_VERIFY_RESPONSE   0x0Bu
#define UFCS_DATA_POWER_CHANGE      0x0Cu
#define UFCS_DATA_CABLE_DET_DATA    0x0Du
#define UFCS_DATA_TEST_REQUEST      0x0Eu

#define UFCS_REFUSE_UNKNOWN_CMD     0x01u
#define UFCS_REFUSE_UNSUPPORTED     0x02u
#define UFCS_REFUSE_BUSY            0x03u
#define UFCS_REFUSE_OUT_OF_RANGE    0x04u
#define UFCS_REFUSE_OTHER           0x05u

typedef struct {
    uint8_t  mode_id;
    uint16_t min_mv;
    uint16_t max_mv;
    uint16_t volt_step_mv;
    uint16_t min_ma;
    uint16_t max_ma;
    uint16_t curr_step_ma;
} ufcs_output_mode_t;

typedef enum {
    DPDM_STAGE_IDLE = 0,
    DPDM_STAGE_BC12_PRIMARY,
    DPDM_STAGE_BC12_SECONDARY,
    DPDM_STAGE_DIVIDER_CHECK,
    DPDM_STAGE_UFCS_PROBE,
    DPDM_STAGE_UFCS_NEGOTIATING,
    DPDM_STAGE_UFCS_AUTH,
    DPDM_STAGE_UFCS_READY,
    DPDM_STAGE_FCP_PROBE,
    DPDM_STAGE_FCP_READY,
    DPDM_STAGE_AFC_PROBE,
    DPDM_STAGE_AFC_READY,
    DPDM_STAGE_QC_HVDCP_WAIT,
    DPDM_STAGE_QC20_READY,
    DPDM_STAGE_QC30_CONT,
    DPDM_STAGE_PE_PLUS_PULSE,
    DPDM_STAGE_PE_PLUS_READY,
    DPDM_STAGE_SRC_SERVING
} dpdm_stage_t;

typedef struct {
    dpdm_stage_t    stage;
    fastchg_role_t  role;
    fastchg_proto_t detected_proto;

    uint32_t        target_mv;
    uint32_t        target_ma;
    uint32_t        negotiated_mv;
    uint32_t        negotiated_ma;
    uint16_t        qc_cont_mv;
    bool            prefer_qc3_cont;
    bool            allow_pe_plus;

    uint8_t         ufcs_msg_num;
    uint8_t         ufcs_rev;
    uint8_t         ufcs_mode_cnt;
    uint8_t         ufcs_selected_mode;
    bool            ufcs_cable_det_rel;
    bool            ufcs_auth_ok;
    uint16_t        ufcs_wdog_ms;
    ufcs_output_mode_t ufcs_modes[4];
    uint8_t         ufcs_nonce[16];

    uint32_t        src_max_mv;
    uint32_t        src_max_ma;

    uint32_t        stage_timer_ms;
    uint32_t        wdog_timer_ms;
    uint8_t         retry_cnt;
    uint8_t         pe_pulse_idx;
} dpdm_engine_t;

void dpdm_engine_init(dpdm_engine_t *eng, fastchg_role_t role);
void dpdm_engine_reset(dpdm_engine_t *eng, const fastchg_hal_t *hal);

void dpdm_engine_set_target(dpdm_engine_t *eng, uint32_t target_mv, uint32_t target_ma);
void dpdm_engine_set_source_limits(dpdm_engine_t *eng, uint32_t max_mv, uint32_t max_ma);

uint32_t dpdm_engine_step(dpdm_engine_t *eng, const fastchg_hal_t *hal,
                          fastchg_interlock_t *il, const fastchg_key_store_t *keys,
                          fastchg_cable_info_t *cable, int16_t temp_deci_c,
                          uint32_t now_ms);

uint16_t ufcs_build_frame(uint8_t dst_addr, uint8_t msg_num, uint8_t rev,
                          uint8_t msg_type, uint8_t cmd,
                          const uint8_t *payload, uint8_t payload_len,
                          uint8_t *out_buf, uint16_t out_max);

uint16_t ufcs_build_vendor_frame(uint8_t dst_addr, uint8_t msg_num, uint8_t rev,
                                 uint16_t vendor_id, const uint8_t *payload,
                                 uint8_t payload_len, uint8_t *out_buf, uint16_t out_max);

bool     ufcs_parse_frame(const uint8_t *raw, uint16_t raw_len,
                          uint8_t *out_addr, uint8_t *out_msg_num, uint8_t *out_rev,
                          uint8_t *out_type, uint8_t *out_cmd,
                          const uint8_t **out_payload, uint8_t *out_payload_len);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_DPDM_H */
