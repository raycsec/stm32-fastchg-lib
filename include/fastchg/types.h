/**
 * @file types.h
 * @brief Core types, protocol enumeration, HAL operations table (with dedicated
 *        `user_ctx` for PHY/Power and `accel_ctx` for HW CRC/Crypto/CORDIC),
 *        telemetry, and math helper prototypes.
 */
#ifndef FASTCHG_TYPES_H
#define FASTCHG_TYPES_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FASTCHG_OK              =  0,
    FASTCHG_ERR_PARAM       = -1,
    FASTCHG_ERR_STATE       = -2,
    FASTCHG_ERR_BUSY        = -3,
    FASTCHG_ERR_TIMEOUT     = -4,
    FASTCHG_ERR_CRC         = -5,
    FASTCHG_ERR_AUTH        = -6,
    FASTCHG_ERR_INTERLOCK   = -7,
    FASTCHG_ERR_UNSUPPORTED = -8,
    FASTCHG_ERR_FAULT       = -9,
    FASTCHG_ERR_NOMEM       = -10
} fastchg_status_t;

typedef enum {
    FASTCHG_ROLE_SNK = 0,
    FASTCHG_ROLE_SRC = 1,
    FASTCHG_ROLE_DRP = 2
} fastchg_role_t;

typedef enum {
    FASTCHG_DATA_UFP = 0,
    FASTCHG_DATA_DFP = 1
} fastchg_data_role_t;

typedef enum {
    FASTCHG_PROTO_NONE = 0,
    FASTCHG_PROTO_USB_DEFAULT_5V,
    FASTCHG_PROTO_TYPEC_1P5A,
    FASTCHG_PROTO_TYPEC_3P0A,

    FASTCHG_PROTO_BC12_SDP,
    FASTCHG_PROTO_BC12_CDP,
    FASTCHG_PROTO_BC12_DCP,
    FASTCHG_PROTO_APPLE_1P0A,
    FASTCHG_PROTO_APPLE_2P1A,
    FASTCHG_PROTO_APPLE_2P4A,
    FASTCHG_PROTO_SAMSUNG_2P0A,

    FASTCHG_PROTO_QC20_A,
    FASTCHG_PROTO_QC20_B,
    FASTCHG_PROTO_QC30,
    FASTCHG_PROTO_QC3_PLUS,
    FASTCHG_PROTO_QC4,
    FASTCHG_PROTO_QC4_PLUS,
    FASTCHG_PROTO_QC5,

    FASTCHG_PROTO_AFC,
    FASTCHG_PROTO_FCP,
    FASTCHG_PROTO_SCP_LV,
    FASTCHG_PROTO_SCP_HV,
    FASTCHG_PROTO_PE_PLUS_11,
    FASTCHG_PROTO_PE_PLUS_20,
    FASTCHG_PROTO_SFC,
    FASTCHG_PROTO_SFC_20,

    FASTCHG_PROTO_PD_SPR,
    FASTCHG_PROTO_PD_PPS,
    FASTCHG_PROTO_PD_EPR,
    FASTCHG_PROTO_PD_AVS,

    FASTCHG_PROTO_UFCS_10,
    FASTCHG_PROTO_UFCS_20,

    FASTCHG_PROTO_MI_TURBO_33W,
    FASTCHG_PROTO_MI_TURBO_55W,
    FASTCHG_PROTO_MI_TURBO_67W,
    FASTCHG_PROTO_MI_HYPER_90W,
    FASTCHG_PROTO_MI_HYPER_120W,
    FASTCHG_PROTO_MI_HYPER_210W,

    FASTCHG_PROTO_VOOC_20W,
    FASTCHG_PROTO_VOOC_30W,
    FASTCHG_PROTO_WARP_50W,
    FASTCHG_PROTO_SUPERVOOC_65W,
    FASTCHG_PROTO_SUPERVOOC_80W,
    FASTCHG_PROTO_SUPERVOOC_100W,
    FASTCHG_PROTO_SUPERVOOC_150W,
    FASTCHG_PROTO_SUPERVOOC_240W,

    FASTCHG_PROTO_VIVO_FC_22P5W,
    FASTCHG_PROTO_VIVO_FC_33W,
    FASTCHG_PROTO_VIVO_FC_44W,
    FASTCHG_PROTO_VIVO_SFC_66W,
    FASTCHG_PROTO_VIVO_SFC_80W,
    FASTCHG_PROTO_VIVO_SFC_120W,
    FASTCHG_PROTO_VIVO_SFC_200W,

    FASTCHG_PROTO_MOTO_TURBO_68W,
    FASTCHG_PROTO_MOTO_TURBO_125W,
    FASTCHG_PROTO_MOTO_TURBO_140W,

    FASTCHG_PROTO_COUNT
} fastchg_proto_t;

FASTCHG_STATIC_ASSERT(FASTCHG_PROTO_COUNT <= 64, proto_enum_fits_in_uint64_mask);

#define FASTCHG_PROTO_BIT(p)  ((uint64_t)1ULL << (uint32_t)(p))

typedef enum {
    FASTCHG_CC_OPEN      = 0,
    FASTCHG_CC_SNK_DEF   = 1,
    FASTCHG_CC_SNK_1P5   = 2,
    FASTCHG_CC_SNK_3P0   = 3,
    FASTCHG_CC_SRC_RA    = 4,
    FASTCHG_CC_SRC_RD    = 5
} fastchg_cc_level_t;

typedef enum {
    FASTCHG_CC_PULL_OPEN = 0,
    FASTCHG_CC_PULL_RD   = 1,
    FASTCHG_CC_PULL_RP   = 2
} fastchg_cc_pull_t;

typedef enum {
    FASTCHG_RP_DEFAULT = 0,
    FASTCHG_RP_1P5A    = 1,
    FASTCHG_RP_3P0A    = 2
} fastchg_rp_level_t;

typedef enum {
    FASTCHG_ORD_SOP         = 0,
    FASTCHG_ORD_SOP_PRIME   = 1,
    FASTCHG_ORD_SOP_DPRIME  = 2,
    FASTCHG_ORD_HARD_RESET  = 3,
    FASTCHG_ORD_CABLE_RESET = 4
} fastchg_ordered_set_t;

typedef enum {
    FASTCHG_DPDM_HIZ      = 0,
    FASTCHG_DPDM_ANALOG   = 1,
    FASTCHG_DPDM_ONEWIRE  = 2,
    FASTCHG_DPDM_TWOWIRE  = 3
} fastchg_dpdm_mode_t;

#define FASTCHG_ISR_EVT_CC_CHANGE     (1UL << 0)
#define FASTCHG_ISR_EVT_PD_RX_MSG     (1UL << 1)
#define FASTCHG_ISR_EVT_PD_TX_DONE    (1UL << 2)
#define FASTCHG_ISR_EVT_PD_TX_DISCARD (1UL << 3)
#define FASTCHG_ISR_EVT_PD_HRST_RX    (1UL << 4)
#define FASTCHG_ISR_EVT_PD_HRST_SENT  (1UL << 5)
#define FASTCHG_ISR_EVT_FRS_SIGNAL    (1UL << 6)
#define FASTCHG_ISR_EVT_DPDM_RX       (1UL << 7)
#define FASTCHG_ISR_EVT_VBUS_FAULT    (1UL << 8)

typedef struct {
    bool     present;
    bool     active_cable;
    bool     epr_capable;
    bool     vooc_special_id;
    uint16_t max_vbus_mv;
    uint16_t max_ibus_ma;
    uint16_t resistance_mohm;
    uint16_t vendor_id;
} fastchg_cable_info_t;

typedef struct {
    uint16_t vbat_mv;
    int16_t  ibat_ma;
    int16_t  tbat_deci_c;
    uint8_t  soc_pct;
    uint8_t  cell_count;
    uint16_t max_vbat_mv;
    uint16_t max_ibat_ma;
} fastchg_bat_telemetry_t;

typedef struct {
    fastchg_proto_t proto;
    fastchg_role_t  role;
    uint32_t        voltage_mv;
    uint32_t        current_ma;
    uint32_t        max_power_mw;
    bool            is_pps_or_direct;
    bool            is_epr;
    bool            auth_verified;
} fastchg_contract_t;

typedef struct fastchg_hal {
    void *user_ctx;   /* Bound to per-port PHY / board context */
    void *accel_ctx;  /* Dedicated context for shared HW CRC / Crypto / CORDIC */

    uint32_t (*get_time_ms)(void *ctx);
    uint32_t (*get_time_us)(void *ctx);

    void (*cc_get_state)(void *ctx, fastchg_cc_level_t *cc1, fastchg_cc_level_t *cc2);
    void (*cc_set_pull)(void *ctx, fastchg_cc_pull_t pull);
    void (*cc_set_rp_level)(void *ctx, fastchg_rp_level_t rp);
    void (*vconn_enable)(void *ctx, uint8_t cc_pin, bool enable);

    fastchg_status_t (*pd_phy_send)(void *ctx, fastchg_ordered_set_t sop,
                                    const uint8_t *buf, uint16_t len);
    fastchg_status_t (*pd_phy_send_ordered_set)(void *ctx, fastchg_ordered_set_t ord);
    void (*pd_phy_set_rx_roles)(void *ctx, fastchg_role_t pwr_role,
                                fastchg_data_role_t data_role, uint8_t active_cc_pin,
                                bool enable_sop_prime);
    void (*pd_phy_bist_cm2)(void *ctx, bool enable);

    uint32_t (*vbus_get_mv)(void *ctx);
    int32_t  (*ibus_get_ma)(void *ctx);
    void     (*vbus_discharge)(void *ctx, bool enable);
    fastchg_status_t (*src_set_vbus_mv_ma)(void *ctx, uint32_t mv, uint32_t ma);
    void     (*src_enable_vbus)(void *ctx, bool enable);
    void     (*snk_enable_path)(void *ctx, bool enable);
    void     (*snk_set_ilim_ma)(void *ctx, uint32_t ma);

    void (*dpdm_set_mode)(void *ctx, fastchg_dpdm_mode_t mode);
    void (*dpdm_get_mv)(void *ctx, uint16_t *dp_mv, uint16_t *dm_mv);
    void (*dpdm_set_mv)(void *ctx, uint16_t dp_mv, uint16_t dm_mv);
    fastchg_status_t (*onewire_transceive)(void *ctx, uint8_t phy_proto,
                                           const uint8_t *tx, uint16_t tx_len,
                                           uint8_t *rx, uint16_t rx_max,
                                           uint16_t *rx_actual, uint32_t timeout_us);
    fastchg_status_t (*twowire_vooc_xfer)(void *ctx, bool is_master,
                                          uint16_t tx_word10, uint16_t *rx_word10,
                                          uint32_t timeout_us);

    int16_t (*get_temp_deci_c)(void *ctx);
    bool    (*get_bat_telemetry)(void *ctx, fastchg_bat_telemetry_t *out_bat);
    bool    (*get_random_bytes)(void *ctx, uint8_t *out, size_t len);

    /* Optional Hardware Accelerators (receive `hal->accel_ctx`) */
    uint32_t (*hw_crc32_pd)(void *accel_ctx, const uint8_t *data, size_t len);
    bool     (*hw_sha256)(void *accel_ctx, const uint8_t *data, size_t len, uint8_t out32[32]);
    bool     (*hw_hmac_sha256)(void *accel_ctx, const uint8_t *key, size_t key_len,
                               const uint8_t *data, size_t data_len, uint8_t out32[32]);
    bool     (*hw_aes128_ecb)(void *accel_ctx, const uint8_t key16[16],
                              const uint8_t in16[16], uint8_t out16[16]);
    uint16_t (*hw_thermal_scale_permil)(void *accel_ctx, int16_t temp_deci_c,
                                        int16_t t_warn_deci_c, int16_t t_crit_deci_c);
} fastchg_hal_t;

uint16_t fastchg_math_thermal_scale_permil(const fastchg_hal_t *hal,
                                           int16_t temp_deci_c,
                                           int16_t t_warn_deci_c,
                                           int16_t t_crit_deci_c);

uint32_t fastchg_math_cable_comp_mv(uint32_t target_mv,
                                    uint32_t ibus_ma,
                                    uint16_t cable_mohm,
                                    uint32_t max_comp_mv);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_TYPES_H */
