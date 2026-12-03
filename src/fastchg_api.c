/**
 * @file fastchg_api.c
 * @brief Ergonomic High-Level Application API & Protocol Name Lookup Table.
 */
#include "fastchg/api.h"

fastchg_status_t fastchg_api_open_sink(fastchg_port_t *port,
                                       uint8_t port_id,
                                       const fastchg_hal_t *hal,
                                       const fastchg_key_store_t *keys,
                                       uint32_t target_mv,
                                       uint32_t target_ma,
                                       bool allow_epr_240w,
                                       fastchg_event_cb_t cb,
                                       void *user_data)
{
    fastchg_status_t st;
    uint32_t pdp = (target_mv * target_ma) / 1000000u;
    if (pdp > 240u) { pdp = 240u; }
    if (pdp == 0u)  { pdp = 15u;  }

    st = fastchg_port_init(port, port_id, hal, keys, FASTCHG_ROLE_SNK,
                           0x0483u, 0x5740u, (uint8_t)pdp);
    if (st != FASTCHG_OK) {
        return st;
    }
    port->event_cb        = cb;
    port->event_user_data = user_data;
    return fastchg_port_set_sink_request(port, target_mv, target_ma, true, allow_epr_240w);
}

fastchg_status_t fastchg_api_open_source_or_drp(fastchg_port_t *port,
                                                uint8_t port_id,
                                                const fastchg_hal_t *hal,
                                                const fastchg_key_store_t *keys,
                                                bool is_drp,
                                                uint32_t max_power_mw,
                                                uint16_t vid,
                                                uint16_t pid,
                                                fastchg_event_cb_t cb,
                                                void *user_data)
{
    fastchg_status_t st;
    uint32_t pdp = max_power_mw / 1000u;
    if (pdp > 240u) { pdp = 240u; }
    if (pdp == 0u)  { pdp = 15u;  }

    st = fastchg_port_init(port, port_id, hal, keys,
                           is_drp ? FASTCHG_ROLE_DRP : FASTCHG_ROLE_SRC,
                           vid, pid, (uint8_t)pdp);
    if (st != FASTCHG_OK) {
        return st;
    }
    port->event_cb        = cb;
    port->event_user_data = user_data;
    return fastchg_port_set_source_budget(port, max_power_mw, false, 0u);
}

fastchg_status_t fastchg_api_get_contract(const fastchg_port_t *port,
                                          fastchg_contract_t *out_contract)
{
    if (port == NULL || out_contract == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    *out_contract = port->contract;
    return FASTCHG_OK;
}

const char *fastchg_api_proto_name(fastchg_proto_t proto)
{
    switch (proto) {
        case FASTCHG_PROTO_NONE:             return "NONE";
        case FASTCHG_PROTO_USB_DEFAULT_5V:   return "USB Default 5V";
        case FASTCHG_PROTO_TYPEC_1P5A:       return "Type-C 5V/1.5A";
        case FASTCHG_PROTO_TYPEC_3P0A:       return "Type-C 5V/3.0A";
        case FASTCHG_PROTO_BC12_SDP:         return "BC1.2 SDP";
        case FASTCHG_PROTO_BC12_CDP:         return "BC1.2 CDP";
        case FASTCHG_PROTO_BC12_DCP:         return "BC1.2 DCP";
        case FASTCHG_PROTO_APPLE_1P0A:       return "Apple 5V/1.0A";
        case FASTCHG_PROTO_APPLE_2P1A:       return "Apple 5V/2.1A";
        case FASTCHG_PROTO_APPLE_2P4A:       return "Apple 5V/2.4A";
        case FASTCHG_PROTO_SAMSUNG_2P0A:     return "Samsung 5V/2.0A";
        case FASTCHG_PROTO_QC20_A:           return "QC 2.0 Class A";
        case FASTCHG_PROTO_QC20_B:           return "QC 2.0 Class B (20V)";
        case FASTCHG_PROTO_QC30:             return "QC 3.0 (200mV)";
        case FASTCHG_PROTO_QC3_PLUS:         return "QC 3+ (20mV)";
        case FASTCHG_PROTO_QC4:              return "QC 4";
        case FASTCHG_PROTO_QC4_PLUS:         return "QC 4+";
        case FASTCHG_PROTO_QC5:              return "QC 5 (100W+)";
        case FASTCHG_PROTO_AFC:              return "Samsung AFC";
        case FASTCHG_PROTO_FCP:              return "Huawei FCP";
        case FASTCHG_PROTO_SCP_LV:           return "Huawei LV-SCP (22.5W/25W)";
        case FASTCHG_PROTO_SCP_HV:           return "Huawei HV-SCP (40W-135W)";
        case FASTCHG_PROTO_PE_PLUS_11:       return "MTK PE+ 1.1";
        case FASTCHG_PROTO_PE_PLUS_20:       return "MTK PE+ 2.0";
        case FASTCHG_PROTO_SFC:              return "Samsung SFC (25W)";
        case FASTCHG_PROTO_SFC_20:           return "Samsung SFC 2.0 (45W)";
        case FASTCHG_PROTO_PD_SPR:           return "USB-PD SPR";
        case FASTCHG_PROTO_PD_PPS:           return "USB-PD PPS";
        case FASTCHG_PROTO_PD_EPR:           return "USB-PD EPR (140W-240W)";
        case FASTCHG_PROTO_PD_AVS:           return "USB-PD EPR AVS";
        case FASTCHG_PROTO_UFCS_10:          return "UFCS 1.0";
        case FASTCHG_PROTO_UFCS_20:          return "UFCS 2.0";
        case FASTCHG_PROTO_MI_TURBO_33W:     return "Xiaomi Mi Turbo 33W";
        case FASTCHG_PROTO_MI_TURBO_55W:     return "Xiaomi Mi Turbo 55W";
        case FASTCHG_PROTO_MI_TURBO_67W:     return "Xiaomi Mi Turbo 67W";
        case FASTCHG_PROTO_MI_HYPER_90W:     return "Xiaomi HyperCharge 90W";
        case FASTCHG_PROTO_MI_HYPER_120W:    return "Xiaomi HyperCharge 120W";
        case FASTCHG_PROTO_MI_HYPER_210W:    return "Xiaomi HyperCharge 210W";
        case FASTCHG_PROTO_VOOC_20W:         return "OPPO VOOC 20W";
        case FASTCHG_PROTO_VOOC_30W:         return "OPPO VOOC 4.0 30W";
        case FASTCHG_PROTO_WARP_50W:         return "OnePlus Warp 50W";
        case FASTCHG_PROTO_SUPERVOOC_65W:    return "SuperVOOC 65W";
        case FASTCHG_PROTO_SUPERVOOC_80W:    return "SuperVOOC 80W";
        case FASTCHG_PROTO_SUPERVOOC_100W:   return "SuperVOOC 100W";
        case FASTCHG_PROTO_SUPERVOOC_150W:   return "SuperVOOC 150W";
        case FASTCHG_PROTO_SUPERVOOC_240W:   return "SuperVOOC 240W";
        case FASTCHG_PROTO_VIVO_FC_22P5W:    return "vivo FlashCharge 22.5W";
        case FASTCHG_PROTO_VIVO_FC_33W:      return "vivo FlashCharge 33W";
        case FASTCHG_PROTO_VIVO_FC_44W:      return "vivo FlashCharge 44W";
        case FASTCHG_PROTO_VIVO_SFC_66W:     return "vivo Super FlashCharge 66W";
        case FASTCHG_PROTO_VIVO_SFC_80W:     return "vivo Super FlashCharge 80W";
        case FASTCHG_PROTO_VIVO_SFC_120W:    return "vivo Super FlashCharge 120W";
        case FASTCHG_PROTO_VIVO_SFC_200W:    return "vivo Super FlashCharge 200W";
        case FASTCHG_PROTO_MOTO_TURBO_68W:   return "Motorola TurboPower 68W";
        case FASTCHG_PROTO_MOTO_TURBO_125W:  return "Motorola TurboPower 125W";
        case FASTCHG_PROTO_MOTO_TURBO_140W:  return "Motorola TurboPower 140W";
        default:                             return "UNKNOWN";
    }
}
