/**
 * @file api.h
 * @brief Ergonomic High-Level Application API for Single-Port & Multi-Port
 *        Fast-Charging Systems (`stm32-fastchg-lib` v1.0.0).
 */
#ifndef FASTCHG_API_H
#define FASTCHG_API_H

#include "fastchg.h"
#include "multiport.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Quick-setup helper for a Sink-only port (e.g. battery charger, tool,
 *        camera hub input, soldering iron, or USB-C trigger module).
 */
fastchg_status_t fastchg_api_open_sink(fastchg_port_t *port,
                                       uint8_t port_id,
                                       const fastchg_hal_t *hal,
                                       const fastchg_key_store_t *keys,
                                       uint32_t target_mv,
                                       uint32_t target_ma,
                                       bool allow_epr_240w,
                                       fastchg_event_cb_t cb,
                                       void *user_data);

/**
 * @brief Quick-setup helper for a Source or DRP port (e.g. GaN charger,
 *        power bank, automotive USB-C module, or multi-slot battery hub).
 */
fastchg_status_t fastchg_api_open_source_or_drp(fastchg_port_t *port,
                                                uint8_t port_id,
                                                const fastchg_hal_t *hal,
                                                const fastchg_key_store_t *keys,
                                                bool is_drp,
                                                uint32_t max_power_mw,
                                                uint16_t vid,
                                                uint16_t pid,
                                                fastchg_event_cb_t cb,
                                                void *user_data);

/**
 * @brief Human-readable ASCII name for any `fastchg_proto_t` enumeration value.
 */
const char *fastchg_api_proto_name(fastchg_proto_t proto);

/**
 * @brief Snapshot active contract safely.
 */
fastchg_status_t fastchg_api_get_contract(const fastchg_port_t *port,
                                          fastchg_contract_t *out_contract);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_API_H */
