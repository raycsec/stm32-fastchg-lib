/**
 * @file multiport.h
 * @brief Multi-Port Fast-Charging Input & Output Coordinator (1..8 ports):
 *        - Output dynamic power allocation: PROPORTIONAL, PRIORITY, FIXED_TABLE, EQUAL
 *        - Zero-reset Make-Before-Break re-budgeting (shrink existing port PDOs ->
 *          wait PS_RDY -> grant new port power without VBUS drop)
 *        - Shared DC-DC buck rail 5V group lock (`FASTCHG_LOCK_SHARED_5V`)
 *        - Cross-port C-to-C self-loopback detection & protection (`FASTCHG_LOCK_LOOPBACK`)
 *        - Multi-Input priority, seamless failover & dual-input combining
 *        - Charge-Through (simultaneous Sink input + Source output budgeting)
 *        - System-wide thermal & BMS derating + unified tickless `next_wakeup_ms`.
 */
#ifndef FASTCHG_MULTIPORT_H
#define FASTCHG_MULTIPORT_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MP_POLICY_PROPORTIONAL = 0, /* Split in proportion to peer requested power */
    MP_POLICY_PRIORITY     = 1, /* Lowest priority_rank index gets max share first */
    MP_POLICY_FIXED_TABLE  = 2, /* Classic 1C=140W, 2C=100+40W, 3C=65+45+30W table */
    MP_POLICY_EQUAL        = 3  /* Even split across all active output ports */
} fastchg_mp_policy_t;

typedef enum {
    MP_INPUT_SINGLE_PRIO   = 0, /* Highest-power / highest-priority single input */
    MP_INPUT_DUAL_COMBINE  = 1  /* Sum dual Sink inputs up to system charger cap */
} fastchg_mp_input_mode_t;

typedef struct {
    fastchg_port_t *port;
    uint8_t         rail_group_id;      /* Ports with same ID share 1 DC-DC converter */
    bool            independent_buck;   /* false => >=2 active ports on rail lock @ 5V */
    uint8_t         priority_rank;      /* 0 = highest priority */
    uint32_t        port_max_mw;        /* Physical port ceiling (e.g. 140000 or 240000) */
    uint32_t        min_guaranteed_mw;  /* Floor guaranteed when attached (default 7500/15000) */

    /* Runtime coordinator state */
    uint32_t        allocated_out_mw;
    uint32_t        pending_target_mw;
    uint32_t        allocated_in_mw;
    bool            waiting_shrink_ack;
    uint32_t        shrink_deadline_ms;
} fastchg_mp_slot_t;

/* Fixed-table entry for 1..4 active output ports (watts per ranked active port) */
typedef struct {
    uint16_t watts_by_active_cnt[4][4]; /* [active_cnt - 1][rank_idx] */
} fastchg_mp_fixed_table_t;

typedef struct {
    fastchg_mp_slot_t        slots[FASTCHG_MAX_PORTS];
    uint8_t                  port_count;

    fastchg_mp_policy_t      out_policy;
    fastchg_mp_input_mode_t  in_mode;
    fastchg_mp_fixed_table_t fixed_tbl;

    /* System Power Envelope */
    uint32_t                 base_supply_mw;        /* AC/Battery discharge budget */
    uint32_t                 max_combined_in_mw;    /* Max total Sink input power */
    uint32_t                 charge_through_loss_mw;/* Reserved system overhead in passthrough */
    bool                     charge_through_en;

    /* System Thermal Derating */
    int16_t                  sys_temp_deci_c;
    int16_t                  sys_t_warn_deci_c;
    int16_t                  sys_t_crit_deci_c;

    /* Telemetry Summary */
    uint32_t                 effective_out_budget_mw;
    uint32_t                 total_allocated_out_mw;
    uint32_t                 total_active_in_mw;
    int8_t                   primary_input_idx;
    bool                     rebalance_in_progress;

    /* Rolling loopback probe signature */
    uint32_t                 loopback_token;
} fastchg_multiport_t;

void fastchg_mp_init(fastchg_multiport_t *mp,
                     uint32_t base_supply_mw,
                     fastchg_mp_policy_t out_policy,
                     fastchg_mp_input_mode_t in_mode);

fastchg_status_t fastchg_mp_register_port(fastchg_multiport_t *mp,
                                          fastchg_port_t *port,
                                          uint8_t rail_group_id,
                                          bool independent_buck,
                                          uint8_t priority_rank,
                                          uint32_t port_max_mw,
                                          uint32_t min_guaranteed_mw);

void fastchg_mp_set_fixed_table(fastchg_multiport_t *mp,
                                const fastchg_mp_fixed_table_t *tbl);

void fastchg_mp_set_thermal(fastchg_multiport_t *mp,
                            int16_t sys_temp_deci_c,
                            int16_t t_warn_deci_c,
                            int16_t t_crit_deci_c);

void fastchg_mp_enable_charge_through(fastchg_multiport_t *mp,
                                      bool enable,
                                      uint32_t loss_reserve_mw,
                                      uint32_t max_combined_in_mw);

/**
 * @brief Flag a C-to-C cable self-loopback between two local ports (either
 *        detected via matching local XID/UUID or external CC cross-correlation).
 */
fastchg_status_t fastchg_mp_flag_loopback(fastchg_multiport_t *mp,
                                          uint8_t port_a,
                                          uint8_t port_b,
                                          bool latched);

/**
 * @brief Step all registered ports, evaluate shared-rail locks, C-to-C self-loopback
 *        signatures, multi-input budgets, and Make-Before-Break output re-allocation.
 * @return Earliest `next_wakeup_ms` across all ports for tickless MCU sleep (`WFI`).
 */
uint32_t fastchg_mp_step(fastchg_multiport_t *mp, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_MULTIPORT_H */
