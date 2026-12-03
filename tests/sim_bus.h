/**
 * @file sim_bus.h
 * @brief Deterministic Dual-Peer Virtual USB-C / PD / UFCS / 1-Wire / 2-Wire
 *        Test Bus Simulator for Host Unit & Fuzz Verification.
 */
#ifndef FASTCHG_SIM_BUS_H
#define FASTCHG_SIM_BUS_H

#include "fastchg/api.h"

#define SIM_MAX_QUEUE 8u

typedef struct {
    fastchg_ordered_set_t sop;
    uint16_t              len;
    uint8_t               buf[64];
} sim_pd_pkt_t;

typedef struct sim_bus sim_bus_t;

typedef struct {
    sim_bus_t          *bus;
    uint8_t             side;           /* 0 = Peer A, 1 = Peer B */
    fastchg_cc_pull_t   pull;
    fastchg_rp_level_t  rp;
    bool                vconn_on[2];
    bool                src_vbus_en;
    bool                snk_path_en;
    bool                discharge_en;
    uint32_t            src_set_mv;
    uint32_t            src_set_ma;
    uint16_t            dp_drive_mv;
    uint16_t            dm_drive_mv;
    int16_t             temp_deci_c;

    /* Queued incoming PD packets delivered on step */
    sim_pd_pkt_t        rx_q[SIM_MAX_QUEUE];
    uint8_t             rx_head;
    uint8_t             rx_tail;
    uint8_t             rx_count;
} sim_endpoint_t;

struct sim_bus {
    uint32_t            now_ms;
    bool                connected;
    bool                emarker_50v_5a;
    uint32_t            bus_vbus_mv;
    int32_t             bus_ibus_ma;
    sim_endpoint_t      ep[2];
    fastchg_port_t     *ports[2];
};

void sim_bus_init(sim_bus_t *bus, bool emarker_50v_5a);
void sim_bus_bind_port(sim_bus_t *bus, uint8_t side, fastchg_port_t *port, fastchg_hal_t *out_hal);
void sim_bus_connect(sim_bus_t *bus, bool connected);
void sim_bus_pump(sim_bus_t *bus, uint32_t advance_ms);

#endif /* FASTCHG_SIM_BUS_H */
