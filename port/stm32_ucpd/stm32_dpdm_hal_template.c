/**
 * @file stm32_dpdm_hal_template.c
 * @brief Portable STM32 GPIO + ADC + Microsecond Timer Template for D+/D-
 *        Analog Voltage Matrix, 1-Wire (UFCS / Huawei SCP / FCP / vivo 120us),
 *        and 2-Wire Synchronous VOOC/SuperVOOC (`D+ CLK / D- DATA`).
 *
 *        Board integrators supply 6 low-level pin/ADC primitives via
 *        `stm32_dpdm_io_t` without touching protocol framing logic.
 */
#include "fastchg/dpdm.h"

typedef struct {
    void     *board_ctx;
    uint32_t (*get_us)(void *ctx);
    void     (*delay_us)(void *ctx, uint32_t us);
    uint16_t (*read_dp_mv)(void *ctx);
    uint16_t (*read_dm_mv)(void *ctx);
    void     (*drive_analog_mv)(void *ctx, uint16_t dp_mv, uint16_t dm_mv, bool hiz);
    void     (*set_dp_pin)(void *ctx, bool high, bool open_drain_in);
    void     (*set_dm_pin)(void *ctx, bool high, bool open_drain_in);
    bool     (*read_dp_pin)(void *ctx);
    bool     (*read_dm_pin)(void *ctx);
} stm32_dpdm_io_t;

void stm32_dpdm_set_mode_cb(void *ctx, fastchg_dpdm_mode_t mode)
{
    stm32_dpdm_io_t *io = (stm32_dpdm_io_t *)ctx;
    if (io == NULL) {
        return;
    }
    if (mode == FASTCHG_DPDM_HIZ && io->drive_analog_mv != NULL) {
        io->drive_analog_mv(io->board_ctx, 0u, 0u, true);
    } else if (mode == FASTCHG_DPDM_ONEWIRE || mode == FASTCHG_DPDM_TWOWIRE) {
        if (io->set_dp_pin != NULL) { io->set_dp_pin(io->board_ctx, true, true); }
        if (io->set_dm_pin != NULL) { io->set_dm_pin(io->board_ctx, true, true); }
    }
}

void stm32_dpdm_get_mv_cb(void *ctx, uint16_t *dp_mv, uint16_t *dm_mv)
{
    stm32_dpdm_io_t *io = (stm32_dpdm_io_t *)ctx;
    if (io == NULL) {
        return;
    }
    if (dp_mv != NULL && io->read_dp_mv != NULL) { *dp_mv = io->read_dp_mv(io->board_ctx); }
    if (dm_mv != NULL && io->read_dm_mv != NULL) { *dm_mv = io->read_dm_mv(io->board_ctx); }
}

void stm32_dpdm_set_mv_cb(void *ctx, uint16_t dp_mv, uint16_t dm_mv)
{
    stm32_dpdm_io_t *io = (stm32_dpdm_io_t *)ctx;
    if (io != NULL && io->drive_analog_mv != NULL) {
        io->drive_analog_mv(io->board_ctx, dp_mv, dm_mv, false);
    }
}

/* 10-bit Synchronous VOOC / SuperVOOC Transfer over D+ (CLK) and D- (DATA) */
fastchg_status_t stm32_vooc_twowire_xfer_cb(void *ctx, bool is_master,
                                            uint16_t tx_word10, uint16_t *rx_word10,
                                            uint32_t timeout_us)
{
    stm32_dpdm_io_t *io = (stm32_dpdm_io_t *)ctx;
    uint16_t rx = 0u;

    if (io == NULL || io->set_dp_pin == NULL || io->set_dm_pin == NULL ||
        io->read_dp_pin == NULL || io->read_dm_pin == NULL || io->delay_us == NULL) {
        return FASTCHG_ERR_UNSUPPORTED;
    }

    if (is_master) {
        for (int bit = 9; bit >= 0; --bit) {
            bool b = ((tx_word10 >> (unsigned)bit) & 1u) != 0u;
            io->set_dm_pin(io->board_ctx, b, false);
            io->set_dp_pin(io->board_ctx, true, false);
            io->delay_us(io->board_ctx, 50u);
            io->set_dp_pin(io->board_ctx, false, false);
            io->set_dm_pin(io->board_ctx, true, true);
            io->delay_us(io->board_ctx, 50u);
            if (io->read_dm_pin(io->board_ctx)) {
                rx |= (uint16_t)(1u << (unsigned)bit);
            }
        }
    } else {
        uint32_t t0 = (io->get_us != NULL) ? io->get_us(io->board_ctx) : 0u;
        for (int bit = 9; bit >= 0; --bit) {
            while (!io->read_dp_pin(io->board_ctx)) {
                if (io->get_us != NULL && (uint32_t)(io->get_us(io->board_ctx) - t0) > timeout_us) {
                    return FASTCHG_ERR_TIMEOUT;
                }
            }
            if (io->read_dm_pin(io->board_ctx)) {
                rx |= (uint16_t)(1u << (unsigned)bit);
            }
            while (io->read_dp_pin(io->board_ctx)) {
                if (io->get_us != NULL && (uint32_t)(io->get_us(io->board_ctx) - t0) > timeout_us) {
                    return FASTCHG_ERR_TIMEOUT;
                }
            }
            io->set_dm_pin(io->board_ctx, ((tx_word10 >> (unsigned)bit) & 1u) != 0u, false);
            io->delay_us(io->board_ctx, 35u);
            io->set_dm_pin(io->board_ctx, true, true);
        }
    }

    if (rx_word10 != NULL) {
        *rx_word10 = rx;
    }
    return FASTCHG_OK;
}
