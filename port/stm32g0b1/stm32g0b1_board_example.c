/**
 * @file stm32g0b1_board_example.c
 * @brief Reference Dual-Port 140W GaN / Battery Hub Integration on STM32G0B1
 *        using UCPD1 + UCPD2 (`stm32g0b1_ucpd_init`), shared HW CRC32
 *        (`accel_ctx`), and `fastchg_multiport_t` Make-Before-Break sharing.
 */
#include "fastchg/api.h"
#include "stm32g0b1_regs.h"

#if FASTCHG_ENABLE_MULTIPORT

typedef struct {
    fastchg_port_t       ports[2];
    stm32_ucpd_drv_t     ucpd_drv[2];
    stm32_hw_accel_ctx_t hw_acc;
    fastchg_key_store_t  keys;
    fastchg_multiport_t  mp;
} g0b1_dual_port_app_t;

fastchg_status_t g0b1_dual_port_app_setup(g0b1_dual_port_app_t *app,
                                          uint32_t (*get_ms)(void *),
                                          uint32_t (*vbus0_mv)(void *),
                                          uint32_t (*vbus1_mv)(void *));

fastchg_status_t g0b1_dual_port_app_setup(g0b1_dual_port_app_t *app,
                                          uint32_t (*get_ms)(void *),
                                          uint32_t (*vbus0_mv)(void *),
                                          uint32_t (*vbus1_mv)(void *))
{
    fastchg_hal_t hal0 = {0}, hal1 = {0};
    fastchg_status_t st;

    if (app == NULL) {
        return FASTCHG_ERR_PARAM;
    }
    fastchg_key_store_init(&app->keys);

    /* Initialize UCPD1 (DMA1 Ch1/2) & UCPD2 (DMA1 Ch3/4) PHY peripherals on STM32 silicon */
#if defined(__ARM_ARCH) || defined(__arm__)
    st = stm32g0b1_ucpd_init(&app->ucpd_drv[0], 1u, 1u, 2u, 64000000UL, &app->ports[0]);
    if (st != FASTCHG_OK) { return st; }
    st = stm32g0b1_ucpd_init(&app->ucpd_drv[1], 2u, 3u, 4u, 64000000UL, &app->ports[1]);
    if (st != FASTCHG_OK) { return st; }
#endif

    /* Initialize shared STM32G0 hardware CRC accelerator in dedicated accel_ctx */
    stm32_hw_accel_init(&app->hw_acc, STM32_UCPD_FAM_G0, false, 0u, 0u, 0u, 0u, 0u);

    /* Bind Port 0 (UCPD1) & Port 1 (UCPD2) with independent PHY user_ctx + shared accel_ctx */
    stm32_ucpd_phy_bind_hal(&app->ucpd_drv[0], &hal0);
    stm32_ucpd_phy_bind_hal(&app->ucpd_drv[1], &hal1);
    stm32_hw_accel_bind_hal(&app->hw_acc, &hal0);
    stm32_hw_accel_bind_hal(&app->hw_acc, &hal1);
    hal0.get_time_ms = get_ms;
    hal1.get_time_ms = get_ms;
    hal0.vbus_get_mv = vbus0_mv;
    hal1.vbus_get_mv = vbus1_mv;

    st = fastchg_api_open_source_or_drp(&app->ports[0], 0u, &hal0, &app->keys,
                                        true, 140000u, 0x0483u, 0x5741u, NULL, NULL);
    if (st != FASTCHG_OK) { return st; }

    st = fastchg_api_open_source_or_drp(&app->ports[1], 1u, &hal1, &app->keys,
                                        true, 100000u, 0x0483u, 0x5742u, NULL, NULL);
    if (st != FASTCHG_OK) { return st; }

    /* Configure 140W Multi-Port Coordinator with Charge-Through enabled */
    fastchg_mp_init(&app->mp, 140000u, MP_POLICY_FIXED_TABLE, MP_INPUT_SINGLE_PRIO);
    fastchg_mp_enable_charge_through(&app->mp, true, 5000u, 140000u);

    (void)fastchg_mp_register_port(&app->mp, &app->ports[0], 0u, true, 0u, 140000u, 15000u);
    (void)fastchg_mp_register_port(&app->mp, &app->ports[1], 1u, true, 1u, 100000u, 15000u);
    return FASTCHG_OK;
}

#else
typedef int fastchg_g0b1_example_no_mp_tu;
#endif /* FASTCHG_ENABLE_MULTIPORT */
