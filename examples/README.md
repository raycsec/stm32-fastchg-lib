# Examples

The reference board bring-up lives next to the STM32G0 port:

- `port/stm32g0b1/stm32g0b1_board_example.c` - UCPD1/UCPD2 binding, DP/DM HAL, TIM2 tick and main-loop skeleton.
- `port/stm32_ucpd/stm32_dpdm_hal_template.c` - portable D+/D- HAL template for any STM32 family.

Both files are compiled as part of the library build, so they are kept warning-clean
by CI.
