cmake_minimum_required(VERSION 3.16)
project(stm32_fastchg_lib VERSION 1.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(FASTCHG_BUILD_TESTS      "Build host unit & fuzz tests" ON)
option(FASTCHG_BUILD_STM32_PORT "Build universal STM32 UCPD + HW Accel port" ON)
set(FASTCHG_STM32_FAMILY "ALL" CACHE STRING "STM32G0|STM32G4|STM32L5|STM32U5|STM32H5|STM32H7RS|STM32N6|ALL")

set(FASTCHG_STRICT_WARN_FLAGS "")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(FASTCHG_STRICT_WARN_FLAGS
        -Wall -Wextra -Wpedantic -Werror
        -Wshadow -Wundef -Wstrict-prototypes
        -ffunction-sections -fdata-sections
    )
endif()

add_library(fastchg_core STATIC
    src/crc_sw.c
    src/crypto_sw.c
    src/interlock.c
    src/pd/pd_prl.c
    src/pd/pd_typec.c
    src/pd/pd_ext_msgs.c
    src/pd/pd_pe.c
    src/dpdm/dpdm_engine.c
    src/vendor/vendor_xiaomi_vdm.c
    src/vendor/vendor_vooc.c
    src/vendor/vendor_vivo_fc.c
    src/vendor/vendor_huawei_scp.c
    src/vendor/vendor_moto_vdm.c
    src/proto_scanner.c
    src/policy_arbiter.c
    src/multiport_manager.c
    src/fastchg.c
    src/fastchg_api.c
)

target_include_directories(fastchg_core
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(fastchg_core PRIVATE ${FASTCHG_STRICT_WARN_FLAGS})

if(NOT FASTCHG_STM32_FAMILY STREQUAL "ALL")
    target_compile_definitions(fastchg_core PUBLIC ${FASTCHG_STM32_FAMILY})
endif()

if(FASTCHG_BUILD_STM32_PORT)
    add_library(fastchg_stm32_port STATIC
        port/stm32_ucpd/stm32_ucpd_phy.c
        port/stm32_ucpd/stm32_hw_accel.c
        port/stm32_ucpd/stm32_dpdm_hal_template.c
        port/stm32g0b1/stm32g0b1_ucpd.c
        port/stm32g0b1/stm32g0b1_hw_crc.c
        port/stm32g0b1/stm32g0b1_board_example.c
    )
    target_link_libraries(fastchg_stm32_port PUBLIC fastchg_core)
    target_include_directories(fastchg_stm32_port PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32_ucpd
        ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1
    )
    target_compile_options(fastchg_stm32_port PRIVATE ${FASTCHG_STRICT_WARN_FLAGS})
endif()

if(FASTCHG_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
    enable_testing()

    add_executable(test_core_and_pd
        tests/sim_bus.c
        tests/test_core_and_pd.c
    )
    target_link_libraries(test_core_and_pd PRIVATE fastchg_core)
    target_compile_options(test_core_and_pd PRIVATE ${FASTCHG_STRICT_WARN_FLAGS})
    add_test(NAME test_core_and_pd COMMAND test_core_and_pd)

    add_executable(test_vendors_and_dpdm
        tests/sim_bus.c
        tests/test_vendors_and_dpdm.c
    )
    target_link_libraries(test_vendors_and_dpdm PRIVATE fastchg_core)
    target_compile_options(test_vendors_and_dpdm PRIVATE ${FASTCHG_STRICT_WARN_FLAGS})
    add_test(NAME test_vendors_and_dpdm COMMAND test_vendors_and_dpdm)

    if(FASTCHG_BUILD_STM32_PORT)
        add_executable(test_multiport_and_stm32
            tests/sim_bus.c
            tests/test_multiport_and_stm32.c
        )
        target_link_libraries(test_multiport_and_stm32 PRIVATE fastchg_stm32_port fastchg_core)
        target_compile_options(test_multiport_and_stm32 PRIVATE ${FASTCHG_STRICT_WARN_FLAGS})
        add_test(NAME test_multiport_and_stm32 COMMAND test_multiport_and_stm32)
    endif()
endif()
