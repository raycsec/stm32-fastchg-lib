# stm32-fastchg-lib v1.0.0 — Strict ISO C99 Host & 7-Family ARM Matrix Makefile
CC     ?= gcc
ARM_CC ?= arm-none-eabi-gcc
CFLAGS := -std=c99 -O2 -Wall -Wextra -Wpedantic -Werror \
          -Wshadow -Wundef -Wstrict-prototypes \
          -Iinclude -Isrc -Iport/stm32_ucpd -Iport/stm32g0b1

CORE_SRCS := \
    src/crc_sw.c \
    src/crypto_sw.c \
    src/interlock.c \
    src/pd/pd_prl.c \
    src/pd/pd_typec.c \
    src/pd/pd_ext_msgs.c \
    src/pd/pd_pe.c \
    src/dpdm/dpdm_engine.c \
    src/vendor/vendor_xiaomi_vdm.c \
    src/vendor/vendor_vooc.c \
    src/vendor/vendor_vivo_fc.c \
    src/vendor/vendor_huawei_scp.c \
    src/vendor/vendor_moto_vdm.c \
    src/proto_scanner.c \
    src/policy_arbiter.c \
    src/multiport_manager.c \
    src/fastchg.c \
    src/fastchg_api.c

PORT_SRCS := \
    port/stm32_ucpd/stm32_ucpd_phy.c \
    port/stm32_ucpd/stm32_hw_accel.c \
    port/stm32_ucpd/stm32_dpdm_hal_template.c \
    port/stm32g0b1/stm32g0b1_ucpd.c \
    port/stm32g0b1/stm32g0b1_hw_crc.c \
    port/stm32g0b1/stm32g0b1_board_example.c

BUILD_DIR := build

.PHONY: all test asan profile_matrix arm_matrix clean

all: test

test:
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CORE_SRCS) tests/sim_bus.c tests/test_core_and_pd.c -o $(BUILD_DIR)/test_core_and_pd
	$(CC) $(CFLAGS) $(CORE_SRCS) tests/sim_bus.c tests/test_vendors_and_dpdm.c -o $(BUILD_DIR)/test_vendors_and_dpdm
	$(CC) $(CFLAGS) $(CORE_SRCS) $(PORT_SRCS) tests/sim_bus.c tests/test_multiport_and_stm32.c -o $(BUILD_DIR)/test_multiport_and_stm32
	./$(BUILD_DIR)/test_core_and_pd
	./$(BUILD_DIR)/test_vendors_and_dpdm
	./$(BUILD_DIR)/test_multiport_and_stm32

asan:
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -g -fsanitize=address,undefined $(CORE_SRCS) $(PORT_SRCS) tests/sim_bus.c tests/test_core_and_pd.c -o $(BUILD_DIR)/test_asan_core
	$(CC) $(CFLAGS) -g -fsanitize=address,undefined $(CORE_SRCS) $(PORT_SRCS) tests/sim_bus.c tests/test_vendors_and_dpdm.c -o $(BUILD_DIR)/test_asan_vendors
	$(CC) $(CFLAGS) -g -fsanitize=address,undefined $(CORE_SRCS) $(PORT_SRCS) tests/sim_bus.c tests/test_multiport_and_stm32.c -o $(BUILD_DIR)/test_asan_mp
	./$(BUILD_DIR)/test_asan_core
	./$(BUILD_DIR)/test_asan_vendors
	./$(BUILD_DIR)/test_asan_mp

profile_matrix:
	@mkdir -p $(BUILD_DIR)
	printf 'int main(void){return 0;}\n' | $(CC) $(CFLAGS) -DFASTCHG_PROFILE_MINIMAL  $(CORE_SRCS) $(PORT_SRCS) -x c - -o $(BUILD_DIR)/prof_min
	printf 'int main(void){return 0;}\n' | $(CC) $(CFLAGS) -DFASTCHG_PROFILE_STANDARD $(CORE_SRCS) $(PORT_SRCS) -x c - -o $(BUILD_DIR)/prof_std
	printf 'int main(void){return 0;}\n' | $(CC) $(CFLAGS) -DFASTCHG_PROFILE_FULL     $(CORE_SRCS) $(PORT_SRCS) -x c - -o $(BUILD_DIR)/prof_full

arm_matrix:
	@mkdir -p $(BUILD_DIR)/arm
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m0plus -mthumb -ffreestanding -DSTM32G0   $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m4     -mthumb -ffreestanding -DSTM32G4   $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m33    -mthumb -ffreestanding -DSTM32L5   $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m33    -mthumb -ffreestanding -DSTM32U5   $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m33    -mthumb -ffreestanding -DSTM32H5   $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m7     -mthumb -ffreestanding -DSTM32H7RS $(CORE_SRCS) $(PORT_SRCS) -c
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m55    -mthumb -ffreestanding -DSTM32N6   $(CORE_SRCS) $(PORT_SRCS) -c
	@rm -f *.o

clean:
	rm -rf $(BUILD_DIR) *.o
