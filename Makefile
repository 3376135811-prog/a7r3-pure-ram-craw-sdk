# Sony-A7R3-RAW-Video — Clean-Room C11 Recorder Core & HIL Simulator Makefile

CC      ?= clang
CFLAGS  := -std=c11 -O3 -Wall -Wextra -Werror -Wpedantic -pthread -Iinclude
LDFLAGS := -lm -pthread

BUILD_DIR   := build
HIL_BIN     := $(BUILD_DIR)/hil_camera_bench
STAGE2_BIN  := $(BUILD_DIR)/stage2_shm_loopback
HOST_LIB    := $(BUILD_DIR)/liba7r3_tab7_host.so
OFFLINE_BIN := $(BUILD_DIR)/offline_tab7_host
ARM_OBJ     := $(BUILD_DIR)/a7r3_craw_recorder_armv7.o
PLAT_OBJ    := $(BUILD_DIR)/a7r3_platform_r3_v310_armv7.o
TAB7_OBJ    := $(BUILD_DIR)/a7r3_tab7_addon_armv7.o

.PHONY: all test stage2-loopback offline-host qemu-arm-test studio armv7-check camera-artifacts verify-fw clean

all: $(HIL_BIN) $(STAGE2_BIN) $(HOST_LIB) $(OFFLINE_BIN) armv7-check camera-artifacts

studio:
	python3 tools/a7r3_virtual_camera_studio.py

camera-artifacts: | $(BUILD_DIR)
	python3 tools/build_camera_artifacts.py --self-test

verify-fw: camera-artifacts
	python3 tools/verify_v310_firmware.py --allow-skip

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# 1. Host Hardware-in-the-Loop (HIL) camera simulator & unit test binary
$(HIL_BIN): src/a7r3_craw_recorder.c src/a7r3_platform_r3_v310.c src/a7r3_tab7_addon.c tests/hil_camera_bench.c include/a7r3_craw_protocol.h include/a7r3_craw_recorder.h include/a7r3_platform_r3_v310.h include/a7r3_tab7_addon.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) src/a7r3_craw_recorder.c src/a7r3_platform_r3_v310.c src/a7r3_tab7_addon.c tests/hil_camera_bench.c -o $(HIL_BIN) $(LDFLAGS)

$(STAGE2_BIN): tests/stage2_shm_loopback.c include/a7r3_craw_protocol.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) tests/stage2_shm_loopback.c -o $(STAGE2_BIN) $(LDFLAGS)

$(HOST_LIB): src/a7r3_craw_recorder.c src/a7r3_platform_r3_v310.c src/a7r3_tab7_addon.c include/a7r3_craw_protocol.h include/a7r3_craw_recorder.h include/a7r3_platform_r3_v310.h include/a7r3_tab7_addon.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -fPIC -shared src/a7r3_craw_recorder.c src/a7r3_platform_r3_v310.c src/a7r3_tab7_addon.c -o $(HOST_LIB) $(LDFLAGS)

$(OFFLINE_BIN): tests/offline_tab7_host.c $(HOST_LIB) include/a7r3_tab7_addon.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) tests/offline_tab7_host.c -o $(OFFLINE_BIN) $(LDFLAGS) -ldl

stage2-loopback: $(STAGE2_BIN)
	./$(STAGE2_BIN)

offline-host: $(HOST_LIB) $(OFFLINE_BIN)
	./$(OFFLINE_BIN) $(HOST_LIB)

qemu-arm-test:
	python3 tools/run_qemu_arm_tests.py

# 2. Bare-metal ARMv7 Cortex-A9/Cortex-A5 Thumb-2 freestanding compilation & strict ISA check:
#    - `-mfloat-abi=soft -mfpu=none`: forbids NEON/VFP (`vmov`/`vpush`) which panic in `LIRO` kernel (`FPEXC.EN=0`) & Cortex-A5!
#    - `-mno-unaligned-access`: forbids unaligned `LDR`/`STR` on `/dev/mem` (`O_SYNC` Device memory)
#    - `-Wframe-larger-than=256`: guarantees <256B stack per frame inside 8 KiB Linux kernel stack
ARM_CFLAGS := --target=armv7-none-eabi -mcpu=cortex-a9 -mthumb -mfloat-abi=soft -mfpu=none \
              -mno-unaligned-access -fno-common -ffreestanding -fno-builtin -DA7R3_FREESTANDING_BUILD \
              -std=c11 -Os -Wall -Wextra -Werror -Wpedantic -Wframe-larger-than=256 -Iinclude

armv7-check: src/a7r3_craw_recorder.c src/a7r3_platform_r3_v310.c src/a7r3_tab7_addon.c include/a7r3_craw_protocol.h include/a7r3_craw_recorder.h include/a7r3_platform_r3_v310.h include/a7r3_tab7_addon.h | $(BUILD_DIR)
	$(CC) $(ARM_CFLAGS) -c src/a7r3_craw_recorder.c -o $(ARM_OBJ)
	$(CC) $(ARM_CFLAGS) -c src/a7r3_platform_r3_v310.c -o $(PLAT_OBJ)
	$(CC) $(ARM_CFLAGS) -fPIC -c src/a7r3_tab7_addon.c -o $(TAB7_OBJ)
	@(! nm $(ARM_OBJ) $(PLAT_OBJ) $(TAB7_OBJ) | grep -qE "__aeabi_|\$$a\b") || (echo "Unexpected libgcc or ARM32 instruction!" && exit 1)
	@(! nm -u $(ARM_OBJ) | grep -q ".") || (echo "Unexpected undefined symbol in recorder!" && exit 1)
	@OBJDUMP_BIN="$$(command -v llvm-objdump || xcrun -f llvm-objdump)"; \
	  (! "$$OBJDUMP_BIN" -d --mcpu=cortex-a9 $(ARM_OBJ) $(PLAT_OBJ) $(TAB7_OBJ) | grep -qiE "<unknown>|\b(ldrex|strex|udiv|sdiv|vmov|vldr|vstr|vpush|vpop|vld|vst|vadd|vsub|vmul|vdiv|vcmp|vcvt|vmrs|vmsr)\b") || (echo "Forbidden NEON/VFP/LDREX/DIV/<unknown> instruction in target object!" && exit 1)

test: $(HIL_BIN) $(STAGE2_BIN) $(HOST_LIB) $(OFFLINE_BIN) verify-fw
	./$(HIL_BIN) --self-test --out-dir $(BUILD_DIR)/selftest_tmp
	./$(STAGE2_BIN)
	./$(OFFLINE_BIN) $(HOST_LIB)

clean:
	rm -rf $(BUILD_DIR) tools/lib_a7r3_arw2_dec* tools/__pycache__
