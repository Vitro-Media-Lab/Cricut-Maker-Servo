# Host build: unit tests, the plant simulation, and target-width checks.
# The PIC32 build lives in hal/pic32mx470/Makefile (needs XC32).

CC      ?= gcc
CFLAGS  := -std=c99 -Wall -Wextra -Werror -O2 -g
BUILD   := build

CORE_SRC := $(wildcard core/*.c)
SIM_SRC  := sim/plant.c sim/simhal.c sim/harness.c
TEST_SRC := $(wildcard tests/*.c)

.PHONY: all test sim tune check32 checkmips checkhal check bridge bridge-stickers clean

all: test sim

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/run_tests: $(CORE_SRC) $(SIM_SRC) $(TEST_SRC) $(wildcard core/*.h sim/*.h tests/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $(CORE_SRC) $(SIM_SRC) $(TEST_SRC) -lm

$(BUILD)/scenarios: $(CORE_SRC) $(SIM_SRC) sim/scenarios.c $(wildcard core/*.h sim/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $(CORE_SRC) $(SIM_SRC) sim/scenarios.c -lm

$(BUILD)/tune: $(CORE_SRC) $(SIM_SRC) sim/tune.c $(wildcard core/*.h sim/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $(CORE_SRC) $(SIM_SRC) sim/tune.c -lm

$(BUILD)/simport: $(CORE_SRC) $(SIM_SRC) sim/simport.c $(wildcard core/*.h sim/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $(CORE_SRC) $(SIM_SRC) sim/simport.c -lm

# Vitro Studio's own CricutLink against the simulated machine (needs Node 22
# and the app checkout; APP=/path/to/app). Runs in real time, about a minute.
APP ?= ..
bridge: $(BUILD)/simport
	APP=$(APP) node --no-warnings --experimental-transform-types --import ./tools/app-bridge/register.mjs tools/app-bridge/run.mjs

bridge-stickers: $(BUILD)/simport
	APP=$(APP) node --no-warnings --experimental-transform-types --import ./tools/app-bridge/register.mjs tools/app-bridge/stickers.mjs

test: $(BUILD)/run_tests
	./$(BUILD)/run_tests

sim: $(BUILD)/scenarios
	./$(BUILD)/scenarios

tune: $(BUILD)/tune
	./$(BUILD)/tune

# The core must also build for a 32-bit target: int, long and pointers are
# 32 bits. Compile only, freestanding (no 32-bit libc headers are installed
# here), with a stub <string.h> declaring the four functions the core uses.
FREE := -ffreestanding -isystem tools/freestanding -std=c99 -Wall -Wextra -Werror -O2

check32: | $(BUILD)
	@for f in $(CORE_SRC); do \
	  $(CC) -m32 $(FREE) -c $$f -o $(BUILD)/m32_$$(basename $$f .c).o || exit 1; \
	done; echo "core compiles for a 32-bit x86 target (-m32)"

# And for the PIC32's own architecture: MIPS32r2 little-endian, soft float
# (the M4K core has no FPU), with clang. Compile only. Any use of float or
# double in the core would show up as calls to soft-float helpers in the
# objects, which `make checkmips` also looks for.
checkmips: | $(BUILD)
	@for f in $(CORE_SRC); do \
	  clang --target=mipsel-unknown-elf -march=mips32r2 -msoft-float $(FREE) \
	    -c $$f -o $(BUILD)/mips_$$(basename $$f .c).o || exit 1; \
	done; echo "core compiles for mipsel (mips32r2, soft float)"
	@if command -v llvm-nm >/dev/null 2>&1; then NM=llvm-nm; else NM=nm; fi; \
	if $$NM $(BUILD)/mips_*.o 2>/dev/null | grep -E ' U __(add|sub|mul|div)(s|d)f3| U __float| U __fix' ; then \
	  echo "float arithmetic found in the core" ; exit 1 ; \
	else echo "no floating point in the core objects"; fi

# The hardware layer's own files (not Harmony's), against a stub of XC32's
# device header: catches C mistakes, not wrong register names. XC32 does that.
checkhal: | $(BUILD)
	@for f in hal/pic32mx470/hal_pic32.c hal/pic32mx470/exceptions.c; do \
	  clang --target=mipsel-unknown-elf -march=mips32r2 -msoft-float -ffreestanding \
	    -isystem tools/xc32stub -isystem tools/freestanding -std=gnu99 -Wall -Wextra -Werror -O1 \
	    -c $$f -o $(BUILD)/hal_$$(basename $$f .c).o || exit 1; \
	done; echo "hal/pic32mx470 (own files) compiles against the stub device header"

check: test check32 checkmips checkhal

clean:
	rm -rf $(BUILD)
