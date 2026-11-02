# PIC32MX470F512L build for the Cricut Maker 1, with Microchip XC32.
#
#   make                 build/vitro-servo.hex and build/vitro-servo.uf2
#   make XC32_DIR=... DFP=... CUTCUTGO=...
#
# Needs: XC32 (v2.50 or later; free licence is fine at -O1), the PIC32MX
# device family pack (DFP, from MPLAB X's packs folder or packs.download.
# microchip.com), python3, and a checkout of CutcutGo (github.com/virtualabs/
# cutcutgo) for its Harmony 3 USB stack and configuration, which are used
# unmodified except for the files this directory replaces (app.c, app.h,
# interrupts.c, exceptions.c, main.c).
#
# The image is linked to start at 0x1D010000, after the CutcutGo UF2
# bootloader, with the configuration words left to the bootloader
# (BOOTLOADER_MODE), exactly as CutcutGo's "cutcutgo_bl" configuration does.
# The last 8 KB of program flash (0x1D07E000-0x1D07FFFF) are left out of the
# image for the settings journal.

XC32_DIR  ?= /opt/microchip/xc32/v4.35
DFP       ?= /opt/microchip/mplabx/v6.20/packs/Microchip/PIC32MX_DFP/1.6.369
CUTCUTGO  ?= ../../../virtualabs/cutcutgo
PYTHON    ?= python3

CC        := $(XC32_DIR)/bin/xc32-gcc
BIN2HEX   := $(XC32_DIR)/bin/xc32-bin2hex
OBJCOPY   ?= $(XC32_DIR)/bin/xc32-objcopy
PROC      := 32MX470F512L

CFG       := $(CUTCUTGO)/cutcutgo.X/src/config/cutcutgo
CORE      := ../../core
BUILD     := build
NAME      := vitro-servo

# This directory first, so its app.h wins over CutcutGo's src/app.h.
INC := -I. -I$(CORE) -I$(CFG) -I$(CUTCUTGO)/cutcutgo.X/src

CFLAGS := -mprocessor=$(PROC) -mdfp="$(DFP)" -x c -O1 -g \
          -ffunction-sections -fdata-sections -fno-common \
          -Wall -DBOOTLOADER_MODE -DXPRJ_vitro=1 $(INC) -MMD -MP

LDFLAGS := -mprocessor=$(PROC) -mdfp="$(DFP)" \
           -Wl,--script="$(BUILD)/vitro_app.ld",--defsym=_min_heap_size=512,--gc-sections,-Map="$(BUILD)/$(NAME).map",--memorysummary,$(BUILD)/memory.xml

OURS := hal_pic32.c app.c interrupts.c exceptions.c main.c

HARMONY := \
    $(CFG)/initialization.c \
    $(CFG)/tasks.c \
    $(CFG)/usb_device_init_data.c \
    $(CFG)/bsp/bsp.c \
    $(CFG)/peripheral/clk/plib_clk.c \
    $(CFG)/peripheral/evic/plib_evic.c \
    $(CFG)/peripheral/gpio/plib_gpio.c \
    $(CFG)/stdio/xc32_monitor.c \
    $(CFG)/system/int/src/sys_int.c \
    $(CFG)/driver/usb/usbfs/src/drv_usbfs.c \
    $(CFG)/driver/usb/usbfs/src/drv_usbfs_device.c \
    $(CFG)/usb/src/usb_device.c \
    $(CFG)/usb/src/usb_device_cdc.c \
    $(CFG)/usb/src/usb_device_cdc_acm.c

CORE_SRC := $(wildcard $(CORE)/*.c)

SRC := $(OURS) $(CORE_SRC) $(HARMONY)
OBJ := $(addprefix $(BUILD)/obj/,$(notdir $(SRC:.c=.o)))
vpath %.c . $(CORE) $(sort $(dir $(HARMONY)))

.PHONY: all clean uf2

all: $(BUILD)/$(NAME).hex $(BUILD)/$(NAME).uf2

$(BUILD)/obj:
	mkdir -p $@

$(BUILD)/obj/%.o: %.c | $(BUILD)/obj
	$(CC) $(CFLAGS) -c $< -o $@

# CutcutGo's bootloader linker script with program memory shortened by the
# two settings pages: 0x9D012000 + 0x6C000 ends at 0x9D07E000.
$(BUILD)/vitro_app.ld: $(CFG)/p32MX470F512H.bl.ld | $(BUILD)/obj
	sed -e 's/kseg0_program_mem     (rx)  : ORIGIN = 0x9D012000, LENGTH = 0x6E000/kseg0_program_mem     (rx)  : ORIGIN = 0x9D012000, LENGTH = 0x6C000/' $< > $@
	grep -q 'LENGTH = 0x6C000' $@ || (echo "linker script edit did not apply" && rm -f $@ && false)

$(BUILD)/$(NAME).elf: $(OBJ) $(BUILD)/vitro_app.ld
	$(CC) $(LDFLAGS) -o $@ $(OBJ)

$(BUILD)/$(NAME).hex: $(BUILD)/$(NAME).elf
	$(BIN2HEX) $<

# As CutcutGo's utils/cutcutgo_mkuf2.sh: hex -> binary from 0x1D010000 -> UF2,
# family 0x4d414b52, which its bootloader accepts.
$(BUILD)/$(NAME).bin: $(BUILD)/$(NAME).hex
	$(OBJCOPY) -I ihex -O binary $< $@

$(BUILD)/$(NAME).uf2: $(BUILD)/$(NAME).bin
	$(PYTHON) $(CUTCUTGO)/utils/uf2conv.py -c -f 0x4d414b52 -b 0x1d010000 -o $@ $<

uf2: $(BUILD)/$(NAME).uf2

# Every object rebuilt when a header it includes changes (a version bump in
# core/config.h once left the old version string in an image).
-include $(OBJ:.o=.d)

clean:
	rm -rf $(BUILD)
