# AFT haptic driver firmware (SDCC)
#
#   make                       build for STC8G1K08A  -> build/STC8G1K08A/aftdrv.hex
#   make MCU=STC8G2K32S4       test build for STC8G2K32S4 -> build/STC8G2K32S4/aftdrv.hex
#   make flash [MCU=...]       program with stcgal (sets IRC to $(FOSC))
#   make size                  show memory usage
#   make clean

TARGET   := aftdrv
SRC      := src/main.c
MCU      ?= STC8G1K08A        # STC8G1K08A | STC8G2K32S4 | STC8G2K64S4

FOSC     ?= 33177600          # IRC frequency [Hz]; must match the flash setting
I2C_ADDR ?= 0x5D              # default 7-bit I2C address (overridden by EEPROM)
PWM_BITS ?= 10                # 10 (32.4kHz carrier) or 8 (129.6kHz, STC8G1K08A only)
PORT     ?= /dev/ttyUSB0
STCGAL_PROTO ?= auto          # stcgal protocol (auto, stc8g, stc8d ...)

CC       := sdcc
PACKIHX  := packihx
STCGAL   ?= stcgal

MCU_N    := $(strip $(MCU))
FOSC_N   := $(strip $(FOSC))
FOSC_KHZ := $(shell echo $$(( $(FOSC_N) / 1000 )))
BUILD    := build/$(MCU_N)

ifeq ($(MCU_N),STC8G1K08A)
  MCU_DEF  :=
  CODE_SZ  := 8192
  XRAM_SZ  := 1024
else ifeq ($(MCU_N),STC8G2K32S4)
  MCU_DEF  := -DMCU_STC8G2K
  CODE_SZ  := 32768
  XRAM_SZ  := 2048
else ifeq ($(MCU_N),STC8G2K64S4)
  MCU_DEF  := -DMCU_STC8G2K
  CODE_SZ  := 65536
  XRAM_SZ  := 2048
else
  $(error unknown MCU '$(MCU_N)')
endif

CFLAGS   := -mmcs51 --model-small --std-sdcc11 --opt-code-speed $(MCU_DEF) \
            -DFOSC=$(FOSC_N)UL -DI2C_ADDR_DEFAULT=$(strip $(I2C_ADDR)) \
            -DPWM_BITS=$(strip $(PWM_BITS))
LDFLAGS  := --iram-size 256 --xram-size $(XRAM_SZ) --code-size $(CODE_SZ)

.PHONY: all flash size clean

all: $(BUILD)/$(TARGET).hex

$(BUILD)/$(TARGET).ihx: $(SRC) src/stc8g.h Makefile | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(SRC)

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).ihx
	$(PACKIHX) $< > $@

$(BUILD):
	mkdir -p $@

flash: $(BUILD)/$(TARGET).hex
	$(STCGAL) -P $(strip $(STCGAL_PROTO)) -p $(PORT) -t $(FOSC_KHZ) $<

size: $(BUILD)/$(TARGET).ihx
	@grep -E "^(Name|Stack|Internal RAM|ROM/EPROM)" $(BUILD)/$(TARGET).mem || cat $(BUILD)/$(TARGET).mem

clean:
	rm -rf build
