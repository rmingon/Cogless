# AM32 for the Cogless ESC (CH32M007G8R6).
# Needs the RISC-V GCC 12 that ships with MounRiver Studio 2.

TARGET  ?= COGLESS_M007
BUILD   ?= build

TOOLCHAIN ?= /Applications/MounRiver Studio 2.app/Contents/Resources/app/resources/darwin/components/WCH/Toolchain/RISC-V Embedded GCC12/bin
CC      := "$(TOOLCHAIN)/riscv-wch-elf-gcc"
OBJCOPY := "$(TOOLCHAIN)/riscv-wch-elf-objcopy"
SIZE    := "$(TOOLCHAIN)/riscv-wch-elf-size"

MCU_DIR := Mcu/m007
DRV_DIR := $(MCU_DIR)/Drivers

SRC := $(wildcard Src/*.c) \
       $(wildcard $(MCU_DIR)/Src/*.c) \
       $(wildcard $(DRV_DIR)/Core/*.c) \
       $(wildcard $(DRV_DIR)/Peripheral/src/*.c)
ASM := $(MCU_DIR)/Startup/startup_ch32v00X.S

INC := -IInc -I$(MCU_DIR)/Inc -I$(DRV_DIR)/Core -I$(DRV_DIR)/Peripheral/inc

ARCH   := -march=rv32ec_zmmul -mabi=ilp32e -msmall-data-limit=8 -mno-save-restore
CFLAGS := $(ARCH) -O2 -g -fsigned-char -ffunction-sections -fdata-sections -fno-common \
          -fsingle-precision-constant -Wall -Wundef \
          -D$(TARGET) -DUSE_MAKE $(INC) $(EXTRA)
LDFLAGS := $(ARCH) -T $(MCU_DIR)/Link.ld -nostartfiles -Wl,--gc-sections \
           -Wl,-Map,$(BUILD)/$(TARGET).map --specs=nano.specs --specs=nosys.specs

OBJ := $(patsubst %.c,$(BUILD)/%.o,$(SRC)) $(BUILD)/startup.o

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin
	@$(SIZE) $<

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/startup.o: $(ASM)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJ)
	$(CC) $(LDFLAGS) $(OBJ) -o $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILD)

-include $(OBJ:.o=.d)

.PHONY: all clean
