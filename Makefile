CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
OBJDUMP := arm-none-eabi-objdump
NM      := arm-none-eabi-nm
READELF := arm-none-eabi-readelf

CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -Wall -Wextra \
          -ffreestanding -nostdlib -nostartfiles -ffunction-sections -fdata-sections \
          -fno-common -I. -Iinclude
LDFLAGS := -Tdual_engine.ld -Wl,--gc-sections -nostdlib

SRCS := dual_engine_entry.c warps_port.c lxr_port.c
OBJS := build/dual_engine_entry.o build/warps_port.o build/lxr_port.o

.PHONY: all clean check

all: build/dual_engine.bin check

build/%.o: %.c
	@mkdir -p build
	$(CC) $(CFLAGS) -c $< -o $@

build/dual_engine.elf: $(OBJS) dual_engine.ld
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) -o $@

build/dual_engine.bin: build/dual_engine.elf
	$(OBJCOPY) -O binary $< $@

check: build/dual_engine.elf
	@if $(NM) -u $< | grep -q .; then \
		echo "ERROR: undefined symbols found:"; $(NM) -u $<; exit 1; \
	fi
	@if $(OBJDUMP) -d $< | grep -qE "vmov|vmul|vadd|vsub|vmla|__aeabi"; then \
		echo "ERROR: forbidden VFP or __aeabi_* instruction/symbol found!"; \
		$(OBJDUMP) -d $< | grep -E "vmov|vmul|vadd|vsub|vmla|__aeabi" | head -n 20; \
		exit 1; \
	fi
	@echo "[ok] dual_engine.elf verified: 0 undef, 0 VFP, 0 __aeabi_*, size=$$(wc -c < build/dual_engine.bin) B"

clean:
	rm -f $(OBJS) build/dual_engine.elf build/dual_engine.bin
