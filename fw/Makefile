# D_chip firmware build. Needs clang + lld + llvm-objcopy with RISC-V support
# (any recent LLVM), e.g.  make TOOLS=/path/to/llvm/bin/
#   make            -> dchip_fw.hex / .bin for the real chip
#   make sim        -> dchip_fw_sim.hex (short gyro calibration, for simulation)
TOOLS   ?=
CC      = $(TOOLS)clang
LD      = $(TOOLS)ld.lld
OBJCOPY = $(TOOLS)llvm-objcopy
OBJDUMP = $(TOOLS)llvm-objdump
SIZE    = $(TOOLS)llvm-size

ARCH    = --target=riscv32-unknown-elf -march=rv32ec_zcb_zicond -mabi=ilp32e
CFLAGS  = $(ARCH) -O2 -ffreestanding -fno-builtin -nostdlib -mno-relax -fno-pic \
          -ffunction-sections -fdata-sections -Wall -Wextra -Werror
LDFLAGS = -T link.ld --gc-sections -m elf32lriscv

all: dchip_fw.hex
sim: dchip_fw_sim.hex

start.o: start.S
	$(CC) $(ARCH) -c $< -o $@

main.o: main.c dchip.h
	$(CC) $(CFLAGS) -c $< -o $@

main_sim.o: main.c dchip.h
	$(CC) $(CFLAGS) -DGYRO_CAL_SHIFT=5 -c $< -o $@

dchip_fw.elf: start.o main.o link.ld
	$(LD) $(LDFLAGS) start.o main.o -o $@

dchip_fw_sim.elf: start.o main_sim.o link.ld
	$(LD) $(LDFLAGS) start.o main_sim.o -o $@

%.bin: %.elf
	$(OBJCOPY) -O binary $< $@

%.hex: %.bin
	python3 bin2hex.py $< $@
	$(SIZE) $*.elf
	$(OBJDUMP) -d -M no-aliases $*.elf > $*.lst

clean:
	rm -f *.o *.elf *.bin *.hex *.lst

.PHONY: all sim clean
.PRECIOUS: %.elf %.bin
