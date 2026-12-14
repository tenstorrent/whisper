# Zve32x and Zve32f have ELEN=32: vsetvli with SEW=64 must set vill unless a wider Zve extension (Zve64x,
# Zve64f or Zve64d) is also in the ISA string. SEW=8/16/32 must stay legal.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
NM        = nm
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

BASE = rv64imafdv_zicsr
# No V and no S: mstatus.VS must still be writable for the Zve extensions.
ZVE  = rv64imafd_zicsr

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imafdv_zicsr -mabi=lp64d test.S -o $@

# run ISA EXPECTED: run the program with the ISA string and compare the vill bit of the four
# vsetvli results (SEW 8, 16, 32, 64) with EXPECTED.
define run
	@a=$$($(NM) test.elf | awk '$$3=="results"{print $$1}'); \
	if [ -z "$$a" ]; then echo "FAIL: symbol results not found in test.elf"; exit 1; fi; \
	got=$$(printf 'run\npeek m 0x%s\npeek m 0x%x\npeek m 0x%x\npeek m 0x%x\nquit\n' $$a $$((0x$$a+8)) $$((0x$$a+16)) $$((0x$$a+24)) | \
	  $(WHISPER) --isa $(1) --tohost 0x80002000 --interactive test.elf 2>&1 | \
	  awk '/^0x/ { v = $$NF; sub(/^0x0*/, "", v); printf "%d", (v == "" ? 0 : v + 0) }'); \
	if [ "$$got" != "$(2)" ]; then echo "FAIL: $(1): vill bits $$got, expected $(2)"; exit 1; fi; \
	echo "ok: $(1): vill bits $$got"
endef

check: test.elf
	$(call run,$(BASE),0000)
	$(call run,$(BASE)_zve32x,0001)
	$(call run,$(BASE)_zve32f,0001)
	$(call run,$(BASE)_zve32x_zve64x,0000)
	$(call run,$(BASE)_zve32f_zve64f,0000)
	$(call run,$(BASE)_zve32x_zve64f,0000)
	$(call run,$(BASE)_zve32x_zve64d,0000)
	$(call run,$(ZVE)_zve32x,0001)
	$(call run,$(ZVE)_zve32f,0001)
	$(call run,$(ZVE)_zve64x,0000)
	$(call run,$(ZVE)_zve64d,0000)

clean:
	$(RM) test.elf
