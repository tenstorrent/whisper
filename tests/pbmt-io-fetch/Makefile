# Instruction fetch from a page with PBMT=IO. By default Whisper performs the fetch (Svpbmt
# does not remove execute permission). With the memmap tag fetch_from_io_pbmt_access_fault
# set, the fetch takes an instruction access fault, and a page-crossing fetch checks the
# PBMT of each half.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
NM        = $(TOOLCHAIN)nm
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imac_zicsr -mabi=lp64 test.S -o $@

# run CONFIG EXPECTED: run the program and compare the six recorded values (mcause, mtval and
# a0 of each of the two cases) with EXPECTED. Leading zeros are removed from the values.
define run
	@a=$$($(NM) test.elf | awk '$$3=="results"{print $$1}'); \
	got=$$({ echo run; for k in 0 8 16 32 40 48; do printf 'peek m 0x%x\n' $$((0x$$a + k)); done; echo quit; } | \
	  $(WHISPER) --configfile $(1) --tohost 0x80001000 --interactive test.elf 2>&1 | \
	  awk '/^0x/ { v = $$NF; sub(/^0x0*/, "", v); printf "%s ", (v == "" ? "0" : v) }'); \
	if [ "$$got" != "$(2) " ]; then echo "FAIL: $(1): got '$$got', expected '$(2)'"; exit 1; fi; \
	echo "ok: $(1): $$got"
endef

# Without the tag: both fetches are performed: ecall (9), a0 = 10 and 11.
# With the tag: instruction access fault (1) with mtval the VA of the part in the IO page.
check: test.elf
	$(call run,whisper_off.json,9 0 a 9 0 b)
	$(call run,whisper_on.json,1 40000000 0 1 40002000 0)

clean:
	$(RM) test.elf
