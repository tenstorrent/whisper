# A cbo.flush is reported as a size-0 cacheable bypass. It carries no data, so it must not
# allocate the line in the MCM data cache model (the RTL holds no copy). Otherwise a later
# non-cacheable store, which goes to memory only, leaves a stale model line that a data-less
# mdwriteback writes back over the store, and a non-cacheable read mismatches.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imafd_zicsr_zicbom -mabi=lp64 test.S -o $@

# Whisper reports a failed check on its output and still exits 0, so the output is searched
# for errors.
check: test.elf
	$(WHISPER) --configfile whisper.json --mcm --interactive test.elf < replay.cmd > replay.out 2>&1
	@if grep '^Error' replay.out; then echo "FAIL: read mismatch after a size-0 bypass and a non-cacheable store"; exit 1; fi

clean:
	$(RM) test.elf replay.out
