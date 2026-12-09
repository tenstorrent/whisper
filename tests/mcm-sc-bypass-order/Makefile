# A store-conditional to cacheable memory is ordered in memory at the time of its
# merge-buffer bypass. A write by another hart that is ordered after the bypass must not
# cancel the reservation (after.cmd); a write ordered before it must (before.cmd).

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

WFLAGS = --harts 2 --configfile whisper.json --mcm --interactive test.elf

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imafd_zicsr -mabi=lp64 test.S -o $@

# Whisper reports a failed check on its output and still exits 0, so the output is searched
# for errors.
check: test.elf
	$(WHISPER) $(WFLAGS) < after.cmd > after.out 2>&1
	@if grep '^Error' after.out; then echo "FAIL: SC failed in Whisper although the write follows the bypass"; exit 1; fi
	$(WHISPER) $(WFLAGS) < before.cmd > before.out 2>&1
	@grep -q 'sc instr succeeds in RTL and fails in whisper' before.out || { echo "FAIL: write before the bypass did not fail the SC"; exit 1; }

clean:
	rm -f test.elf after.out before.out
