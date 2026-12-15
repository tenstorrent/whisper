# A store that crosses a memory type boundary or a cache line can have its parts drained at
# different times, so it stays in the undrained stores. A later cbo.flush must only be
# ordered against the undrained bytes, not the whole store: if those bytes are in another
# line, PPO rule 1 must not fail. This applies to scalar and vector stores.
#
# replay-ok.cmd must give no error. replay-bad.cmd leaves a vector store with undrained
# bytes in the line of the cbo.flush, and must give the PPO rule 1 error.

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
	$(CC) $(CFLAGS) -march=rv64imafdv_zicsr_zicbom -mabi=lp64 test.S -o $@

# Whisper reports a failed check on its output and still exits 0, so the output is searched
# for errors.
check: test.elf
	$(WHISPER) --configfile whisper.json --mcm --interactive test.elf < replay-ok.cmd > replay-ok.out 2>&1
	@if grep '^Error' replay-ok.out; then echo "FAIL: PPO rule 1 error for a drained part of a split store"; exit 1; fi
	$(WHISPER) --configfile whisper.json --mcm --interactive test.elf < replay-bad.cmd > replay-bad.out 2>&1
	@if ! grep -q '^Error: PPO rule 1 failed: hart-id=0 tag1=13 tag2=15 (CMO)' replay-bad.out; then echo "FAIL: no PPO rule 1 error for a vector store with undrained bytes in the flushed line"; exit 1; fi

clean:
	$(RM) test.elf replay-ok.out replay-bad.out
