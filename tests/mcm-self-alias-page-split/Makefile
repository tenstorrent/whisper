# Memory consistency checks on a page-crossing load whose two virtual pages map
# to one physical page, run under whisper.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

ISA = rv64imafdsu_zicsr

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imafd_zicsr -mabi=lp64 test.S -o $@

# The program runs to its tohost write, then replay.cmd steps it with the
# memory consistency checks on. Whisper reports a failed check on its output
# and still exits 0, so the output is searched for errors.
check: test.elf
	$(WHISPER) --isa $(ISA) test.elf
	$(WHISPER) --isa $(ISA) --mcm --interactive test.elf < replay.cmd > replay.out 2>&1
	@if grep '^Error' replay.out; then exit 1; fi

clean:
	rm -f test.elf replay.out
