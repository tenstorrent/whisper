# Execute triggers and the trigger config tags trigger_unreadable_inst_size and
# trigger_supported_matches: the size compared for an instruction whose first halfword
# cannot be read, and the match values a tdata1 write may select.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
NM        = nm
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

.PHONY: all check clean

all: test.elf

test.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64imac_zicsr -mabi=lp64 test.S -o $@

# run CONFIG EXPECTED: run the program and compare the six recorded values (mcause and mtval
# of each case, then the two match read-backs) with EXPECTED. Leading zeros are removed.
define run
	@a=$$($(NM) test.elf | awk '$$3=="results"{print $$1}'); \
	got=$$({ echo run; for k in 0 8 16 24 32 40; do printf 'peek m 0x%x\n' $$((0x$$a + k)); done; echo quit; } | \
	  $(WHISPER) --configfile $(1) --tohost 0x80001000 --interactive test.elf 2>&1 | \
	  awk '/^0x/ { v = $$NF; sub(/^0x0*/, "", v); printf "%s ", (v == "" ? "0" : v) }'); \
	if [ "$$got" != "$(2) " ]; then echo "FAIL: $(1): got '$$got', expected '$(2)'"; exit 1; fi; \
	echo "ok: $(1): $$got"
endef

# Default: case 0 takes the breakpoint at pc + 2, case 1 the breakpoint at pc + 2, and
# match 8 and 2 read back. Restricted: case 0 takes the instruction access fault at pc,
# case 1 is unchanged, and match 8 reads back as 0.
check: test.elf
	$(call run,whisper_default.json,3 80011002 3 80011000 8 2)
	$(call run,whisper_restrict.json,1 80011000 3 80011000 0 2)

clean:
	$(RM) test.elf
