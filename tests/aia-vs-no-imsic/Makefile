# VS-mode and VU-mode accesses to sireg*, stopei, vsireg* and vstopei, with and
# without an IMSIC and Smstateen, run under whisper.

# Any RISC-V gcc will do, the test doesn't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
CC        = $(TOOLCHAIN)gcc
CFLAGS    = -nostdlib -T test.ld
# Silence the RWX segment warning, if the linker is new enough to give it.
CFLAGS   += $(shell $(CC) -Wl,--no-warn-rwx-segments -Wl,--version >/dev/null 2>&1 && echo -Wl,--no-warn-rwx-segments)
WHISPER  ?= ../../build-$(shell uname -s)/whisper

EXTS  = zicsr_smaia_ssaia_sscsrind
TESTS = test-rv64.elf test-rv32.elf test-rv64-stateen.elf test-rv32-stateen.elf

.PHONY: all check clean

all: $(TESTS)

test-rv64.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv64ima_zicsr -mabi=lp64 test.S -o $@

test-rv32.elf: test.S test.ld
	$(CC) $(CFLAGS) -march=rv32ima_zicsr -mabi=ilp32 test.S -o $@

test-rv64-stateen.elf: test.S test.ld
	$(CC) $(CFLAGS) -DSMSTATEEN -march=rv64ima_zicsr -mabi=lp64 test.S -o $@

test-rv32-stateen.elf: test.S test.ld
	$(CC) $(CFLAGS) -DSMSTATEEN -march=rv32ima_zicsr -mabi=ilp32 test.S -o $@

# Each runs without an IMSIC and with one (whose hart has no guest interrupt file),
# with and without Smstateen.
check: $(TESTS)
	for xlen in 64 32; do \
	  for st in "" _smstateen; do \
	    elf=test-rv$$xlen$${st:+-stateen}.elf; \
	    for cfg in "" "--configfile imsic.json"; do \
	      echo "== rv$$xlen$$st $$cfg"; \
	      $(WHISPER) --isa rv$${xlen}imacsuh_$(EXTS)$$st $$cfg $$elf || exit 1; \
	    done; \
	  done; \
	done

clean:
	rm -f $(TESTS)
