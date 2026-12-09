# A misaligned AMO or SC must not take an access fault before the address is translated
# and checked: an AMO within a misaligned atomicity granule raises no alignment
# exception, and a misaligned AMO or SC to an unmapped page takes the page fault, not an
# access fault. Run under whisper with the default misaligned_has_priority.

# Any RISC-V gcc/binutils will do, the tests don't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
AS        = $(TOOLCHAIN)as
LD        = $(TOOLCHAIN)ld
WHISPER  ?= ../../build-$(shell uname -s)/whisper

TESTS = amo_granule amo_pf

.PHONY: all check clean

all: $(addsuffix .elf,$(TESTS))

%.elf: %.S
	$(AS) -march=rv64ima_zicsr $< -o $*.o
	$(LD) -Ttext=0x80000000 -Tdata=0x80020000 $*.o -o $@

# Each test writes 1 to tohost when it passes; whisper reports any other value as a
# failed stop and exits non-zero.
check: $(addsuffix .elf,$(TESTS))
	for t in $(TESTS); do \
	  echo "== $$t"; \
	  $(WHISPER) --configfile whisper.json --maxinst 1000 $$t.elf || exit 1; \
	done

clean:
	rm -f $(addsuffix .elf,$(TESTS)) $(addsuffix .o,$(TESTS))
