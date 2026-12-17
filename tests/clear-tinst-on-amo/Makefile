# clear_tinst_on_amo makes an AMO (amoadd, amoswap, amocas) that takes an exception write
# zero to MTINST. LR/SC and everything else are unaffected: the transformed instruction.
#
#   default: no config tag: MTINST holds the transformed instruction for all five atomics.
#   amo:     "clear_tinst_on_amo": true: zero for the three AMOs, transformed for LR/SC.

# Any RISC-V gcc/binutils with Zacas support will do, the tests don't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
AS        = $(TOOLCHAIN)gcc
WHISPER  ?= ../../build-$(shell uname -s)/whisper

default.elf: FLAGS =
amo.elf:     FLAGS = -DCLEAR

TESTS = default amo

.PHONY: all check clean

all: $(addsuffix .elf,$(TESTS))

%.elf: tinst_amo.S
	$(AS) -march=rv64imafdh_zacas_zicsr_zifencei -nostdlib $(FLAGS) $< -o $@ -Ttext=0x80000000 -Tdata=0x80020000

# Each test writes 1 to tohost when it passes; whisper reports any other value as a
# failed stop and exits non-zero.
check: $(addsuffix .elf,$(TESTS))
	for t in $(TESTS); do \
	  echo "== $$t"; \
	  cfg=$$( [ $$t = amo ] && echo whisper_amo.json || echo whisper.json ); \
	  $(WHISPER) --configfile $$cfg --maxinst 2000 $$t.elf || exit 1; \
	done

clean:
	rm -f $(addsuffix .elf,$(TESTS))
