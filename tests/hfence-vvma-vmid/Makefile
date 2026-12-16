# HFENCE.VVMA applies only to the virtual machine identified by hgatp.VMID when it
# executes. With rs1 != x0 and rs2 != x0 it must leave cached VS-stage translations of
# other VMs alone, as the other three forms do (RVTOOLS-5374).
#
#   other_vmid: hfence.vvma rs1, rs2 under VMID 9 keeps the VMID 5 translation: D1.
#   ctrl:       hfence.vvma rs1, x0   under VMID 9 keeps the VMID 5 translation: D1.
#   same_vmid:  hfence.vvma rs1, rs2 under VMID 5 drops the VMID 5 translation: D2.

# Any RISC-V gcc/binutils will do, the tests don't use a libc.
TOOLCHAIN ?= riscv64-unknown-linux-gnu-
AS        = $(TOOLCHAIN)gcc
WHISPER  ?= ../../build-$(shell uname -s)/whisper

TESTS = other_vmid ctrl same_vmid

other_vmid.elf: FLAGS = -DRS2=x11 -DFENCE_VMID=9 -DEXPECT_D=D1
ctrl.elf:       FLAGS = -DRS2=x0  -DFENCE_VMID=9 -DEXPECT_D=D1
same_vmid.elf:  FLAGS = -DRS2=x11 -DFENCE_VMID=5 -DEXPECT_D=D2

.PHONY: all check clean

all: $(addsuffix .elf,$(TESTS))

%.elf: hfence_vvma.S
	$(AS) -march=rv64imafdh_zicsr_zifencei -nostdlib $(FLAGS) $< -o $@ -Ttext=0x80000000 -Tdata=0x80020000

# Each test writes 1 to tohost when it passes; whisper reports any other value as a
# failed stop and exits non-zero.
check: $(addsuffix .elf,$(TESTS))
	for t in $(TESTS); do \
	  echo "== $$t"; \
	  $(WHISPER) --configfile whisper.json --maxinst 2000 $$t.elf || exit 1; \
	done

clean:
	rm -f $(addsuffix .elf,$(TESTS))
