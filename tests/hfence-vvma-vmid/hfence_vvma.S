# Sv39x4 identity G-stage with hgatp.VMID 5 and an Sv39 VS table with vsatp.ASID 0x21.
# VA X is a non-global 4K VS leaf to guest page G1 (value D1). VS mode loads X, M mode
# repoints the leaf to G2 (value D2) without a fence, runs HFENCE.VVMA X, RS2 under
# hgatp.VMID FENCE_VMID, restores VMID 5, and VS mode loads X again: D1 if the fence did
# not apply to VMID 5, D2 if it did. Expect EXPECT_D (a build-time choice).
# tohost = 1 if both loads are as expected, 3 if not.
#define D1 0x1111d1d1aaaa0001
#define D2 0x2222d2d2bbbb0002
#define X  0x3FC0005010
#define HGATP(vmid) ((8 << 60) | ((vmid) << 44) | (0x80040000 >> 12))
  .option norvc
  .text
  .globl _start
_start:
  li t0, -1
  csrw pmpaddr0, t0
  li t0, 0x1f                               # PMP entry 0: NAPOT, RWX, all of memory
  csrw pmpcfg0, t0
  la t0, handler
  csrw mtvec, t0

  li t1, 0x80040000                         # G-stage root: 1GiB identity leaf at 0x80000000
  li t0, (0x80000000 >> 12 << 10) | 0xdf    # V R W X U A D
  sd t0, 16(t1)

  li t1, 0x80050000                         # VS root
  li t0, (0x80000000 >> 12 << 10) | 0xcf    # VA 0x80000000 gigapage = guest PA, RWX A D
  sd t0, 16(t1)
  li t0, (0x80051000 >> 12 << 10) | 1       # root[0xff] -> L1
  sd t0, 0x7f8(t1)
  li t1, 0x80051000
  li t0, (0x80052000 >> 12 << 10) | 1       # L1[0] -> L0
  sd t0, 0(t1)
  li t1, 0x80052000
  li t0, (0x80060000 >> 12 << 10) | 0xcf    # L0[5] -> G1, non-global
  sd t0, 40(t1)

  li t1, 0x80060010
  li t0, D1
  sd t0, 0(t1)
  li t1, 0x80061010
  li t0, D2
  sd t0, 0(t1)

  li t0, HGATP(5)
  csrw hgatp, t0
  li t0, (8 << 60) | (0x21 << 44) | (0x80050000 >> 12)
  csrw vsatp, t0
  hfence.gvma x0, x0
  hfence.vvma x0, x0
  li t0, (1 << 11) | (1 << 39)              # MPP = S, MPV = 1: mret enters VS mode
  csrw mstatus, t0
  la t0, VS
  csrw mepc, t0
  li s1, 0
  li s0, X
  mret

VS:
  ld x13, 0(s0)
  ecall                                     # VS-mode ecall: M-mode handler
  ld x13, 0(s0)
  ecall

  .align 2
handler:                                    # M-mode, bare
  csrr t5, mcause
  li t6, 10                                 # ecall from VS-mode
  bne t5, t6, fail
  bnez s1, second
  li s1, 1
  li t0, D1                                 # the first load must see G1
  bne x13, t0, fail
  li t1, 0x80052000
  li t0, (0x80061000 >> 12 << 10) | 0xcf    # repoint the leaf to G2, no fence
  sd t0, 40(t1)
  li t0, HGATP(FENCE_VMID)
  csrw hgatp, t0
  li x10, X
  li x11, 0x21
  hfence.vvma x10, RS2
  li t0, HGATP(5)
  csrw hgatp, t0
  csrr t0, mepc
  addi t0, t0, 4
  csrw mepc, t0
  mret
second:
  li t0, EXPECT_D
  bne x13, t0, fail
  li t3, 1
  j done
fail:
  li t3, 3
done:
  la t0, tohost
  sd t3, 0(t0)
1: j 1b
  .data
  .align 3
  .globl tohost
tohost: .dword 0
  .globl fromhost
fromhost: .dword 0
