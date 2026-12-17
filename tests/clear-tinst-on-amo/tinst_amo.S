# M-mode access faults taken by atomics. The address 0x200000000 is beyond the 4GiB memory,
# so every access to it faults. For each faulting instruction the
# handler checks MTINST:
#   - clear_tinst_on_amo unset: the transformed instruction (the encoding with the rs1
#     field cleared; the aq/rl bits are kept).
#   - clear_tinst_on_amo set (-DCLEAR): zero for AMO (amoadd, amoswap) and amocas, but still
#     the transformed instruction for LR and SC, which clear_tinst_on_lrsc controls.
# tohost = 1 if all MTINST values are as expected, 3 if not.
  .option norvc
  .text
  .globl _start
_start:
  la t0, handler
  csrw mtvec, t0
  li t0, -1
  csrw pmpaddr0, t0
  li t0, 0x1f                               # PMP entry 0: NAPOT, RWX, all of memory
  csrw pmpcfg0, t0
  li a2, 0x200000000
  li a1, 1
  li s1, 0                                  # number of faults seen
  .globl i_amoadd
i_amoadd:  amoadd.w.aqrl x13, a1, (a2)
i_amoswap: amoswap.d.aq  x13, a1, (a2)
i_amocas:  amocas.d.aqrl x13, a1, (a2)
i_lr:      lr.w.aq       x13, (a2)
i_sc:      sc.w.rl       x13, a1, (a2)
  li t0, 5
  bne s1, t0, fail
  li t3, 1
  j done

  .align 2
handler:
  csrr t0, mepc
  lw   t1, 0(t0)                            # the faulting instruction
  li   t2, 0xfff07fff
  and  t1, t1, t2                           # expected transformed instruction
#ifdef CLEAR
  la   t2, i_lr                             # LR and SC are the only ones still transformed
  bltu t0, t2, expect_zero
#endif
  j    check
expect_zero:
  li   t1, 0
check:
  csrr t2, mtinst
  bne  t1, t2, fail
  addi s1, s1, 1
  addi t0, t0, 4
  csrw mepc, t0
  mret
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
