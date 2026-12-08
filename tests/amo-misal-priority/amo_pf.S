# S-mode, Sv39. AMOADD.W, then SC.W, at VA 0x80012002, whose page is not mapped (its L0 entry is
# invalid). Neither access could complete for a reason other than its alignment, so each should
# take a store/AMO page fault (mcause 15, mtval 0x80012002).
# Ends with a0 = AMOADD.W's mcause, a1 = its mtval, a2 = SC.W's mcause; tohost = 1 if both are 15, 3 if not.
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
  li t1, 0x80030000                         # root page table
  li t0, (0x80031000 >> 12 << 10) | 1       # root[2] -> L1
  sd t0, 16(t1)
  li t1, 0x80031000
  li t0, (0x80032000 >> 12 << 10) | 1       # L1[0] -> L0
  sd t0, 0(t1)
  li t1, 0x80032000                         # L0[0..0x11]: VA 0x80000000-0x80011fff = PA, RWX, A, D
  li t2, 0
  li t3, 0x12
1:
  li t0, 0x80000
  add t0, t0, t2
  slli t0, t0, 10
  ori t0, t0, 0xcf
  slli t4, t2, 3
  add t4, t4, t1
  sd t0, 0(t4)
  addi t2, t2, 1
  blt t2, t3, 1b                            # L0[0x12] (VA 0x80012000) stays invalid
  li t0, (8 << 60) | (0x80030000 >> 12)
  csrw satp, t0
  sfence.vma
  li t0, (1 << 11)                          # MPP = S
  csrw mstatus, t0
  la t0, S
  csrw mepc, t0
  li s0, 0
  mret
S:
  li t1, 0x80012002
  li t2, 5
  amoadd.w t3, t2, (t1)
  li t1, 0x80012002
  sc.w t3, t2, (t1)
  ecall
  .align 2
handler:                                    # M-mode, bare: record the first two traps, skip the instruction
  csrr t5, mcause
  li t6, 9
  beq t5, t6, done
  bnez s0, 2f
  mv a0, t5
  csrr a1, mtval
  li s0, 1
  j 3f
2:
  mv a2, t5
3:
  csrr t6, mepc
  addi t6, t6, 4
  csrw mepc, t6
  mret
done:
  li t3, 3
  li t0, 15
  bne a0, t0, 4f
  bne a2, t0, 4f
  li t3, 1
4:
  la t0, tohost
  sd t3, 0(t0)
5: j 5b
  .data
  .align 3
  .globl tohost
tohost: .dword 0
  .globl fromhost
fromhost: .dword 0
