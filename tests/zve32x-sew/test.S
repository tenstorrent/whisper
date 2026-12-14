# Execute vsetvli with SEW=8, 16, 32 and 64 and save the vill bit of each vtype in memory.
        .globl _start
        .text
_start:
        li      t0, 0x2200          # mstatus.FS and mstatus.VS to Initial
        csrs    mstatus, t0
        la      a0, results
        li      t1, 0
        vsetvli t0, x0, e8,  m1, ta, ma
        csrr    t2, vtype
        srli    t2, t2, 63          # vill
        sd      t2, 0(a0)
        vsetvli t0, x0, e16, m1, ta, ma
        csrr    t2, vtype
        srli    t2, t2, 63          # vill
        sd      t2, 8(a0)
        vsetvli t0, x0, e32, m1, ta, ma
        csrr    t2, vtype
        srli    t2, t2, 63          # vill
        sd      t2, 16(a0)
        vsetvli t0, x0, e64, m1, ta, ma
        csrr    t2, vtype
        srli    t2, t2, 63          # vill
        sd      t2, 24(a0)
        la      t3, tohost
        li      t4, 1
        sd      t4, 0(t3)
1:      j       1b

        .section .tohost, "aw"
        .balign 64
        .globl tohost
tohost: .dword 0
fromhost: .dword 0
        .data
        .balign 8
results: .space 32
