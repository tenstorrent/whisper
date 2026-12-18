# An execute trigger (match equal, S-mode) is armed and S-mode jumps to an instruction; the
# trap each case takes is recorded as (mcause, mtval):
#   case 0: pc 0x80011000 is not executable, tdata2 = pc + 2. The first halfword cannot be
#           read, so trigger_unreadable_inst_size decides whether pc + 2 is compared: with
#           4 (default) the trigger matches (breakpoint, mtval pc + 2), with 2 the fetch takes
#           the instruction access fault (mtval pc).
#   case 1: pc 0x80010ffe holds the low half of a 4-byte instruction whose high half is not
#           executable, tdata2 = pc + 2. The first halfword gives the size, 4, with either
#           setting: breakpoint, mtval pc + 2.
# Then the match field a tdata1 write of match 8 (not equal) and of match 2 (ge) reads back:
# 8 and 2 by default, 0 and 2 with trigger_supported_matches [0-5].
        .globl _start
        .text
_start:
        la      t0, trap
        csrw    mtvec, t0
        li      t0, -1                      # PMP entry 0: all of memory, RWX
        csrw    pmpaddr0, t0
        li      t0, 0x1f
        csrw    pmpcfg0, t0
        la      s10, results

        csrw    tselect, x0
        li      t0, 0x6000000000000414      # mcontrol6, match 8, S, execute
        csrw    tdata1, t0
        csrr    t1, tdata1
        srli    t1, t1, 7
        andi    t1, t1, 0xf
        sd      t1, 32(s10)
        li      t0, 0x6000000000000114      # mcontrol6, match 2, S, execute
        csrw    tdata1, t0
        csrr    t1, tdata1
        srli    t1, t1, 7
        andi    t1, t1, 0xf
        sd      t1, 40(s10)

        li      s11, 0                      # case number
next_case:
        li      t0, 0x6000000000000014      # mcontrol6, match 0, S, execute
        csrw    tdata1, t0
        la      t1, cases
        slli    t2, s11, 4
        add     t1, t1, t2
        ld      t3, 0(t1)                   # pc
        ld      t4, 8(t1)                   # tdata2
        csrw    tdata2, t4
        li      t0, 0x1800
        csrc    mstatus, t0
        li      t0, 0x800                   # MPP = S
        csrs    mstatus, t0
        csrw    mepc, t3
        mret

trap:
        csrr    t0, mcause
        csrr    t1, mtval
        slli    t2, s11, 4
        add     t2, s10, t2
        sd      t0, 0(t2)
        sd      t1, 8(t2)
        addi    s11, s11, 1
        li      t0, 2
        blt     s11, t0, next_case
        la      t0, tohost
        li      t1, 1
        sd      t1, 0(t0)
1:      j       1b

        .section .tohost, "aw"
        .balign 8
        .globl tohost
tohost: .dword 0

        .data
        .balign 8
cases:  .dword  0x80011000, 0x80011002
        .dword  0x80010ffe, 0x80011000
results: .space 48

        .section .edge, "ax"
        .half   0x0513                      # low half of addi a0, x0, 11
