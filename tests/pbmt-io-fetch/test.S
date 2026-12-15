# S-mode Sv39 with menvcfg.PBMTE. Two fetches are tried and the trap each one takes is
# recorded as (mcause, mtval, a0):
#   case 0: an instruction in a PBMT=IO page, VA 0x40000000 (addi a0, x0, 10; ecall)
#   case 1: a 4-byte instruction at VA 0x40001ffe whose first half is in a PBMT=0 page and
#           whose second half is in a PBMT=IO page (addi a0, x0, 11; then ecall)
# Without fetch_from_io_pbmt_access_fault both are performed and end in the ecall (cause 9).
# With it, each takes an instruction access fault (cause 1) with mtval the VA of the part
# in the IO page.
        .globl _start
        .text
_start:
        la      t0, trap
        csrw    mtvec, t0
        li      t0, -1                      # PMP entry 0: all of memory, RWX
        csrw    pmpaddr0, t0
        li      t0, 0x1f
        csrw    pmpcfg0, t0
        li      t0, 1 << 62                 # menvcfg.PBMTE
        csrs    menvcfg, t0

        # Sv39: root l2[1] -> l1[0] -> l0, VA 0x40000000 + 4KiB * k maps to payload k.
        la      t0, l2
        la      t1, l1
        srli    t1, t1, 2                   # PPN in PTE position
        ori     t1, t1, 1                   # V
        sd      t1, 8(t0)
        la      t0, l1
        la      t1, l0
        srli    t1, t1, 2
        ori     t1, t1, 1
        sd      t1, 0(t0)
        la      t0, l0
        li      t3, 0x4000000000000000      # PBMT = IO (2 << 61)
        li      t4, 0xcb                    # V R X A D
        la      t1, pay0
        srli    t1, t1, 2
        or      t1, t1, t4
        or      t1, t1, t3
        sd      t1, 0(t0)                   # page 0: IO
        la      t1, pay1
        srli    t1, t1, 2
        or      t1, t1, t4
        sd      t1, 8(t0)                   # page 1: PBMT 0
        la      t1, pay2
        srli    t1, t1, 2
        or      t1, t1, t4
        or      t1, t1, t3
        sd      t1, 16(t0)                  # page 2: IO

        la      t0, l2
        srli    t0, t0, 12
        li      t1, 0x8000000000000000      # MODE = Sv39
        or      t0, t0, t1
        csrw    satp, t0

        li      s11, 0                      # case number
next_case:
        li      a0, 0
        li      t0, 0x1800
        csrc    mstatus, t0
        li      t0, 0x800                   # MPP = S
        csrs    mstatus, t0
        li      t0, 0x40000000
        beqz    s11, 1f
        li      t0, 0x40001ffe
1:      csrw    mepc, t0
        mret

trap:
        csrr    t0, mcause
        csrr    t1, mtval
        la      t2, results
        slli    t3, s11, 5
        add     t2, t2, t3
        sd      t0, 0(t2)
        sd      t1, 8(t2)
        sd      a0, 16(t2)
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
        .balign 4096
l2:     .space 4096
l1:     .space 4096
l0:     .space 4096
results: .space 64

        .section .pay0, "ax"
pay0:   addi    a0, x0, 10
        ecall

        .section .pay1, "ax"
pay1:   .space  0xffe
        .half   0x0513                      # low half of addi a0, x0, 11 (0x00b00513)

        .section .pay2, "ax"
pay2:   .half   0x00b0                      # high half of addi a0, x0, 11
        .half   0x0073                      # ecall
        .half   0x0000
