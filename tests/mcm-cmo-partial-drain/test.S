# Hart 0 executes a misaligned sw that crosses a memory type boundary (low 2 bytes
# non-cacheable, high 2 bytes cacheable) and then a cbo.flush of the line holding the
# cacheable half. It then executes a vse8.v of 4 bytes that crosses a line boundary, and a
# cbo.flush of the second line. The command files replay the memory consistency events of a
# cosim.
        .globl _start
        .text
_start:
        li      t0, 0x600          # tag 1: mstatus.VS = dirty
        csrs    mstatus, t0        # tag 2
        la      a0, data           # tags 3 and 4
        li      a1, 0x7ff          # tag 5
        li      a2, 4              # tag 6
        vsetvli x0, a2, e8, m1, ta, ma   # tag 7
        vmv.v.i v1, 7              # tag 8
        sw      a1, 62(a0)         # tag 9:  0x8000403e..0x80004041
        addi    a3, a0, 64         # tag 10
        cbo.flush (a3)             # tag 11: line 0x80004040
        addi    a0, a0, 126        # tag 12
        vse8.v  v1, (a0)           # tag 13: 0x8000407e..0x80004081
        addi    a3, a3, 64         # tag 14
        cbo.flush (a3)             # tag 15: line 0x80004080
1:      j       1b

        .data
        .balign 64
data:   .space 256
