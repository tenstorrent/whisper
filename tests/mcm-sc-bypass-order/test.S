# Hart 0 executes an LR.W and an SC.W to a cacheable line. The command files replay the
# memory consistency events: another hart writes the line either after or before the
# SC's merge-buffer bypass.
        .globl _start
        .text
_start:
        csrr    t0, mhartid        # tag 1
        bnez    t0, park           # tag 2
        la      a0, data           # tags 3 and 4
        li      a3, 0x55           # tag 5
        lr.w    a1, (a0)           # tag 6
        sc.w    a2, a3, (a0)       # tag 7
park:   j       park

        .data
        .balign 64
data:   .word   0x11
        .space  60
