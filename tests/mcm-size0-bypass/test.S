# Hart 0 executes a cbo.flush, an sd and an ld to the same line. The command file replays
# the memory consistency events of a cosim: the cbo.flush as a size-0 cacheable bypass, the
# store as a non-cacheable bypass and the load as a non-cacheable read.
        .globl _start
        .text
_start:
        la      a0, data           # tags 1 and 2
        li      a1, 0x55           # tag 3
        cbo.flush (a0)             # tag 4
        sd      a1, 0(a0)          # tag 5
        ld      a2, 0(a0)          # tag 6
1:      j       1b

        .data
        .balign 64
data:   .space 64
