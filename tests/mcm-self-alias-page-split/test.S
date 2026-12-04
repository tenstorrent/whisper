// A page-crossing load whose two virtual pages map to one physical page, under
// the memory consistency checks. replay.cmd steps this program and feeds the
// reads and the store write a core would report.
//
// The virtual pages VA_LO and VA_HI both map to the physical page DATA_P:
//
//   A: fld f9, 0(x20)   at VA_LO + 0xfff: byte 0 from DATA_P + 0xfff, bytes 1..7
//                       from DATA_P + 0x000
//   L: ld  x27, 0(x22)  an older load that reads memory after B
//   M: fsd f9, 4(x21)   data dependency on A
//   B: fld f7, 0(x21)   bytes 4..7 come from M
//
// This is the shape of PPO rule 12: B reads a value written by M, and M has a
// data dependency on A, so A must read memory before B does. In replay.cmd it
// does: A reads its two parts at time 100, B reads at time 200 with M's bytes
// forwarded, M writes at time 201 and L reads at time 300. Then the four
// instructions retire. The rule is met, so whisper must report no error.
//
// Loads and stores translate through Sv39 (M-mode, MPRV = 1, MPP = S). Ends by
// writing 1 to tohost.

#define PTE_LEAF     0xcf          // V R W X A D
#define PTE_NONLEAF  0x01          // V

#define PT_ROOT      0x80001000
#define PT_L1        0x80002000
#define PT_L0        0x80003000
#define DATA_P       0x80004000
#define SCRATCH      0x80005000
#define COLD         0x80005040

#define VA_LO        0x40000000

#define SATP_SV39    (8 << 60)
#define MSTATUS_MPP_S  (1 << 11)
#define MSTATUS_FS_INIT (1 << 13)
#define MSTATUS_MPRV (1 << 17)

#define PTE(pa, bits) (((pa) >> 12) << 10) | (bits)

        .text
        .globl _start
_start:
        li      t0, 0x1f                 // PMP: NAPOT RWX over all memory
        csrw    pmpcfg0, t0
        li      t0, -1
        srli    t0, t0, 10
        csrw    pmpaddr0, t0

        li      t0, SATP_SV39 | (PT_ROOT >> 12)
        csrw    satp, t0
        li      t0, MSTATUS_MPP_S | MSTATUS_FS_INIT | MSTATUS_MPRV
        csrw    mstatus, t0

        li      x20, VA_LO + 0xfff
        li      x21, SCRATCH
        li      x22, COLD

        fld     f9, 0(x20)               // A
        ld      x27, 0(x22)              // L
        fsd     f9, 4(x21)               // M
        fld     f7, 0(x21)               // B

        li      t0, MSTATUS_MPRV
        csrc    mstatus, t0
        li      t0, 1
        la      t1, tohost
        sd      t0, 0(t1)
1:      j       1b

        .data
pt_root:                                 // 0x80001000
        .dword  0                        // [0]
        .dword  PTE(PT_L1, PTE_NONLEAF)  // [1] VA 0x40000000
        .dword  PTE(0x80000000, PTE_LEAF) // [2] VA 0x80000000, 1 GiB, VA = PA
        .balign 4096
pt_l1:                                   // 0x80002000
        .dword  PTE(PT_L0, PTE_NONLEAF)
        .balign 4096
pt_l0:                                   // 0x80003000
        .dword  PTE(DATA_P, PTE_LEAF)    // [0] VA_LO -> DATA_P
        .dword  PTE(DATA_P, PTE_LEAF)    // [1] VA_HI -> DATA_P
        .balign 4096
data_p:                                  // 0x80004000
        .dword  0x1122334455667788       // A's bytes 1..7 are the low 7 bytes
        .zero   4096 - 16
        .dword  0x9900000000000000       // A's byte 0 is the byte at 0xfff
scratch:                                 // 0x80005000
        .zero   64
cold:                                    // 0x80005040
        .zero   64

        .section .tohost, "aw"
        .globl tohost
tohost:
        .dword  0
