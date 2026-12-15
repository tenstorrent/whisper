// The exception that a VS-mode or VU-mode access to the AIA's indirect and topei CSRs
// raises, with and without an IMSIC, and with and without Smstateen (AIA CSRs.adoc,
// "Hypervisor and VS CSRs" and "Access control by the state-enable CSRs"):
//
// - sireg (really vsireg) from VS-mode while vsiselect is in 0x30-0x3F or 0x70-0xFF:
//   virtual instruction, as those numbers designate an inaccessible register at VS level
//   while hstatus.VGEIN is not an implemented guest external interrupt, which includes
//   having no IMSIC.
// - sireg2-sireg6 from VS-mode at the same vsiselect values (Sscsrind): virtual
//   instruction.
// - stopei (really vstopei) from VS-mode or VU-mode while hstatus.VGEIN is not an
//   implemented guest external interrupt: virtual instruction.
// - Without an IMSIC, mstateen0.IMSIC is read-only zero but has no effect on these
//   accesses: they still raise a virtual instruction.
// - From HS-mode the same accesses to vsireg* and vstopei raise an illegal instruction.
// - mstateen0.CSRIND = 0 takes precedence: an illegal instruction.
// - Other vsiselect values (here 0x100) keep the illegal instruction Smcsrind recommends.
// - The supervisor-level iprio array (MSLevel.adoc, siselect 0x30-0x3F) is accessible from
//   HS-mode with or without an IMSIC; with XLEN = 64 an odd siselect there is illegal.
//
// hstatus.VGEIN stays 0 throughout. Each case enters its mode with mret, runs one CSR
// instruction then an ecall, and the M-mode handler records the cause of the first trap
// (0 for the ecall: no exception). Ends by writing tohost: 1 for pass, (case << 1) | 1 for
// the first case whose cause differs.

#define MSTATEEN0    0x30c
#define MSTATEEN0H   0x31c
#define HSTATEEN0    0x60c
#define HSTATEEN0H   0x61c
#define VSISELECT    0x250
#define SISELECT     0x150
#define SIREG        0x151
#define SIREG2       0x152
#define SIREG3       0x153
#define SIREG4       0x155
#define SIREG5       0x156
#define SIREG6       0x157
#define STOPEI       0x15c
#define VSIREG       0x251
#define VSIREG2      0x252
#define VSTOPEI      0x25c

#define ILLEGAL      2
#define VIRTUAL      22

#define MPP_M        (3 << 11)
#define MPP_S        (1 << 11)
#define MPP_U        0

// The upper-half bits of mstateen0 and hstateen0: SE0 (63), CSRIND (60), AIA (59), IMSIC (58).
#define SE0_HI       (1 << 31)
#define CSRIND_HI    (1 << 28)
#define AIA_HI       (1 << 27)
#define IMSIC_HI     (1 << 26)

#if __riscv_xlen == 64
#define STORE        sd
#define SET_MPV      li t0, 1; slli t0, t0, 39; csrs mstatus, t0
#define CLR_MPV      li t0, 1; slli t0, t0, 39; csrc mstatus, t0
#define W_STATEEN_HI(csr, csrh, v)  li t0, v; slli t0, t0, 32; csrw csr, t0
#else
#define STORE        sw
#define SET_MPV      li t0, 1 << 7; csrs 0x310, t0      // mstatush.MPV
#define CLR_MPV      li t0, 1 << 7; csrc 0x310, t0
#define W_STATEEN_HI(csr, csrh, v)  li t0, v; csrw csrh, t0
#endif

// Run insn from mode (MPP value, virt 0 or 1) with vsiselect = sel and the upper half of
// mstateen0 = mse (Smstateen runs only); fail with case id unless its cause is cause.
.macro CASE id, mpp, virt, sel, mse, cause, insn:vararg
        li      s6, \id
        li      t0, \sel
        csrw    VSISELECT, t0
#ifdef SMSTATEEN
        W_STATEEN_HI(MSTATEEN0, MSTATEEN0H, \mse)
#endif
        li      t0, MPP_M
        csrc    mstatus, t0
        li      t0, \mpp
        csrs    mstatus, t0
        .if \virt
        SET_MPV
        .else
        CLR_MPV
        .endif
        la      t0, 1f
        csrw    mepc, t0
        la      s8, 2f
        li      s5, -1
        mret
1:      \insn
        ecall
2:      li      t0, \cause
        bne     s5, t0, fail
.endm

// CASE with siselect = isel.
.macro SCASE id, mpp, virt, isel, mse, cause, insn:vararg
        li      t0, \isel
        csrw    SISELECT, t0
        CASE    \id, \mpp, \virt, 0, \mse, \cause, \insn
.endm

#define ALL     (SE0_HI | CSRIND_HI | AIA_HI | IMSIC_HI)
#define NOIND   (SE0_HI | AIA_HI | IMSIC_HI)

        .text
        .globl _start
_start:
        li      t0, 0x1f                 // PMP: NAPOT RWX over all memory
        csrw    pmpcfg0, t0
        li      t0, -1
#if __riscv_xlen == 64
        srli    t0, t0, 10
#endif
        csrw    pmpaddr0, t0

        la      t0, handler
        csrw    mtvec, t0

#ifdef SMSTATEEN
        // mstateen0 first: a bit it holds zero is read-only zero in hstateen0.
        W_STATEEN_HI(MSTATEEN0, MSTATEEN0H, ALL)
        W_STATEEN_HI(HSTATEEN0, HSTATEEN0H, (SE0_HI | CSRIND_HI))
#endif

        // VS-mode sireg* and stopei: virtual instruction.
        CASE  1, MPP_S, 1, 0x30,  ALL, VIRTUAL, csrr t1, SIREG
        CASE  2, MPP_S, 1, 0x3f,  ALL, VIRTUAL, csrr t1, SIREG
        CASE  3, MPP_S, 1, 0x70,  ALL, VIRTUAL, csrr t1, SIREG
        CASE  4, MPP_S, 1, 0xff,  ALL, VIRTUAL, csrr t1, SIREG
        CASE  5, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrw SIREG, zero
        CASE  6, MPP_S, 1, 0x30,  ALL, VIRTUAL, csrr t1, SIREG2
        CASE  7, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrr t1, SIREG2
        CASE  8, MPP_S, 1, 0xc0,  ALL, VIRTUAL, csrw SIREG3, zero
        CASE  9, MPP_S, 1, 0x70,  ALL, VIRTUAL, csrr t1, SIREG4
        CASE 10, MPP_S, 1, 0x3f,  ALL, VIRTUAL, csrr t1, SIREG5
        CASE 11, MPP_S, 1, 0xff,  ALL, VIRTUAL, csrr t1, SIREG6
        CASE 12, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrr t1, STOPEI
        CASE 13, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrw STOPEI, zero
        // VS-mode direct vsireg and vstopei: virtual instruction.
        CASE 14, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrr t1, VSIREG
        CASE 15, MPP_S, 1, 0x80,  ALL, VIRTUAL, csrr t1, VSTOPEI
        // VU-mode sireg and stopei: virtual instruction.
        CASE 16, MPP_U, 1, 0x80,  ALL, VIRTUAL, csrr t1, SIREG
        CASE 17, MPP_U, 1, 0x80,  ALL, VIRTUAL, csrr t1, STOPEI
        // HS-mode vsireg* and vstopei: illegal instruction.
        CASE 18, MPP_S, 0, 0x80,  ALL, ILLEGAL, csrr t1, VSIREG
        CASE 19, MPP_S, 0, 0x30,  ALL, ILLEGAL, csrr t1, VSIREG
        CASE 20, MPP_S, 0, 0x80,  ALL, ILLEGAL, csrr t1, VSIREG2
        CASE 21, MPP_S, 0, 0x80,  ALL, ILLEGAL, csrr t1, VSTOPEI
        // HS-mode sireg at the supervisor-level iprio array: no exception, odd selects
        // illegal with XLEN = 64.
        SCASE 22, MPP_S, 0, 0x30, ALL, 0, csrr t1, SIREG
        SCASE 23, MPP_S, 0, 0x3e, ALL, 0, csrw SIREG, zero
#if __riscv_xlen == 64
        SCASE 24, MPP_S, 0, 0x31, ALL, ILLEGAL, csrr t1, SIREG
#else
        SCASE 24, MPP_S, 0, 0x31, ALL, 0, csrr t1, SIREG
#endif
        // VS-mode sireg at a vsiselect no extension implements: illegal instruction.
        CASE 25, MPP_S, 1, 0x100, ALL, ILLEGAL, csrr t1, SIREG
#ifdef SMSTATEEN
        // mstateen0.CSRIND = 0: illegal instruction.
        CASE 26, MPP_S, 1, 0x80, NOIND, ILLEGAL, csrr t1, SIREG
        CASE 27, MPP_S, 1, 0x80, NOIND, ILLEGAL, csrr t1, SIREG2
#endif

        li      t1, 1
        j       finish
fail:   slli    t1, s6, 1
        ori     t1, t1, 1
finish: la      t0, tohost
        STORE   t1, 0(t0)
1:      j       1b

// Records the cause of the trap in s5 (0 for an ecall from U, HS, VU or VS: no exception)
// and returns to the case's check in M-mode.
handler:
        csrr    s5, mcause
        addi    t3, s5, -8
        li      t4, 2
        bgtu    t3, t4, 1f               // Not cause 8, 9 or 10.
        li      s5, 0
1:      csrw    mepc, s8
        li      t0, MPP_M
        csrs    mstatus, t0
        CLR_MPV
        mret

        .section .tohost, "aw"
        .align 6
        .globl tohost
tohost: .dword 0
        .globl fromhost
fromhost: .dword 0
