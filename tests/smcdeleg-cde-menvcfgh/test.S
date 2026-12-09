// Setting menvcfg.CDE enables scountinhibit. In RV32 CDE is bit 28 of menvcfgh, and a
// write to menvcfgh alone must activate the register (github.com/tenstorrent/whisper
// issue 242). With CDE = 1:
//
// 1. A read of scountinhibit from S-mode does not trap.
// 2. A read of scountinhibit from VS-mode raises a virtual-instruction exception (cause
//    22), as Smcdeleg/Ssccfg is enabled.
//
// Ends by writing tohost: 1 for pass, (check << 1) | 1 for a failure.

#define MENVCFG      0x30a
#define MENVCFGH     0x31a
#define MCOUNTEREN   0x306
#define SCOUNTINHIBIT 0x120

#define MSTATUS_MPP_S (1 << 11)
#define MSTATUS_MPP_M (3 << 11)
#define SET_MPP_S  li t0, MSTATUS_MPP_M; csrc mstatus, t0; li t0, MSTATUS_MPP_S; csrs mstatus, t0

#if __riscv_xlen == 64
#define STORE      sd
#define CDE_REG    MENVCFG
#define CDE        (1 << 60)
#define SET_MPV    li t0, 1 << 39; csrs mstatus, t0
#define CLR_MPV    li t0, 1 << 39; csrc mstatus, t0
#else
#define STORE      sw
#define CDE_REG    MENVCFGH
#define CDE        (1 << 28)
#define SET_MPV    li t0, 1 << 7; csrs 0x310, t0      // mstatush.MPV
#define CLR_MPV    li t0, 1 << 7; csrc 0x310, t0
#endif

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
        li      t0, -1
        csrw    MCOUNTEREN, t0

        li      t0, CDE
        csrs    CDE_REG, t0              // Set CDE through menvcfg (RV64) or menvcfgh (RV32).
        csrr    t1, CDE_REG
        and     t1, t1, t0
        li      s6, 1
        beqz    t1, fail                 // Check 1: CDE reads back 1.

        li      s4, 0                    // Count of unexpected traps.
        li      s5, 0                    // Cause of the last unexpected trap.

        // S-mode.
        SET_MPP_S
        CLR_MPV
        li      s7, 1
        la      t0, s_code
        csrw    mepc, t0
        mret
s_code: csrr    t2, SCOUNTINHIBIT        // Must not trap.
        ecall                            // Back to M-mode through the handler.
s_done: li      s6, 2
        bnez    s4, fail                 // Check 2: no trap in S-mode.

        // VS-mode.
        SET_MPP_S
        SET_MPV
        li      s7, 2
        la      t0, vs_code
        csrw    mepc, t0
        mret
vs_code: csrr   t2, SCOUNTINHIBIT        // Must raise virtual-instruction.
        ecall
vs_done: li     s6, 3
        li      t0, 1
        bne     s4, t0, fail             // Check 3: one trap in VS-mode.
        li      s6, 4
        li      t0, 22
        bne     s5, t0, fail             // Check 4: its cause is virtual-instruction.

        li      t1, 1
        j       finish
fail:   slli    t1, s6, 1
        ori     t1, t1, 1
finish: la      t0, tohost
        STORE   t1, 0(t0)
1:      j       1b

// Any trap ends the current phase (S-mode: s7 = 1, VS-mode: s7 = 2). An ecall from S-mode
// (9) or VS-mode (10) is the expected end; any other trap is counted and its cause kept.
handler:
        csrr    t3, mcause
        li      t4, 9
        beq     t3, t4, 1f
        li      t4, 10
        beq     t3, t4, 1f
        addi    s4, s4, 1
        mv      s5, t3
1:      la      t4, s_done
        li      t3, 1
        beq     s7, t3, 2f
        la      t4, vs_done
2:      csrw    mepc, t4
        li      t0, MSTATUS_MPP_M        // Return to M-mode.
        csrs    mstatus, t0
        CLR_MPV
        mret

        .section .tohost, "aw"
        .align 6
        .globl tohost
tohost: .dword 0
        .globl fromhost
fromhost: .dword 0
