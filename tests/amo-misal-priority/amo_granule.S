# M-mode, no translation. AMOADD.W at 0x80010002: all four bytes lie in one 16-byte block of a
# region with a 16-byte misaligned atomicity granule, so it must complete without an exception.
# Ends with a0 = mcause (0 if nothing trapped), a1 = the word at 0x80010000 (0x00050000 if the AMO
# was done); tohost = 1 if nothing trapped, 3 if it did.
  .option norvc
  .text
  .globl _start
_start:
  la t0, handler
  csrw mtvec, t0
  li a0, 0
  li t1, 0x80010002
  li t2, 5
  amoadd.w t3, t2, (t1)
  j done
  .align 2
handler:
  csrr a0, mcause
done:
  li t1, 0x80010000
  lw a1, 0(t1)
  li t3, 1
  beqz a0, 1f
  li t3, 3
1:
  la t0, tohost
  sd t3, 0(t0)
2: j 2b
  .data
  .align 3
  .globl tohost
tohost: .dword 0
  .globl fromhost
fromhost: .dword 0
