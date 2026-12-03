ENTRY(_start)
OUTPUT_ARCH(riscv)

SECTIONS {
    . = 0x70000000;
    .tohost : { *(.tohost) }
    . = 0x80000000;
    .text : { *(.text) }
    . = 0x80001000;
    .data : { *(.data) }
}
