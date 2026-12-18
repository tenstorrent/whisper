ENTRY(_start)
SECTIONS
{
  . = 0x80000000;
  .text : { *(.text) }
  . = 0x80001000;
  .tohost : { *(.tohost) }
  . = 0x80002000;
  .data : { *(.data) }
  . = 0x80010ffe;
  .edge : { *(.edge) }
}
