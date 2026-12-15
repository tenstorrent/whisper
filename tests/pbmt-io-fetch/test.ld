ENTRY(_start)
SECTIONS
{
  . = 0x80000000;
  .text : { *(.text) }
  . = 0x80001000;
  .tohost : { *(.tohost) }
  . = 0x80002000;
  .data : { *(.data) }
  . = 0x80010000;
  .pay0 : { *(.pay0) }
  . = 0x80011000;
  .pay1 : { *(.pay1) }
  . = 0x80012000;
  .pay2 : { *(.pay2) }
}
