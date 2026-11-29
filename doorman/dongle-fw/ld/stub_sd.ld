/* Boot stub, layout "sd" (src/stub.c, src/banks.h; Pro Micro "sd" build: the SoftDevice area (0x1000-0x25FFF) is left alone): at the app start.
   The "sd" boards have a UF2 bootloader: no payload, the install image writes bank A itself (src/stub.c).
   Must end below bank A: the linker checks it. */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00026000, LENGTH = 0x00030000 - 0x00026000
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 0x3E000
}
ENTRY(stub_main)
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) } > FLASH
  .payload : { KEEP(*(.payload)) } > FLASH
  /DISCARD/ : { *(.data*) *(.bss*) *(.ARM.*) }
  __stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
