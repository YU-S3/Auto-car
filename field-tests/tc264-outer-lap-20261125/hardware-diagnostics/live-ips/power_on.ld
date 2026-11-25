ENTRY(_start)
SECTIONS {
  .bmhd 0xa0000000 : { KEEP(*(.bmhd)) }
  ASSERT(SIZEOF(.bmhd)==32,"BMHD0 must fill exactly one page")
  .boot 0xa0000020 : { KEEP(*(.reset)) *(.cold_setup) *(.trap_table) }
  .constants ALIGN(8) : { *(.rodata*) *(.srodata*) *(.sdata2*) . = ALIGN(8); }
  __payload_load = ADDR(.constants) + SIZEOF(.constants);
  .payload 0x70102000 : AT(__payload_load) {
      __payload_start = .; KEEP(*(.entry)) *(.text*) . = ALIGN(8); __payload_end = .;
  }
  ASSERT(SIZEOF(.payload)<=0x2000,"PSPR code overflow")
  ASSERT(__payload_load+SIZEOF(.payload)<=0xa0004000,"only TC26x PF0 S0 may be used")
  .rw (NOLOAD) : { *(.data*) *(.sdata*) *(.bss*) *(COMMON) }
  ASSERT(SIZEOF(.rw)==0,"no uninitialized C runtime state allowed")
}
