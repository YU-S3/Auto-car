ENTRY(_start)
SECTIONS {
  .bmhd 0xa0000000 : { KEEP(*(.bmhd)) }
  ASSERT(SIZEOF(.bmhd)==32,"BMHD size")
  .boot 0xa0000020 : { KEEP(*(.reset)) *(.cold_setup) *(.trap_table) }
  __stream = ALIGN(ADDR(.boot)+SIZEOF(.boot),8);
  .constants 0x70001000 : AT(__stream) { *(.rodata*) *(.srodata*) *(.sdata2*) . = ALIGN(8); }
  __const_size = SIZEOF(.constants);
  .payload 0x70100000 : AT(__stream+SIZEOF(.constants)) {
      __payload_start = .; KEEP(*(.entry)) *(.text*) *(.data*) . = ALIGN(8); __payload_end = .;
  }
  ASSERT(SIZEOF(.constants)<=0x2000,"overlap with camera frame")
  ASSERT(SIZEOF(.payload)<=0x4000,"PSPR overflow")
  ASSERT(SIZEOF(.payload)+SIZEOF(.constants)<=0x5000,"DSPR staging overflow")
  ASSERT(SIZEOF(.payload)+SIZEOF(.constants)>=448*36,"trace needs initialized DSPR ECC")
  .rw (NOLOAD) : { *(.sdata*) *(.bss*) *(COMMON) }
  ASSERT(SIZEOF(.rw)==0,"uninitialized C runtime state")
}
