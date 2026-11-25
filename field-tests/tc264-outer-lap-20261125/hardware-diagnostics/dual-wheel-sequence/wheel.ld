ENTRY(wheel_entry)
MEMORY { bench (rx) : ORIGIN = 0xA0240000, LENGTH = 256K }
SECTIONS {
  .text : { KEEP(*(.entry)) *(.text*) *(.rodata*) *(.srodata*) *(.sdata2*) } > bench
  .rw : { *(.data*) *(.sdata*) *(.bss*) *(COMMON) } > bench
  ASSERT(SIZEOF(.rw) == 0, "module cannot depend on C startup or writable static variables")
  ASSERT(wheel_entry == ORIGIN(bench), "unexpected diagnostic entry point")
}
