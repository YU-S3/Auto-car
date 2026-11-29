/* TC26x Internal Start. Same valid BMHD0 as the inspected board. */
.section .bmhd,"a"
.long 0, 0xb3590070, 0, 0, 0, 0, 0x791eb864, 0x86e1479b
.section .reset,"ax"
.global _start
_start:
    disable
    movh.a %a10,0x7001
    lea %a10,[%a10]-4096
    /* Full ECC-width writes to the dashboard's DSPR and context area. */
    movh.a %a2,0x7001
    lea %a2,[%a2]-20480
    mov %d0,0
    mov %d1,0
    mov %d2,2560
.Lzero:
    st.d [%a2+]8,%e0
    add %d2,-1
    jnz %d2,.Lzero
    /* 64 context save areas at 0x7000f000, chain from low to high. */
    movh.a %a2,0x7001
    lea %a2,[%a2]-4096
    movh %d0,0x7
    addi %d0,%d0,0x3c1
    mov %d2,63
.Lcsa:
    st.w [%a2+]64,%d0
    add %d0,1
    add %d2,-1
    jnz %d2,.Lcsa
    dsync
    mov %d0,0
    mtcr $pcxi,%d0
    movh %d0,0x7
    addi %d0,%d0,0x3fd
    mtcr $lcx,%d0
    addi %d0,%d0,-61
    mtcr $fcx,%d0
    isync
    /* Copy code from PFlash to PSPR before entering it. */
    movh.a %a2,hi:__payload_load
    lea %a2,[%a2]lo:__payload_load
    movh.a %a3,hi:__payload_start
    lea %a3,[%a3]lo:__payload_start
    movh.a %a4,hi:__payload_end
    lea %a4,[%a4]lo:__payload_end
.Lcopy:
    ld.d %e0,[%a2+]8
    st.d [%a3+]8,%e0
    jne.a %a3,%a4,.Lcopy
    dsync
    isync
    j cold_setup

.section .trap_table,"ax"
.balign 256
.global monitor_traps
monitor_traps:
.rept 8
    j monitor_fault
    .balign 32
.endr
monitor_fault:
    disable
    movh.a %a2,0x7001
    lea %a2,[%a2]-12140
    st.w [%a2]0,%d15
    j monitor_fault
