/* STM compare 0, CPU0 priority 1, 32-byte vector spacing. Hardware saves the
   upper register context on interrupt entry. No stack or function calls here. */
.section .trap_table,"ax"
.balign 64
.global route_irq_table
route_irq_table:
    .space 32
    movh.a %a15,0xf004
    movh %d15,0x1e00
    st.w [%a15]-20220,%d15
    ld.w %d15,[%a15]-20200
    movh %d14,0x0800
    addi %d14,%d14,0x0800
    andn %d15,%d15,%d14
    st.w [%a15]-20200,%d15
    movh %d15,4
    st.w [%a15]-16124,%d15
    ld.w %d15,[%a15]-16112
    movh %d14,8
    andn %d15,%d15,%d14
    st.w [%a15]-16112,%d15
    movh.a %a15,0xf000
    mov %d15,0
    st.w [%a15]60,%d15
    mov %d15,1
    st.w [%a15]64,%d15
    movh.a %a15,0x7001
    st.w [%a15]-16128,%d15
    dsync
    rfe
