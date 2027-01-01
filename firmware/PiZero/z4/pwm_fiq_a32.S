// The PWM's edges (pwm_pi.c), in place of startup.S's FIQ fault. FIQ mode has its own r8-r14, and no C or
// floating point runs here, so only r0-r4 are saved.

    .syntax unified
    .arm

    .equ EDGE, 0
    .equ END, 4
    .equ NEXT, 8
    .equ TABLE, 12
    .equ BASE, 16
    .equ PERIOD, 20
    .equ SPIN, 24
    .equ LEAD, 28
    .equ PERIODS, 32
    .equ EDGES, 36
    .equ LATE, 40
    .equ CYCLES, 44

    .section .text.pwm_fiq, "ax"
    .globl fiq_entry
fiq_entry:
    mrc     p15, 0, r8, c14, c3, 1      @ CNTV_CTL
    tst     r8, #4                      @ ISTATUS: clear if the timer was stopped as this was taken
    subseq  pc, lr, #4
    push    {r0-r4}
    mrc     p15, 0, r4, c9, c13, 0      @ PMCCNTR, for the cost
    ldr     r8, =pwm_fiq
    ldr     r10, =0x3F200000            @ GPIO
    ldr     r9, [r8, #EDGE]
1:  ldr     r11, [r9]
    ldr     r12, [r8, #BASE]
    add     r11, r11, r12               @ when this edge is due
2:  isb
    mrrc    p15, 1, r0, r1, c14         @ CNTVCT
    subs    r2, r11, r0
    ble     3f
    ldr     r3, [r8, #SPIN]
    cmp     r2, r3
    bls     2b
    ldr     r3, [r8, #LEAD]
    sub     r2, r2, r3
    mcr     p15, 0, r2, c14, c3, 0      @ CNTV_TVAL, which also takes this interrupt back
    isb
    str     r9, [r8, #EDGE]
    mrc     p15, 0, r0, c9, c13, 0
    ldr     r1, [r8, #CYCLES]
    sub     r0, r0, r4
    add     r1, r1, r0
    str     r1, [r8, #CYCLES]
    pop     {r0-r4}
    subs    pc, lr, #4

3:  ldr     r0, [r9, #4]
    ldr     r1, [r9, #8]
    str     r0, [r10, #0x1C]            @ GPSET0
    str     r1, [r10, #0x28]            @ GPCLR0
    rsb     r2, r2, #0
    ldr     r3, [r8, #LATE]
    cmp     r2, r3
    strhi   r2, [r8, #LATE]
    ldr     r3, [r8, #EDGES]
    add     r3, r3, #1
    str     r3, [r8, #EDGES]
    add     r9, r9, #12
    ldr     r3, [r8, #END]
    cmp     r9, r3
    blo     1b

    /* The end of the period. One that would start a whole period late, after a stall, starts now instead. */
    ldr     r3, [r8, #PERIOD]
    add     r12, r12, r3
    mrrc    p15, 1, r0, r1, c14
    sub     r1, r0, r12
    cmp     r1, r3
    movge   r12, r0
    str     r12, [r8, #BASE]
    ldr     r3, [r8, #PERIODS]
    add     r3, r3, #1
    str     r3, [r8, #PERIODS]
    ldr     r0, [r8, #NEXT]
    str     r0, [r8, #TABLE]
    ldr     r1, [r0], #4                @ the count, and then the first edge
    mov     r9, r0
    add     r1, r1, r1, lsl #1
    add     r1, r0, r1, lsl #2
    str     r1, [r8, #END]
    b       1b
    .ltorg
