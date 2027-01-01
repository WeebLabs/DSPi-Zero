// Starts an AArch32 Pi image on QEMU's raspi3b, whose cores come up in AArch64 at EL3. It enters the image
// at 0x8000 in HYP mode, as the GPU firmware does, and parks the other cores. Built and run by
// run_qemu_boot.sh.
    .text
    .global _start
_start:
    mrs     x0, mpidr_el1
    and     x0, x0, #3
    cbnz    x0, park
    mrs     x0, currentel
    cmp     x0, #(3 << 2)
    b.ne    park                    // not EL3: nothing below would work
    mov     x0, #0x131              // SCR_EL3: RW = 0, EL2 in AArch32; HCE, NS, RES1
    msr     scr_el3, x0
    msr     cptr_el3, xzr
    mov     x0, #0x1DA              // HYP, A, I and F masked
    msr     spsr_el3, x0
    mov     x0, #0x8000
    msr     elr_el3, x0
    movz    x3, #0x4144             // LOADER_LAUNCH_MAGIC: skips the 4 s LED flicker
    movk    x3, #0x4C4F, lsl #16
    mov     x0, #0
    mov     x1, #0xC43
    mov     x2, #0
    isb
    eret
park:
    wfe
    b       park
