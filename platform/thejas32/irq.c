/***********************************************************************************
 * FILE ID         : irq.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : THEJAS32 interrupt entry for the build without FreeRTOS
 *
 * riscv_hal/entry.S points mtvec at a handler that ends in the FreeRTOS port,
 * which saves the registers through pxCurrentTCB.  Without a scheduler that
 * pointer is null.  Nothing used interrupts before, so it never mattered.
 *
 * This entry saves only the registers a C function may change (16 of them, on
 * the stack in use), calls thejas32_irq_dispatch() and returns.  An exception
 * (not an interrupt) still goes to the old handler, unchanged.
 ***********************************************************************************/

#include "irq.h"
#include "encoding.h"           /* set_csr(), write_csr(), MIP_MEIP */

#ifdef WITH_FREERTOS
/* The scheduler owns mtvec and its own tick interrupt. */
void thejas32_irq_start(void) { }
#else

extern void thejas32_irq_entry(void);

/* mtvec needs a 4-byte aligned address (its low two bits are the mode, 0 =
 * every trap goes to this one address). */
__asm__ (
    "    .section .text.thejas32_irq_entry,\"ax\",@progbits\n"
    "    .align 2\n"
    "    .globl thejas32_irq_entry\n"
    "    .type  thejas32_irq_entry, @function\n"
    "thejas32_irq_entry:\n"
    "    addi sp, sp, -64\n"
    "    sw   t0,  4(sp)\n"
    "    csrr t0, mcause\n"
    "    bgez t0, 1f\n"                         /* top bit clear: exception */
    "    sw   ra,  0(sp)\n"
    "    sw   t1,  8(sp)\n"
    "    sw   t2, 12(sp)\n"
    "    sw   a0, 16(sp)\n"
    "    sw   a1, 20(sp)\n"
    "    sw   a2, 24(sp)\n"
    "    sw   a3, 28(sp)\n"
    "    sw   a4, 32(sp)\n"
    "    sw   a5, 36(sp)\n"
    "    sw   a6, 40(sp)\n"
    "    sw   a7, 44(sp)\n"
    "    sw   t3, 48(sp)\n"
    "    sw   t4, 52(sp)\n"
    "    sw   t5, 56(sp)\n"
    "    sw   t6, 60(sp)\n"
    "    call thejas32_irq_dispatch\n"
    "    lw   ra,  0(sp)\n"
    "    lw   t0,  4(sp)\n"
    "    lw   t1,  8(sp)\n"
    "    lw   t2, 12(sp)\n"
    "    lw   a0, 16(sp)\n"
    "    lw   a1, 20(sp)\n"
    "    lw   a2, 24(sp)\n"
    "    lw   a3, 28(sp)\n"
    "    lw   a4, 32(sp)\n"
    "    lw   a5, 36(sp)\n"
    "    lw   a6, 40(sp)\n"
    "    lw   a7, 44(sp)\n"
    "    lw   t3, 48(sp)\n"
    "    lw   t4, 52(sp)\n"
    "    lw   t5, 56(sp)\n"
    "    lw   t6, 60(sp)\n"
    "    addi sp, sp, 64\n"
    "    mret\n"
    "1:  lw   t0,  4(sp)\n"
    "    addi sp, sp, 64\n"
    "    j    freertos_risc_v_trap_handler\n"
    "    .size thejas32_irq_entry, . - thejas32_irq_entry\n"
    "    .text\n"
);

void thejas32_irq_start(void)
{
    clear_csr(mstatus, MSTATUS_MIE);
    write_csr(mtvec, (uint32_t)&thejas32_irq_entry);
    set_csr(mie, MIP_MEIP);                     /* external interrupts only */
    set_csr(mstatus, MSTATUS_MIE);
}

#endif /* WITH_FREERTOS */

uint32_t thejas32_irq_save(void)
{
    return clear_csr(mstatus, MSTATUS_MIE);
}

void thejas32_irq_restore(uint32_t saved)
{
    if ((saved & MSTATUS_MIE) != 0U)
        set_csr(mstatus, MSTATUS_MIE);
}
