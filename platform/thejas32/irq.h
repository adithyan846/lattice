/*
 * irq.h - THEJAS32 platform-internal: interrupts without FreeRTOS.
 *
 * The BSP sends every trap to FreeRTOS, which stores the registers in the
 * current task.  The flight firmware runs no task, so an interrupt there would
 * write through a null pointer.  irq.c brings its own entry instead.
 */
#ifndef THEJAS32_IRQ_H
#define THEJAS32_IRQ_H

#include <stdint.h>

/* Point the trap vector at irq.c and allow external interrupts.  Each device
 * line must still be switched on in the interrupt controller. */
void thejas32_irq_start(void);

/* Global interrupts off / back to what they were.  Keep the time short. */
uint32_t thejas32_irq_save(void);
void     thejas32_irq_restore(uint32_t saved);

/* Called with interrupts off for every external interrupt (edge_capture.c). */
void thejas32_irq_dispatch(void);

#endif
