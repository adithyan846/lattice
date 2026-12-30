/* Host stand-in for the BSP's interrupt.h: numbers as in the real one. */
#pragma once
#include <stdint.h>
#define TIMER_0_IRQ             7
#define GPIO_0_IRQ              10
typedef struct { uint32_t INTR_EN, INTR_STATUS; } fake_intr_t;
extern volatile fake_intr_t fake_intr;
#define intr_regs               fake_intr
