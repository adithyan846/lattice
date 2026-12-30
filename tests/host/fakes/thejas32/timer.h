/* Host stand-in for the BSP's timer.h.  Every access takes 0.2 us. */
#pragma once
#include <stdint.h>
#define TIMER_0                 0
#define TIMER_2                 2
typedef struct { uint32_t LoadCount, CurrentValue, Control, EOI; } fake_timer_t;
volatile fake_timer_t *fake_timer(int n);
#define Timer(n)                (*fake_timer(n))
/* the GPIO registers, see edge_capture.c */
extern volatile uint16_t fake_pin_dir;
volatile uint16_t *fake_pin_reg(uint32_t mask);
#define EDGE_PIN_REG(mask)      (*fake_pin_reg(mask))
#define EDGE_DIR_REG            fake_pin_dir
#define EDGE_FENCE()            ((void)0)
