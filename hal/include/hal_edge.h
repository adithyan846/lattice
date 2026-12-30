#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "hal_gpio.h"

/*
 * RISING-EDGE CAPTURE on one GPIO, by interrupt.
 *
 * The time of every rising edge is stored in the background and read later from
 * the main loop, so a slow loop does not spoil the timing.  One pin at a time.
 * On THEJAS32: GPIO0..GPIO11 only, and TIMER_0 is used (edge_capture.c).
 */

typedef struct {
    uint32_t t_us;      /* time of the edge, same clock as hal_time_us()     */
    bool     glitch;    /* noise: the line did not stay high (100 us), or
                           edges before this one were lost                   */
} hal_edge_t;

typedef struct {
    uint32_t edges;         /* rising edges seen, glitches included          */
    uint32_t glitches;
    uint32_t lost;          /* overwritten before the main loop read them    */
    uint32_t irqs;          /* interrupts handled                            */
    uint32_t irq_max_ns;    /* longest handler run                           */
    uint32_t irq_total_us;  /* time spent in the handler, wraps              */
    bool     stopped;       /* interrupts came without pause: switched off   */
} hal_edge_stats_t;

/* Make the pin an input and start.  0, -EINVAL (pin has no interrupt). */
int  hal_edge_start(hal_gpio_pin_t pin);
void hal_edge_stop(void);

/* Oldest unread edges, at most max.  Never waits.  Returns how many,
 * -ENODEV before hal_edge_start(), -EIO when the capture stopped itself. */
int  hal_edge_read(hal_edge_t *out, uint32_t max);

void hal_edge_get_stats(hal_edge_stats_t *out);
