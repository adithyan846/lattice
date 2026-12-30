/***********************************************************************************
 * FILE ID         : edge_capture.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : THEJAS32 rising-edge capture (hal_edge.h) for the PPM receiver
 *
 * THE HARDWARE
 *   The interrupt controller has "level detector lines" (THEJAS32 datasheet
 *   2.2.13): it interrupts for as long as the pin is HIGH and cannot be set to
 *   edges.  There is no timer capture either.  GPIO0..GPIO11 are interrupts
 *   10..21 (BSP interrupt.h; Arduino core, digitalPinToInterrupt()).
 *
 * HOW A LEVEL BECOMES AN EDGE
 *   1. Pin low, its interrupt on.  The pin rises: the interrupt comes at once and
 *      stores the time.  It switches the pin's interrupt off and starts TIMER_0.
 *   2. Every 100 us TIMER_0 interrupts and looks at the pin.
 *        first look: still high = real edge, already low = noise ("glitch")
 *        pin low   : timer off, pin interrupt on again -> 1.
 *   Works for both kinds of PPM (short high or short low pulses); a low pulse
 *   must last over 100 us.  The time between two rising edges is exact in both.
 *
 * WHY IT CANNOT FLOOD THE PROCESSOR
 *   After an edge the pin is ignored for at least 100 us, so noise, a loose wire
 *   or a line stuck high cost at most two short interrupts per 100 us.  If the
 *   chip behaves in another way than described and interrupts follow each other
 *   without a pause, the capture switches itself off: the link then counts as
 *   lost, the loop keeps running.
 *
 * The time comes from TIMER_2, the free-running 10 ns counter of timer.c.
 ***********************************************************************************/

#include "hal_edge.h"
#include "hal_errno.h"
#include "hal_timer.h"

#include "stdlib.h"
#include "config.h"             /* SYSTEM_FREQUENCY, GPIO_0_BASE_ADDRESS */
#include "interrupt.h"          /* intr_regs, GPIO_0_IRQ, TIMER_0_IRQ    */
#include "timer.h"              /* Timer()                               */
#include "irq.h"

#include <stddef.h>

#define EDGE_LAST_PIN           11U
#define EDGE_CHECK_US           100U
#define EDGE_RING               128U        /* power of two: ~14 PPM frames   */
#define TICKS_PER_US            (SYSTEM_FREQUENCY / 1000000U)   /* 100        */
#define TICK_NS                 (1000U / TICKS_PER_US)

/* This many interrupts in a row, each under 10 us after the last: broken. */
#define EDGE_STORM_TICKS        (10U * TICKS_PER_US)
#define EDGE_STORM_COUNT        100U

#define TIMER_LINE              ((uint32_t)1U << TIMER_0_IRQ)
#define COUNTER()               (Timer(TIMER_2).CurrentValue)   /* counts DOWN */

/* GPIO 0..15: data register address = base + (pin mask << 2), direction register
 * at base + 0x40000, 0 = input (BSP gpio.c).  GPIO_read_pin() is not used: it
 * rewrites the direction register at every read. */
#ifndef EDGE_PIN_REG
#define EDGE_PIN_REG(mask)      (*(volatile uint16_t *)(GPIO_0_BASE_ADDRESS + ((uint32_t)(mask) << 2)))
#define EDGE_DIR_REG            (*(volatile uint16_t *)(GPIO_0_BASE_ADDRESS + 0x40000UL))
#endif
#ifndef EDGE_FENCE
#define EDGE_FENCE()            __asm__ __volatile__ ("fence")
#endif

static struct
{
    /* fixed after start */
    bool     running;
    uint16_t pin_mask;
    uint32_t pin_line;

    /* interrupt only */
    uint32_t lines;             /* lines we switched on                      */
    uint32_t edge_ticks;
    bool     edge_new;          /* waits for its first look                  */
    uint32_t last_irq_ticks;
    uint32_t storm;
    uint32_t total_ticks;

    /* interrupt writes, main loop reads */
    volatile uint32_t head;
    volatile uint32_t ticks[EDGE_RING];
    volatile uint8_t  glitch[EDGE_RING];
    volatile hal_edge_stats_t st;

    /* main loop only */
    uint32_t tail;
    bool     have_time;
    uint32_t t_ticks;           /* the same moment on both clocks            */
    uint32_t t_us;
    uint32_t t_rest;
} g;

static void lines_set(uint32_t lines)
{
    g.lines = lines;
    intr_regs.INTR_EN = lines;
    EDGE_FENCE();
}

static void timer_stop(void)
{
    Timer(TIMER_0).Control = 0x0U;
    EDGE_FENCE();
}

static void timer_run(void)
{
    /* As the BSP's timer_run_in_intr_mode(): 0x03 = reload, interrupt on. */
    Timer(TIMER_0).Control = 0x0U;
    EDGE_FENCE();
    Timer(TIMER_0).LoadCount = EDGE_CHECK_US * TICKS_PER_US;
    EDGE_FENCE();
    Timer(TIMER_0).Control = 0x03U;
    EDGE_FENCE();
}

static bool pin_high(void)
{
    return EDGE_PIN_REG(g.pin_mask) != 0U;
}

/* ============================================================================
 * INTERRUPT
 * ========================================================================== */

static void on_rise(uint32_t now)
{
    g.edge_ticks = now;
    g.edge_new = true;
    lines_set(TIMER_LINE);
    timer_run();
}

static void on_check(void)
{
    (void)Timer(TIMER_0).EOI;                   /* reading it clears the interrupt */
    bool high = pin_high();

    if (g.edge_new)
    {
        g.edge_new = false;
        uint32_t i = g.head & (EDGE_RING - 1U);
        g.ticks[i] = g.edge_ticks;
        g.glitch[i] = high ? 0U : 1U;
        g.head++;
        g.st.edges++;
        if (!high)
            g.st.glitches++;
    }
    if (!high)
    {
        timer_stop();
        lines_set(TIMER_LINE | g.pin_line);
    }
}

void thejas32_irq_dispatch(void)
{
    uint32_t now = COUNTER();
    uint32_t lines = intr_regs.INTR_STATUS & g.lines;

    if ((lines & TIMER_LINE) != 0U)
        on_check();
    else if ((lines & g.pin_line) != 0U)
        on_rise(now);
    /* else: a line we did not switch on.  Counted by the storm check. */

    if ((uint32_t)(g.last_irq_ticks - now) >= EDGE_STORM_TICKS)
        g.storm = 0U;
    else if (++g.storm >= EDGE_STORM_COUNT)
    {
        timer_stop();
        lines_set(0U);
        g.st.stopped = true;
    }
    g.last_irq_ticks = now;

    uint32_t took = now - COUNTER();
    g.st.irqs++;
    g.total_ticks += took;
    if (took > g.st.irq_max_ns)                 /* in ticks until it is read */
        g.st.irq_max_ns = took;
}

/* ============================================================================
 * MAIN LOOP
 * ========================================================================== */

int hal_edge_start(hal_gpio_pin_t pin)
{
#ifdef WITH_FREERTOS
    (void)pin;
    return -ENOTSUP;                            /* see irq.c */
#else
    if (pin > EDGE_LAST_PIN)
        return -EINVAL;

    hal_edge_stop();
    (void)hal_time_us();                        /* TIMER_2 runs from here on */

    g.pin_mask = (uint16_t)(1U << pin);
    g.pin_line = (uint32_t)1U << (GPIO_0_IRQ + pin);
    g.edge_new = false;
    g.storm = 0U;
    g.total_ticks = 0U;
    g.last_irq_ticks = COUNTER() + EDGE_STORM_TICKS;
    g.head = g.tail = 0U;
    g.have_time = false;
    g.st = (hal_edge_stats_t){ 0 };

    EDGE_DIR_REG = (uint16_t)(EDGE_DIR_REG & ~g.pin_mask);      /* input */
    EDGE_FENCE();

    g.running = true;
    lines_set(TIMER_LINE | g.pin_line);
    thejas32_irq_start();
    return 0;
#endif
}

void hal_edge_stop(void)
{
    uint32_t irq = thejas32_irq_save();
    if (g.running)
    {
        timer_stop();
        lines_set(0U);
    }
    g.running = false;
    thejas32_irq_restore(irq);
}

/* Counter value -> microseconds.  Edges are chained to each other, so the time
 * between two of them is exact; "now" only sets the first one, and again after
 * a silence (the counter wraps after 42.9 s). */
static uint32_t edge_time_us(uint32_t ticks, uint32_t now_ticks, uint32_t now_us)
{
    uint32_t direct = now_us - (ticks - now_ticks) / TICKS_PER_US;     /* counts down */
    uint32_t gone = g.t_ticks - ticks + g.t_rest;
    uint32_t chained = g.t_us + gone / TICKS_PER_US;
    int32_t diff = (int32_t)(chained - direct);

    if (!g.have_time || diff > 1000 || diff < -1000)
    {
        g.t_us = direct;
        g.t_rest = 0U;
        g.have_time = true;
    }
    else
    {
        g.t_us = chained;
        g.t_rest = gone % TICKS_PER_US;
    }
    g.t_ticks = ticks;
    return g.t_us;
}

int hal_edge_read(hal_edge_t *out, uint32_t max)
{
    if (out == NULL)
        return -EINVAL;
    if (!g.running)
        return -ENODEV;
    if (g.st.stopped)
        return -EIO;

    uint32_t n = 0U;
    uint32_t now_us = 0U, now_ticks = 0U;

    while (n < max && g.tail != g.head)
    {
        /* The oldest entry may be overwritten while it is copied. */
        uint32_t irq = thejas32_irq_save();
        bool lost = (uint32_t)(g.head - g.tail) > EDGE_RING;
        if (lost)
        {
            g.st.lost += g.head - g.tail - EDGE_RING;
            g.tail = g.head - EDGE_RING;
        }
        uint32_t ticks = g.ticks[g.tail & (EDGE_RING - 1U)];
        bool glitch = g.glitch[g.tail & (EDGE_RING - 1U)] != 0U;
        g.tail++;
        thejas32_irq_restore(irq);

        now_us = hal_time_us();                 /* later than any edge read here */
        now_ticks = COUNTER();
        out[n].t_us = edge_time_us(ticks, now_ticks, now_us);
        out[n].glitch = glitch || lost;
        n++;
    }
    return (int)n;
}

void hal_edge_get_stats(hal_edge_stats_t *out)
{
    if (out == NULL)
        return;
    uint32_t irq = thejas32_irq_save();
    *out = g.st;
    uint32_t total = g.total_ticks;
    thejas32_irq_restore(irq);
    out->irq_max_ns *= TICK_NS;
    out->irq_total_us = total / TICKS_PER_US;
}
