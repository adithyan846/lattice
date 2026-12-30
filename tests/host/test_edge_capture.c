/***********************************************************************************
 * FILE ID         : test_edge_capture.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the edge interrupt (platform/thejas32/edge_capture.c)
 *
 * Runs the real interrupt code against simulated registers: an interrupt line that
 * is active while the pin is HIGH, a reloading timer, a counter that runs down, and
 * a random delay before each interrupt.  The chip is simulated as its datasheet and
 * BSP describe it; that the real one behaves so is NOT shown here.
 ***********************************************************************************/
#include "test.h"
#include "hal_edge.h"
#include "hal_errno.h"
#include "hal_timer.h"
#include "config.h"
#include "interrupt.h"
#include "timer.h"
#include "irq.h"

#include <stdlib.h>

#define PIN         3U
#define PIN_BIT     (1U << PIN)
#define PIN_LINE    (1U << (GPIO_0_IRQ + PIN))
#define TIMER_LINE  (1U << TIMER_0_IRQ)
#define US          100U                /* ticks */

/* ---- the simulated chip ---- */
volatile fake_intr_t fake_intr;
volatile uint16_t fake_pin_dir = 0xFFFF;
static volatile uint16_t g_pin;
static volatile fake_timer_t g_t0, g_t2;
static uint64_t g_now;                  /* ticks of 10 ns */
static uint64_t g_t0_next;              /* 0 = stopped */
static uint32_t g_t0_control;
static bool g_t0_irq, g_irq_on, g_broken;
static uint32_t g_latency = 0;          /* largest random delay, ticks */
static uint64_t g_isr_ticks;

static void chip_update(void)
{
    if (g_t0.Control != g_t0_control)
    {
        g_t0_control = g_t0.Control;
        g_t0_next = g_t0_control == 0x03U ? g_now + g_t0.LoadCount : 0U;
        g_t0_irq = false;
    }
    while (g_t0_next != 0U && g_now >= g_t0_next)
    {
        g_t0_irq = true;
        g_t0_next += g_t0.LoadCount;
    }
}

volatile fake_timer_t *fake_timer(int n)
{
    g_now += 20U;
    chip_update();
    g_t2.CurrentValue = 0xFFFFFFFFU - (uint32_t)g_now;
    return n == TIMER_0 ? &g_t0 : &g_t2;
}

volatile uint16_t *fake_pin_reg(uint32_t mask)
{
    static volatile uint16_t v;
    v = (uint16_t)(g_pin & mask);
    return &v;
}

void thejas32_irq_start(void)               { g_irq_on = true; }
uint32_t thejas32_irq_save(void)            { return 0; }
void thejas32_irq_restore(uint32_t s)       { (void)s; }
uint32_t hal_time_us(void)                  { return (uint32_t)(g_now / US); }

static void interrupts(void)
{
    chip_update();
    for (int i = 0; i < 4; i++)             /* one may follow another directly */
    {
        uint32_t raw = (g_t0_irq ? TIMER_LINE : 0U) | ((g_pin & PIN_BIT) ? PIN_LINE : 0U);
        if (g_broken)
            raw |= TIMER_LINE;              /* a timer interrupt that never clears */
        fake_intr.INTR_STATUS = raw & fake_intr.INTR_EN;
        if (!g_irq_on || fake_intr.INTR_STATUS == 0U)
            return;
        if (g_latency != 0U)
            g_now += (uint32_t)rand() % g_latency;
        uint64_t start = g_now;
        bool timer = (fake_intr.INTR_STATUS & TIMER_LINE) != 0U;
        if (timer)
            g_t0_irq = false;               /* the handler reads EOI */
        thejas32_irq_dispatch();
        g_isr_ticks += g_now - start;
        chip_update();
    }
}

/* Hold the pin at a level for us, in steps of 0.5 us. */
static void hold(int level, uint32_t us)
{
    uint64_t end = g_now + (uint64_t)us * US;
    g_pin = level ? PIN_BIT : 0U;
    while (g_now < end)
    {
        interrupts();
        g_now += US / 2U;
    }
}

static hal_edge_t E[256];
static int drain(void)
{
    int n = hal_edge_read(E, 256);
    return n;
}

/* One frame: 8 channels and a gap, short pulses of pulse_us, high or low. */
static const uint16_t CH[8] = { 1000, 1500, 2000, 1234, 1777, 1001, 1999, 1500 };
static void frame(bool high_pulses, uint32_t pulse_us, uint32_t gap_us)
{
    for (int i = 0; i <= 8; i++)
    {
        uint32_t total = i < 8 ? CH[i] : gap_us;
        if (high_pulses) { hold(1, pulse_us); hold(0, total - pulse_us); }
        else             { hold(1, total - pulse_us); hold(0, pulse_us); }
    }
}

static void test_start(void)
{
    CHECK_EQ(hal_edge_read(E, 1), -ENODEV);
    CHECK_EQ(hal_edge_start(12), -EINVAL);          /* no documented interrupt */
    CHECK_EQ(hal_edge_start(PIN), 0);
    CHECK_EQ(fake_pin_dir, 0xFFFF & ~PIN_BIT);      /* input, others untouched */
    CHECK_EQ(fake_intr.INTR_EN, PIN_LINE | TIMER_LINE);
}

/* Largest error of the channel times over several frames, in us. */
static int worst_error(bool high_pulses, uint32_t pulse_us)
{
    int worst = 0;
    CHECK_EQ(hal_edge_start(PIN), 0);
    hold(high_pulses ? 0 : 1, 5000);
    if (!high_pulses)
        hold(0, pulse_us);
    (void)drain();
    for (int f = 0; f < 50; f++)
    {
        frame(high_pulses, pulse_us, 6000);
        int n = drain();
        CHECK_EQ(n, 9);
        for (int i = 0; i + 1 < n && i < 8; i++)
        {
            int err = abs((int)(E[i + 1].t_us - E[i].t_us) - (int)CH[i]);
            if (err > worst)
                worst = err;
            CHECK(!E[i].glitch);
        }
    }
    return worst;
}

static void test_both_polarities(void)
{
    static const uint32_t W[3] = { 200, 300, 500 };
    for (int i = 0; i < 3; i++)
    {
        g_latency = 0;
        CHECK(worst_error(true, W[i]) <= 1);
        CHECK(worst_error(false, W[i]) <= 1);
        g_latency = 5U * US;                        /* interrupts up to 5 us late */
        int hi = worst_error(true, W[i]), lo = worst_error(false, W[i]);
        printf("       pulse %u us, interrupt up to 5 us late: error %d / %d us (high / low pulses)\n",
               W[i], hi, lo);
        CHECK(hi <= 6);
        CHECK(lo <= 6);
    }
    g_latency = 0;
}

static void test_glitch_is_marked(void)
{
    CHECK_EQ(hal_edge_start(PIN), 0);
    hold(0, 1000);
    hold(1, 20);                                    /* spike */
    hold(0, 1000);
    hold(1, 300);                                   /* real pulse */
    hold(0, 1000);
    CHECK_EQ(drain(), 2);
    CHECK(E[0].glitch);
    CHECK(!E[1].glitch);
    CHECK(abs((int)(E[1].t_us - E[0].t_us) - 1020) <= 1);
}

static void rate(const char *what, uint32_t ms)
{
    hal_edge_stats_t a, b;
    uint64_t t0 = g_now;
    hal_edge_get_stats(&a);
    g_isr_ticks = 0;
    if (what[0] == 's') hold(1, ms * 1000U);
    else if (what[0] == 'n')
        while (g_now - t0 < (uint64_t)ms * 1000U * US)
            hold(rand() & 1, 1U + (uint32_t)rand() % 60U);
    else
        while (g_now - t0 < (uint64_t)ms * 1000U * US)
            frame(what[0] == 'h', 300, 7989);       /* 20 ms frames */
    hal_edge_get_stats(&b);
    uint32_t per_s = (uint32_t)((uint64_t)(b.irqs - a.irqs) * 100000000U / (g_now - t0));
    printf("       %-28s %5u interrupts/s\n", what, per_s);
    CHECK(per_s <= 20000U);                         /* the promised limit */
    CHECK(!b.stopped);
}

/* A wire that is stuck, open or noisy cannot flood the processor. */
static void test_interrupt_rate_is_bounded(void)
{
    CHECK_EQ(hal_edge_start(PIN), 0);
    rate("high pulses, normal", 1000);
    rate("low pulses, normal", 1000);
    rate("stuck high", 1000);
    rate("noise, 1..60 us", 1000);
    hold(0, 1000);
    (void)drain();
    hold(1, 300);
    hold(0, 1000);
    CHECK_EQ(drain(), 1);                           /* still works */
}

/* Nobody reads for a second: the newest edges are kept, the first is marked. */
static void test_slow_reader(void)
{
    CHECK_EQ(hal_edge_start(PIN), 0);
    hold(0, 1000);
    for (int i = 0; i < 1000; i++) { hold(1, 300); hold(0, 700); }
    CHECK_EQ(drain(), 128);
    CHECK(E[0].glitch);
    CHECK(!E[1].glitch);
    CHECK((uint32_t)(hal_time_us() - E[127].t_us) < 1100U);
    hal_edge_stats_t st;
    hal_edge_get_stats(&st);
    CHECK_EQ(st.edges, 1000);
    CHECK_EQ(st.lost, 872);
}

/* The 32-bit counter wraps after 42.9 s: right times before, across, after. */
static void test_long_silence_and_wrap(void)
{
    CHECK_EQ(hal_edge_start(PIN), 0);
    for (int i = 0; i < 4; i++)
    {
        hold(1, 300);
        hold(0, 1000);
        CHECK_EQ(drain(), 1);
        CHECK((uint32_t)(hal_time_us() - E[0].t_us - 1300U) <= 5U);
        g_now += 50ULL * 100000000ULL;              /* 50 s of silence */
    }
}

/* If the chip is not as described and an interrupt never ends: switch off. */
static void test_storm_stops_itself(void)
{
    CHECK_EQ(hal_edge_start(PIN), 0);
    g_broken = true;
    hold(0, 2000);
    g_broken = false;
    hal_edge_stats_t st;
    hal_edge_get_stats(&st);
    CHECK(st.stopped);
    CHECK_EQ(st.irqs, 101);                         /* the first, and 100 right after it */
    CHECK_EQ(fake_intr.INTR_EN, 0);
    CHECK_EQ(hal_edge_read(E, 1), -EIO);
    CHECK_EQ(hal_edge_start(PIN), 0);               /* can be started again */
    CHECK_EQ(hal_edge_read(E, 1), 0);
}

int main(void)
{
    srand(1);
    RUN(test_start);
    RUN(test_both_polarities);
    RUN(test_glitch_is_marked);
    RUN(test_interrupt_rate_is_bounded);
    RUN(test_slow_reader);
    RUN(test_long_silence_and_wrap);
    RUN(test_storm_stops_itself);
    TEST_MAIN_END();
}
