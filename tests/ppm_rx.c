/***********************************************************************************
 * FILE ID         : ppm_rx.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : PPM receiver test (REC BT-101 on GPIO3 = header J2 pin 16)
 *
 * Runs devices/ppm and the edge interrupt on the board, on their own.
 *   BEFORE CONNECTING: the signal must not be above 3.3 V (notes/agents/NOTE_rx.md).
 *
 *   1. raw pulses, channels, frame rate, errors for 20 s: move every stick and
 *      switch, one at a time, and note which CH moves and which way (rc_config.h)
 *   2. what the interrupt costs: a fixed piece of work, timed without and with it
 *   3. transmitter OFF: prints what the receiver really does (stops its pulses,
 *      repeats the old values, or sends a preset), with times
 *   4. transmitter ON again: how long until the link is good
 *
 * Run:  make flash TEST=ppm_rx   then   make monitor.   No motors, props off.
 ***********************************************************************************/
#include "test_console.h"
#include "board.h"
#include "hal_edge.h"
#include "ppm.h"

#define CHANGE_US       40U         /* a channel moved, not just jitter */

static uint32_t now(void) { return (uint32_t)hal_time_ms(); }

static uint32_t diff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

static void get(uint16_t *ch)
{
    for (uint8_t i = 0; i < PPM_CHANNELS; i++)
        ch[i] = ppm_read_channel(i);
}

static bool moved(const uint16_t *a, const uint16_t *b)
{
    for (int i = 0; i < (int)PPM_CHANNELS; i++)
        if (diff(a[i], b[i]) > CHANGE_US)
            return true;
    return false;
}

static void print_channels(const uint16_t *ch)
{
    for (uint32_t i = 0; i < PPM_CHANNELS; i++)
    {
        tc_print(" "); tc_u32(i + 1U); tc_print(":"); tc_u32(ch[i]);
    }
}

static void print_errors(void)
{
    ppm_errors_t e;
    ppm_get_errors(&e);
    tc_print("bad: width "); tc_u32(e.width);
    tc_print(" gap "); tc_u32(e.gap);
    tc_print(" count "); tc_u32(e.count);
    tc_print(" noise "); tc_u32(e.noise);
}

static bool key(char want)
{
    uint8_t c;
    while (hal_uart_read(HAL_UART_0, &c, 1, 0) == 1)
        if ((c | 0x20U) == ((uint8_t)want | 0x20U))
            return true;
    return false;
}

/* ---- 1. raw view ---- */

static void raw_view(uint32_t ms)
{
    uint32_t t0 = now(), last = t0, frames = ppm_frame_count();
    hal_edge_stats_t a, b;
    hal_edge_get_stats(&a);

    while (now() - t0 < ms)
    {
        (void)ppm_update();
        if (now() - last < 500U)
            continue;

        uint32_t raw[PPM_RAW], n = ppm_raw_times(raw, PPM_RAW);
        uint16_t ch[PPM_CHANNELS];
        uint32_t span = now() - last;
        get(ch);
        tc_print("raw us:");
        for (uint32_t i = 0; i < n; i++) { tc_print(" "); tc_u32(raw[i]); }
        tc_print("\r\n   CH"); print_channels(ch);
        tc_print("  | "); tc_u32((ppm_frame_count() - frames) * 1000U / span);
        tc_print(" frames/s | "); print_errors();
        tc_print(ppm_link_ok(now()) ? " | LINK OK\r\n" : " | NO LINK\r\n");
        frames = ppm_frame_count();
        last += span;
    }

    hal_edge_get_stats(&b);
    uint32_t edges = b.edges - a.edges;
    if (edges != 0U)
    {
        tc_print("  the line rests ");
        tc_print((b.irqs - a.irqs) / edges < 7U ? "LOW (short high pulses)\r\n"
                                                : "HIGH (short low pulses)\r\n");
    }
}

/* ---- 2. cost of the interrupt ---- */

/* The same work every time; returns how long it took. */
static uint32_t fixed_work(void)
{
    uint32_t t0 = hal_time_us();
    for (volatile uint32_t i = 0; i < 1000000U; i++) { }
    return hal_time_us() - t0;
}

static void interrupt_cost(void)
{
    tc_print("\r\n2. Cost of the interrupt (about 1 s)\r\n");
    hal_edge_stop();
    uint32_t without = fixed_work();
    if (ppm_init(BOARD_PPM_PIN) != PPM_OK)
        return;
    hal_edge_stats_t s;
    uint32_t with = fixed_work();
    hal_edge_get_stats(&s);
    uint32_t extra = with > without ? with - without : 0U;

    tc_print("  same work: "); tc_u32(without); tc_print(" us without, ");
    tc_u32(with); tc_print(" us with\r\n  ");
    tc_u32(s.irqs); tc_print(" interrupts, longest handler "); tc_u32(s.irq_max_ns);
    tc_print(" ns (entry and exit not included)\r\n  share of the processor: ");
    tc_u32(extra / (with / 1000U + 1U)); tc_print(" of 1000");
    if (s.irqs != 0U)
    {
        tc_print(", per interrupt with entry and exit: ");
        tc_u32(extra * 1000U / s.irqs); tc_print(" ns");
    }
    tc_print("\r\n");
    tc_result(s.irqs > 0U, "interrupts arrive", "no signal, wrong pin, or no common GND");
    tc_result(s.irq_max_ns <= 10000U && extra <= with / 10U,
              "handler under 10 us and under 10 % of the processor",
              "report these numbers before flying");
}

/* ---- 3 and 4: what really happens ---- */

typedef struct
{
    uint32_t t0;
    bool     link, pulses;
    uint32_t link_lost, link_back, pulses_stopped, pulses_back;     /* 0 = never */
    uint32_t last_print;
    uint16_t shown[PPM_CHANNELS];
} watch_t;

static void stamp(const watch_t *w)
{
    tc_print("  t = "); tc_u32(now() - w->t0); tc_print(" ms: ");
}

static void watch_start(watch_t *w)
{
    memset(w, 0, sizeof(*w));
    (void)ppm_update();
    w->t0 = now();
    w->link = ppm_link_ok(now());
    w->pulses = ppm_pulses_alive(now());
    get(w->shown);
}

/* One step: decode, and print every change with its time. */
static void watch_step(watch_t *w)
{
    (void)ppm_update();
    uint32_t t = now();
    bool pulses = ppm_pulses_alive(t), link = ppm_link_ok(t);
    uint16_t ch[PPM_CHANNELS];

    if (pulses != w->pulses)
    {
        w->pulses = pulses;
        *(pulses ? &w->pulses_back : &w->pulses_stopped) = t;
        stamp(w);
        tc_print(pulses ? "pulses again\r\n" : "pulses STOPPED (none for 100 ms)\r\n");
    }
    if (link != w->link)
    {
        w->link = link;
        *(link ? &w->link_back : &w->link_lost) = t;
        stamp(w);
        if (link)
            tc_print("link OK\r\n");
        else
        {
            tc_print("link LOST, "); tc_u32(t - ppm_last_frame_ms());
            tc_print(" ms after the last good frame; cause: ");
            tc_print(pulses ? "pulses, but no good frame\r\n" : "silence\r\n");
        }
    }
    get(ch);
    if (link && moved(ch, w->shown) && t - w->last_print >= 200U)
    {
        w->last_print = t;
        memcpy(w->shown, ch, sizeof(ch));
        stamp(w);
        tc_print("values now"); print_channels(ch); tc_print("\r\n");
    }
}

static void test_off(void)
{
    watch_t w;
    uint16_t before[PPM_CHANNELS], after[PPM_CHANNELS];

    tc_print("\r\n3. TRANSMITTER OFF\r\n"
             "  Throttle at about HALF, arm switch (CH5) ON.  Leave the sticks alone.\r\n"
             "  Type R when ready.\r\n");
    while (!key('r'))
        (void)ppm_update();
    get(before);
    tc_print("  before:"); print_channels(before);
    tc_print("\r\n  Now switch the transmitter OFF.  Type F when it is off.\r\n");

    watch_start(&w);
    while (!key('f'))
        watch_step(&w);

    uint32_t frames = ppm_frame_count(), t = now();
    tc_print("  watching for 5 s ...\r\n");
    while (now() - t < 5000U)
        watch_step(&w);
    frames = ppm_frame_count() - frames;
    get(after);

    tc_print("\r\n  RESULT: ");
    if (!ppm_link_ok(now()) && !ppm_pulses_alive(now()))
        tc_print("the receiver stops its pulses.  This is what we want.\r\n");
    else if (!ppm_link_ok(now()))
        tc_print("pulses go on but are not valid.  The link counts as lost: safe.\r\n");
    else
    {
        tc_print(moved(before, after) ? "the receiver sends PRESET values:"
                                      : "the receiver REPEATS THE OLD VALUES:");
        print_channels(after);
        tc_print("\r\n  "); tc_u32(frames);
        tc_print(" good frames in 5 s with the transmitter off.\r\n"
                 "  The firmware CANNOT see that the link is gone.  DO NOT FLY.\r\n"
                 "  What to do: notes/agents/NOTE_rx.md, \"old values\".\r\n");
    }
    tc_result(!ppm_link_ok(now()), "transmitter off is noticed",
              "set the receiver's failsafe to: no pulses");
    if (w.link_lost != 0U)
        tc_result(w.pulses_stopped == 0U || w.link_lost - (w.pulses_stopped - 100U) <= 500U,
                  "lost within 0.5 s of the last pulse", "see the times above");
}

static void test_on(void)
{
    watch_t w;
    tc_print("\r\n4. TRANSMITTER ON\r\n  Switch it on again (30 s).\r\n");
    watch_start(&w);
    while (!ppm_link_ok(now()) && now() - w.t0 < 30000U)
        watch_step(&w);
    uint32_t t = now();
    while (now() - t < 2000U)
        watch_step(&w);
    if (w.link_back != 0U && w.pulses_back != 0U)
    {
        tc_print("  first pulse to good link: ");
        tc_u32(w.link_back - w.pulses_back); tc_print(" ms\r\n");
    }
    tc_result(ppm_link_ok(now()), "link good again", "transmitter on?  receiver bound?");
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: PPM receiver on " BOARD_PPM_PIN_NAME " ====\r\n"
             "3.3 V only on this pin.  No motors, props off.\r\n");

    int ret = ppm_init(BOARD_PPM_PIN);
    tc_result(ret == PPM_OK, "edge capture started", "hal_edge_start failed");

    tc_print("\r\n1. Transmitter ON.  Move one stick or switch at a time (20 s).\r\n");
    raw_view(20000U);
    tc_result(ppm_link_ok(now()), "link good", "look at the raw times: 8 of 1000..2000, then a gap");

    interrupt_cost();
    raw_view(1000U);
    if (ppm_link_ok(now()))
    {
        test_off();
        test_on();
    }
    else
        tc_print("\r\nSteps 3 and 4 need a good link first.\r\n");

    hal_edge_stats_t s;
    hal_edge_get_stats(&s);
    tc_result(!s.stopped, "the capture never switched itself off", "interrupts without a pause");
    tc_summary("ppm_rx");

    tc_print("Raw view goes on.\r\n");
    for (;;)
        raw_view(10000U);
}
