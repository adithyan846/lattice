/***********************************************************************************
 * FILE ID         : ppm.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : PPM receiver decoder.  Edges come from hal_edge.h.
 *
 * The interrupt only stores times.  All decisions are made here, in the main
 * loop, from those times.  So a slow loop delays a frame but never spoils it.
 ***********************************************************************************/

#include "ppm.h"

#include "hal_edge.h"
#include "hal_timer.h"

#include <stddef.h>
#include <string.h>

#define PPM_EDGES_PER_READ      16U
/* More than the capture can hold, so one call always catches up. */
#define PPM_READS_PER_UPDATE    10U

/* Extra time before a frame is closed without seeing the next edge: the capture
 * hands an edge over about 100 us after it happened. */
#define PPM_CLOSE_MARGIN_US     300U

typedef struct
{
    bool     ready;

    /* the frame being received */
    bool     have_edge;
    uint32_t last_edge_us;
    bool     in_frame;          /* started with a proper gap, no fault so far */
    uint32_t n;
    uint16_t value[PPM_CHANNELS];

    /* result */
    uint16_t channel[PPM_CHANNELS];
    bool     link;
    uint32_t good_run;
    bool     have_frame;
    uint32_t frame_us;          /* last edge of the last good frame */
    uint32_t frame_ms;
    uint32_t frames;
    ppm_errors_t err;

    bool     have_pulse;
    uint32_t pulse_ms;

    uint32_t raw[PPM_RAW];
    uint32_t raw_n;
} ppm_t;

static ppm_t g;

int ppm_init(hal_gpio_pin_t pin)
{
    memset(&g, 0, sizeof(g));
    int ret = hal_edge_start(pin);
    if (ret != 0)
        return ret;
    g.ready = true;
    return PPM_OK;
}

/* A fault: forget the frame and wait for the next gap. */
static void frame_bad(uint32_t *counter)
{
    (*counter)++;
    g.in_frame = false;
    g.n = 0U;
    if (!g.link)
        g.good_run = 0U;
}

static void frame_good(uint32_t now_us, uint32_t now_ms)
{
    memcpy(g.channel, g.value, sizeof(g.channel));

    /* A pause too long for the link, even if nobody looked meanwhile. */
    if (g.have_frame && (uint32_t)(g.last_edge_us - g.frame_us) >= PPM_LINK_TIMEOUT_MS * 1000U)
    {
        g.link = false;
        g.good_run = 0U;
    }
    g.have_frame = true;
    g.frame_us = g.last_edge_us;
    g.frame_ms = now_ms - (uint32_t)(now_us - g.last_edge_us) / 1000U;
    g.frames++;
    if (g.good_run < PPM_GOOD_FRAMES)
        g.good_run++;
    if (g.good_run >= PPM_GOOD_FRAMES)
        g.link = true;
    g.n = 0U;
}

static void edge(const hal_edge_t *e, uint32_t now_us, uint32_t now_ms)
{
    g.have_pulse = true;
    g.pulse_ms = now_ms - (uint32_t)(now_us - e->t_us) / 1000U;

    if (e->glitch)
    {
        frame_bad(&g.err.noise);
        g.have_edge = false;            /* the time to the next edge means nothing */
        return;
    }
    if (!g.have_edge)
    {
        g.have_edge = true;
        g.last_edge_us = e->t_us;
        return;
    }

    uint32_t dt = e->t_us - g.last_edge_us;

    memmove(g.raw, g.raw + 1, sizeof(g.raw) - sizeof(g.raw[0]));
    g.raw[PPM_RAW - 1U] = dt;
    if (g.raw_n < PPM_RAW)
        g.raw_n++;

    if (dt >= PPM_GAP_MIN_US && dt <= PPM_GAP_MAX_US)
    {
        /* n is 0 here if the frame was already closed by ppm_update(). */
        if (g.in_frame && g.n == PPM_CHANNELS)
            frame_good(now_us, now_ms);
        else if (g.in_frame && g.n != 0U)
            frame_bad(&g.err.count);
        g.in_frame = true;
        g.n = 0U;
    }
    else if (dt < PPM_WIDTH_MIN_US)
        frame_bad(&g.err.width);
    else if (dt > PPM_WIDTH_MAX_US)
        frame_bad(&g.err.gap);
    else if (g.in_frame)
    {
        if (g.n < PPM_CHANNELS)
            g.value[g.n++] = (uint16_t)dt;
        else
            frame_bad(&g.err.count);
    }
    g.last_edge_us = e->t_us;
}

int ppm_update(void)
{
    if (!g.ready)
        return PPM_ERR_NOT_READY;

    uint32_t frames_before = g.frames;
    /* Taken before the edges are read: an edge older than this, less the
     * hand-over delay, is certainly among them. */
    uint32_t looked_us = hal_time_us();

    for (uint32_t i = 0; i < PPM_READS_PER_UPDATE; i++)
    {
        hal_edge_t e[PPM_EDGES_PER_READ];
        int n = hal_edge_read(e, PPM_EDGES_PER_READ);
        if (n < 0)
        {
            g.ready = false;
            g.link = false;
            return PPM_ERR_CAPTURE;
        }
        uint32_t now_us = hal_time_us();
        uint32_t now_ms = (uint32_t)hal_time_ms();
        for (int k = 0; k < n; k++)
            edge(&e[k], now_us, now_ms);
        if (n < (int)PPM_EDGES_PER_READ)
            break;
    }

    uint32_t now_us = hal_time_us();
    uint32_t now_ms = (uint32_t)hal_time_ms();

    /* Eight channels and then nothing: the gap is long enough, no need to wait
     * for the next frame. */
    int32_t quiet = (int32_t)(looked_us - g.last_edge_us);
    if (g.in_frame && g.n == PPM_CHANNELS &&
        quiet >= (int32_t)(PPM_GAP_MIN_US + PPM_CLOSE_MARGIN_US))
        frame_good(now_us, now_ms);

    if (g.link && (uint32_t)(now_ms - g.frame_ms) >= PPM_LINK_TIMEOUT_MS)
    {
        g.link = false;
        g.good_run = 0U;
    }
    return (int)(g.frames - frames_before);
}

uint16_t ppm_read_channel(uint8_t channel)
{
    return channel < PPM_CHANNELS ? g.channel[channel] : 0U;
}

bool ppm_link_ok(uint32_t now_ms)
{
    return g.ready && g.link && (uint32_t)(now_ms - g.frame_ms) < PPM_LINK_TIMEOUT_MS;
}

uint32_t ppm_last_frame_ms(void)    { return g.frame_ms; }
uint32_t ppm_frame_count(void)      { return g.frames; }

uint32_t ppm_bad_count(void)
{
    return g.err.width + g.err.gap + g.err.count + g.err.noise;
}

void ppm_get_errors(ppm_errors_t *out)
{
    if (out != NULL)
        *out = g.err;
}

bool ppm_pulses_alive(uint32_t now_ms)
{
    return g.have_pulse && (uint32_t)(now_ms - g.pulse_ms) < PPM_PULSES_ALIVE_MS;
}

uint32_t ppm_raw_times(uint32_t *us, uint32_t max)
{
    uint32_t n = g.raw_n < max ? g.raw_n : max;
    if (us == NULL)
        return 0U;
    memcpy(us, &g.raw[PPM_RAW - n], n * sizeof(us[0]));
    return n;
}
