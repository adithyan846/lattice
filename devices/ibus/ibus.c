/***********************************************************************************
 * FILE ID         : ibus.c
 * VERSION         : 1.0.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : FlySky iBUS RC receiver driver
 *
 * C port of the Arduino IBusBM servo-frame decoder, with the Arduino Stream
 * (Serial1) swapped for the Lattice HAL UART.  Only the receive / channel path
 * is implemented (no i-BUS telemetry sensor replies).
 *
 * Frames are found with a sliding window (0x20 0x40 header + checksum), so
 * the parser locks on from any point in the byte stream; see PARSER STATE.
 ***********************************************************************************/

#include "ibus.h"

#include "hal_timer.h"      /* hal_time_ms() */

#include <stddef.h>
#include <string.h>

/* ============================================================================
 * PARSER STATE
 *
 * Sliding window over the byte stream.  A frame is accepted when the window
 * holds 32 bytes that start with 0x20 0x40 and whose checksum matches.  On a
 * bad checksum the window slides by one byte and the search goes on, so the
 * parser locks onto the stream from any starting point and never needs to
 * see the gap between frames.
 *
 * (The first version found frame starts from a >= 3 ms silence between
 * bytes.  That only works if every byte is timestamped the moment it
 * arrives; the platform now buffers received bytes, so arrival times are not
 * known here and gap detection would drop good frames.)
 * ========================================================================== */

typedef struct
{
    bool          ready;
    hal_uart_t    port;
    uint8_t       win[IBUS_FRAME_LEN];
    uint32_t      len;
    uint16_t      channel[IBUS_MAX_CHANNELS];
    uint32_t      last_frame_ms;
    uint32_t      frame_count;
    uint32_t      bad_checksum;
} ibus_t;

static ibus_t g_ibus;

/* ============================================================================
 * LIFECYCLE
 * ========================================================================== */

int ibus_init(hal_uart_t port)
{
    memset(&g_ibus, 0, sizeof(g_ibus));
    g_ibus.port = port;

    const hal_uart_config_t cfg =
    {
        .baud_rate = 115200,
        .data_bits = 8,
        .stop_bits = 1,
        .parity    = false,
    };

    int ret = hal_uart_init(port, &cfg);
    if (ret != 0)
        return ret;   /* propagate HAL error; caller treats this as "no RC" */

    g_ibus.ready = true;
    return IBUS_OK;
}

/* ============================================================================
 * FRAME DECODE
 * ========================================================================== */

static void win_drop(uint32_t n)
{
    if (n >= g_ibus.len)
    {
        g_ibus.len = 0;
        return;
    }
    memmove(g_ibus.win, g_ibus.win + n, g_ibus.len - n);
    g_ibus.len -= n;
}

/* Drop bytes from the front until the window could be the start of a frame. */
static void win_align(void)
{
    for (;;)
    {
        if (g_ibus.len >= 1U && g_ibus.win[0] != IBUS_FRAME_LEN)
            win_drop(1);
        else if (g_ibus.len >= 2U && g_ibus.win[1] != IBUS_COMMAND_CHANNELS)
            win_drop(1);
        else
            return;
    }
}

static bool win_frame_ok(void)
{
    uint16_t sum = 0xFFFFU;
    for (uint32_t i = 0; i < IBUS_FRAME_LEN - 2U; i++)
        sum = (uint16_t)(sum - g_ibus.win[i]);

    uint16_t rx = (uint16_t)g_ibus.win[IBUS_FRAME_LEN - 2U]
                | (uint16_t)((uint16_t)g_ibus.win[IBUS_FRAME_LEN - 1U] << 8);
    return sum == rx;
}

static void ibus_commit_frame(uint32_t now_ms)
{
    for (uint32_t ch = 0; ch < IBUS_MAX_CHANNELS; ch++)
    {
        uint32_t lo = 2U + ch * 2U;
        g_ibus.channel[ch] = (uint16_t)g_ibus.win[lo]
                           | (uint16_t)((uint16_t)g_ibus.win[lo + 1U] << 8);
    }
    g_ibus.last_frame_ms = now_ms;
    g_ibus.frame_count++;
}

static void ibus_feed(uint8_t v, uint32_t now_ms)
{
    g_ibus.win[g_ibus.len++] = v;
    win_align();

    while (g_ibus.len == IBUS_FRAME_LEN)
    {
        if (win_frame_ok())
        {
            ibus_commit_frame(now_ms);
            g_ibus.len = 0;
            return;
        }
        g_ibus.bad_checksum++;
        win_drop(1);        /* not a frame here: slide and look again */
        win_align();
    }
}

/* ============================================================================
 * PUBLIC API
 * ========================================================================== */

int ibus_update(void)
{
    if (!g_ibus.ready)
        return IBUS_ERR_NOT_READY;

    uint32_t now_ms        = (uint32_t)hal_time_ms();
    uint32_t frames_before = g_ibus.frame_count;

    for (uint32_t i = 0; i < IBUS_MAX_BYTES_PER_UPDATE; i++)
    {
        uint8_t byte;

        /* Non-blocking: expect the count of bytes read (0 = UART idle). */
        int n = hal_uart_read(g_ibus.port, &byte, 1, 0);

        if (n < 0)
            return IBUS_ERR_BUS;

        if (n == 0)
            break;   /* nothing more buffered right now */

        ibus_feed(byte, now_ms);
    }

    return (int)(g_ibus.frame_count - frames_before);
}

uint16_t ibus_read_channel(uint8_t channel)
{
    if (!g_ibus.ready || channel >= IBUS_MAX_CHANNELS)
        return 0;

    return g_ibus.channel[channel];
}

bool ibus_link_ok(uint32_t now_ms)
{
    if (!g_ibus.ready || g_ibus.frame_count == 0)
        return false;

    return (uint32_t)(now_ms - g_ibus.last_frame_ms) < IBUS_LINK_TIMEOUT_MS;
}

uint32_t ibus_last_frame_ms(void)
{
    return g_ibus.last_frame_ms;
}

uint32_t ibus_frame_count(void)
{
    return g_ibus.frame_count;
}

uint32_t ibus_bad_checksum_count(void)
{
    return g_ibus.bad_checksum;
}
