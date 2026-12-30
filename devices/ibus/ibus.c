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
    bool          have_good;      /* a live frame has arrived since init */
    bool          failsafe;       /* the newest frame was a failsafe frame */
    bool          no_signal;      /* ... and they lasted IBUS_NO_SIGNAL_MS */
    uint32_t      failsafe_since_ms;
    uint32_t      failsafe_frames;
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

/*
 * iBUS channel values are 12 bits (0..4095).  The top 4 bits of each 16-bit
 * word are NOT part of the value: some receivers use them for extra channels,
 * and the FlySky FS-iA6B sets them in the frames it sends while in FAILSAFE.
 * Seen on hardware (transmitter switched off, failsafe set on the FS-i6):
 *     raw 0xC5DB 0xB5DD 0x23E8 0xC5DC 0xF3E8 0x8414
 *     low 12 bits = 1499 1501 1000 1500 1000 1044  (the failsafe values)
 * Used unmasked, throttle read 9192 (= full) and AUX1 62440 (= armed), so a
 * lost signal drove the motors to full power.  Values are masked to 12 bits,
 * and top bits on any stick channel (1..4) mark the frame as failsafe.
 * Normal frames from the FS-iA6B never set them (every channel < 4096).
 *
 * Failsafe frames must keep coming for IBUS_NO_SIGNAL_MS before the link is
 * reported as lost.  Until then NOTHING in them is used, not even AUX1: the
 * receiver fills in its own preset there (1000 = disarm above), not the
 * pilot's switch.  A real switch-off arrives in a good frame and is used at
 * once.  After that time the masked presets are stored, as before.
 */
#define IBUS_VALUE_MASK         0x0FFFU
#define IBUS_FLAG_MASK          0xF000U
#define IBUS_STICK_CHANNELS     4U
#define IBUS_PLAUSIBLE_MIN_US   800U
#define IBUS_PLAUSIBLE_MAX_US   2200U

static void ibus_commit_frame(uint32_t now_ms)
{
    bool failsafe = false;
    uint16_t channel[IBUS_MAX_CHANNELS];

    for (uint32_t ch = 0; ch < IBUS_MAX_CHANNELS; ch++)
    {
        uint32_t lo = 2U + ch * 2U;
        uint16_t raw = (uint16_t)g_ibus.win[lo]
                     | (uint16_t)((uint16_t)g_ibus.win[lo + 1U] << 8);

        uint16_t value = (uint16_t)(raw & IBUS_VALUE_MASK);

        /* Stick channels: flag bits set, or a value no real stick can
         * produce, means this is not live pilot input. */
        if (ch < IBUS_STICK_CHANNELS &&
            ((raw & IBUS_FLAG_MASK) != 0U ||
             value < IBUS_PLAUSIBLE_MIN_US || value > IBUS_PLAUSIBLE_MAX_US))
            failsafe = true;

        channel[ch] = value;
    }

    g_ibus.frame_count++;
    if (failsafe)
    {
        g_ibus.failsafe_frames++;
        if (!g_ibus.failsafe)
            g_ibus.failsafe_since_ms = now_ms;
        g_ibus.failsafe = true;

        /* Nothing to hold on to: no good frame yet, or the last is too old. */
        if (!g_ibus.have_good ||
            (uint32_t)(now_ms - g_ibus.last_frame_ms) >= IBUS_LINK_TIMEOUT_MS ||
            (uint32_t)(now_ms - g_ibus.failsafe_since_ms) >= IBUS_NO_SIGNAL_MS)
            g_ibus.no_signal = true;

        if (!g_ibus.no_signal)
            return;             /* hold the last good values */
    }
    else
    {
        g_ibus.have_good = true;
        g_ibus.failsafe = false;
        g_ibus.no_signal = false;
        g_ibus.last_frame_ms = now_ms;
    }
    memcpy(g_ibus.channel, channel, sizeof(channel));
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
    if (!g_ibus.ready || !g_ibus.have_good || g_ibus.no_signal)
        return false;           /* receiver says: no transmitter signal */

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

bool ibus_in_failsafe(void)
{
    return g_ibus.failsafe;
}

bool ibus_no_signal(void)
{
    return g_ibus.no_signal;
}

uint32_t ibus_failsafe_frame_count(void)
{
    return g_ibus.failsafe_frames;
}

uint32_t ibus_bad_checksum_count(void)
{
    return g_ibus.bad_checksum;
}
