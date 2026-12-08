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
 * Parser state machine (identical in spirit to IBusBM::loop):
 *
 *     LENGTH  -> scan for the 0x20 length byte, seed the checksum
 *     DATA    -> collect command + 28 channel bytes, subtract from checksum
 *     CHKSUML -> low  byte of the frame checksum
 *     CHKSUMH -> high byte; if it matches, publish the 14 channels
 *
 * Resynchronisation is protocol based: a byte that is not the length byte is
 * simply skipped while staying in LENGTH, and after a checksum the parser
 * returns to LENGTH so the very next frame is decoded without waiting for a
 * gap.  A silence longer than IBUS_RESYNC_GAP_MS (the link has stopped) clears
 * a partial frame so a late stream re-locks from a clean state.  Every byte is
 * timestamped as it is consumed, not once per ibus_update() call.
 ***********************************************************************************/

#include "ibus.h"

#include "hal_timer.h"      /* hal_time_ms() */

#include <stddef.h>
#include <string.h>

/* ============================================================================
 * PARSER STATE
 * ========================================================================== */

typedef enum
{
    IBUS_STATE_LENGTH = 0,
    IBUS_STATE_DATA,
    IBUS_STATE_CHKSUML,
    IBUS_STATE_CHKSUMH,
} ibus_state_t;

typedef struct
{
    bool          ready;
    hal_uart_t    port;

    ibus_state_t  state;
    uint8_t       buffer[IBUS_BUFFER_LEN];  /* command + channel bytes        */
    uint32_t      index;                    /* write cursor into buffer       */
    uint32_t      expect;                   /* bytes expected in GET_DATA      */
    uint16_t      checksum;                 /* running 0xFFFF - sum            */
    uint16_t      chksum_lo;                /* captured low checksum byte      */

    uint32_t      last_byte_ms;             /* for the inter-frame gap resync  */

    uint16_t      channel[IBUS_MAX_CHANNELS];
    uint32_t      last_frame_ms;
    uint32_t      frame_count;
} ibus_t;

static ibus_t g_ibus;

/* ============================================================================
 * LIFECYCLE
 * ========================================================================== */

int ibus_init(hal_uart_t port)
{
    memset(&g_ibus, 0, sizeof(g_ibus));

    g_ibus.port  = port;
    g_ibus.state = IBUS_STATE_LENGTH;    /* scan for the first length byte */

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

/* A full, checksum-valid frame sits in g_ibus.buffer[0..IBUS_BUFFER_LEN-1]:
 *     buffer[0]      = command byte (0x40 for channel data)
 *     buffer[1..28]  = 14 channels, little-endian
 */
static void ibus_commit_frame(uint32_t now_ms)
{
    if (g_ibus.buffer[0] != IBUS_COMMAND_CHANNELS)
        return;   /* sensor-discovery / telemetry command: not handled here */

    for (uint32_t ch = 0; ch < IBUS_MAX_CHANNELS; ch++)
    {
        uint32_t lo = 1U + ch * 2U;
        uint16_t value = (uint16_t)g_ibus.buffer[lo]
                       | (uint16_t)((uint16_t)g_ibus.buffer[lo + 1U] << 8);

        g_ibus.channel[ch] = value;
    }

    g_ibus.last_frame_ms = now_ms;
    g_ibus.frame_count++;
}

/* Feed one received byte through the state machine. */
static void ibus_feed(uint8_t v)
{
    /* Timestamp each byte as it is consumed so the gap check reflects the real
     * byte spacing instead of one coarse value per ibus_update() call. */
    uint32_t now_ms = (uint32_t)hal_time_ms();

    /* A real silence means the link stopped or we lost sync; clear any partial
     * frame and start scanning for the next length byte. */
    if (g_ibus.last_byte_ms != 0U &&
        (uint32_t)(now_ms - g_ibus.last_byte_ms) >= IBUS_RESYNC_GAP_MS)
        g_ibus.state = IBUS_STATE_LENGTH;

    g_ibus.last_byte_ms = now_ms;

    switch (g_ibus.state)
    {
    case IBUS_STATE_LENGTH:
        /* Stay here until the length byte appears; anything else is skipped.
         * This re-locks the parser from any byte offset in the stream. */
        if (v == IBUS_FRAME_LEN)
        {
            g_ibus.index    = 0;
            g_ibus.expect   = IBUS_BUFFER_LEN;          /* 29 bytes to follow */
            g_ibus.checksum = (uint16_t)(0xFFFFU - v);  /* seed with length   */
            g_ibus.state    = IBUS_STATE_DATA;
        }
        break;

    case IBUS_STATE_DATA:
        g_ibus.buffer[g_ibus.index++] = v;
        g_ibus.checksum = (uint16_t)(g_ibus.checksum - v);

        if (g_ibus.index >= g_ibus.expect)
            g_ibus.state = IBUS_STATE_CHKSUML;
        break;

    case IBUS_STATE_CHKSUML:
        g_ibus.chksum_lo = v;
        g_ibus.state     = IBUS_STATE_CHKSUMH;
        break;

    case IBUS_STATE_CHKSUMH:
    {
        uint16_t received = (uint16_t)(((uint16_t)v << 8) | g_ibus.chksum_lo);

        if (received == g_ibus.checksum)
            ibus_commit_frame(now_ms);

        /* Go straight back to scanning: the next length byte normally follows
         * immediately, so no inter-frame gap is needed to stay in sync. */
        g_ibus.state = IBUS_STATE_LENGTH;
        break;
    }

    default:
        g_ibus.state = IBUS_STATE_LENGTH;
        break;
    }
}

/* ============================================================================
 * PUBLIC API
 * ========================================================================== */

int ibus_update(void)
{
    if (!g_ibus.ready)
        return IBUS_ERR_NOT_READY;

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

        ibus_feed(byte);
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
