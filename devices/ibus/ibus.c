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
 *     GET_LENGTH  -> validate the 0x20 length byte, seed the checksum
 *     GET_DATA    -> collect command + 28 channel bytes, subtract from checksum
 *     GET_CHKSUML -> low  byte of the frame checksum
 *     GET_CHKSUMH -> high byte; if it matches, publish the 14 channels
 *     DISCARD     -> ignore the rest until the next inter-frame gap resyncs us
 *
 * A gap longer than IBUS_FRAME_GAP_MS between bytes forces the state back to
 * GET_LENGTH, which is how we lock onto the first byte of a frame.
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
    IBUS_STATE_DISCARD,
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
    g_ibus.state = IBUS_STATE_DISCARD;   /* wait for a gap before trusting a frame */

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
static void ibus_feed(uint8_t v, uint32_t now_ms)
{
    /* Any silence longer than one frame gap means the next byte starts a
     * frame; snap back to the length state regardless of where we were. */
    if ((uint32_t)(now_ms - g_ibus.last_byte_ms) >= IBUS_FRAME_GAP_MS)
        g_ibus.state = IBUS_STATE_LENGTH;

    g_ibus.last_byte_ms = now_ms;

    switch (g_ibus.state)
    {
    case IBUS_STATE_LENGTH:
        if (v == IBUS_FRAME_LEN)
        {
            g_ibus.index    = 0;
            g_ibus.expect   = IBUS_BUFFER_LEN;          /* 29 bytes to follow */
            g_ibus.checksum = (uint16_t)(0xFFFFU - v);  /* seed with length   */
            g_ibus.state    = IBUS_STATE_DATA;
        }
        else
        {
            g_ibus.state = IBUS_STATE_DISCARD;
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

        g_ibus.state = IBUS_STATE_DISCARD;  /* gap will resync the next frame */
        break;
    }

    case IBUS_STATE_DISCARD:
    default:
        /* Drop bytes until the inter-frame gap re-arms GET_LENGTH. */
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
