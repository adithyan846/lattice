#ifndef LATTICE_IBUS_H
#define LATTICE_IBUS_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_uart.h"

/* ============================================================================
 * FLYSKY iBUS RC RECEIVER
 *
 * Serial (half-duplex UART, 115200 8N1) protocol used by FlySky AFHDS-2A
 * receivers in "i-BUS / servo" mode.  This is a C port of the Arduino IBusBM
 * library, with the Arduino Stream (Serial1) replaced by the Lattice HAL UART.
 *
 * Reference sketch this driver replaces:
 *
 *     IBusBM IBus;
 *     IBus.begin(Serial1);                 ->  ibus_init(HAL_UART_1)
 *     rc[i] = IBus.readChannel(i);         ->  ibus_read_channel(i)
 *
 * FRAME FORMAT (one servo frame, 32 bytes, little-endian):
 *
 *     byte  0      : 0x20   length  (= 32, the whole frame)
 *     byte  1      : 0x40   command (servo / channel data)
 *     byte  2..29  : 14 channels x 2 bytes, each ~1000..2000 (us)
 *     byte 30..31  : checksum = 0xFFFF - sum(byte[0..29])
 *
 * The receiver streams one frame about every 7 ms.  The parser resynchronises
 * from any byte offset by scanning for the length byte and validating the
 * checksum; a silence longer than IBUS_RESYNC_GAP_MS (the link has stopped)
 * clears a partial frame so a returning stream re-locks from a clean state.
 *
 *   >>> VERIFY STICK -> CHANNEL MAPPING AND DIRECTIONS WITH PROPS OFF <<<
 * ========================================================================== */

#define IBUS_FRAME_LEN          0x20U   /* 32 bytes, value of the length byte  */
#define IBUS_COMMAND_CHANNELS   0x40U   /* command byte for a servo frame      */
#define IBUS_OVERHEAD           3U      /* length byte + 2 checksum bytes      */
#define IBUS_MAX_CHANNELS       14U     /* channels carried in one frame       */
#define IBUS_BUFFER_LEN         (IBUS_FRAME_LEN - IBUS_OVERHEAD)  /* 29 bytes   */

/* Typical servo pulse range reported per channel. */
#define IBUS_US_MIN             1000U
#define IBUS_US_MID             1500U
#define IBUS_US_MAX             2000U

/* Silence (ms) after which a partial frame is discarded and the parser
 * restarts scanning.  Must be well above the ~7 ms inter-frame spacing so a
 * healthy stream is never interrupted; this only fires when the link stalls. */
#define IBUS_RESYNC_GAP_MS      100U

/* Link is considered lost if no valid frame arrives within this window. */
#define IBUS_LINK_TIMEOUT_MS    500U

/* Bound the work done per ibus_update() so a flooded UART cannot stall the
 * caller's control loop.  64 bytes is two whole frames. */
#define IBUS_MAX_BYTES_PER_UPDATE   64U

/* ----------------------------------------------------------------------------
 * ERROR CODES.  All functions return 0 / IBUS_OK on success or a negative code.
 * -------------------------------------------------------------------------- */
#define IBUS_OK                 0
#define IBUS_ERR_NOT_READY     -1   /* update/read before a good ibus_init()   */
#define IBUS_ERR_INVALID       -2   /* bad channel index / NULL pointer        */
#define IBUS_ERR_BUS           -3   /* HAL UART returned an error              */

/* ----------------------------------------------------------------------------
 * Conventional FlySky stick layout (AETR), matching the reference sketch.
 * These are channel *indices* (0-based) into ibus_read_channel().
 * -------------------------------------------------------------------------- */
typedef enum
{
    IBUS_CH_ROLL     = 0,   /* CH1 - aileron   */
    IBUS_CH_PITCH    = 1,   /* CH2 - elevator  */
    IBUS_CH_THROTTLE = 2,   /* CH3 - throttle  */
    IBUS_CH_YAW      = 3,   /* CH4 - rudder    */
    IBUS_CH_AUX1     = 4,   /* CH5             */
    IBUS_CH_AUX2     = 5,   /* CH6             */
} ibus_channel_t;

/*
 * Bind the driver to a HAL UART port (115200 8N1).  The port must be free for
 * receive; on hardware this is a UART other than the console (e.g. HAL_UART_1).
 *
 * Returns IBUS_OK, or the negative HAL error from hal_uart_init().  A failure
 * here is non-fatal to the caller: ibus_update()/ibus_read_channel() stay safe
 * and simply report no link.
 *
 * NOTE (platform): ibus_update() reads with a zero timeout and expects
 * hal_uart_read() to be NON-BLOCKING and to return the number of bytes read
 * (0 when the UART is idle).  Both the SITL HAL and the THEJAS32 UART HAL
 * (platform/thejas32/uart.c, UART0/1/2) implement this contract.  Wire the
 * receiver's signal line to the chosen UART's RX header pin.
 */
int ibus_init(hal_uart_t port);

/*
 * Drain whatever the UART has buffered and advance the frame parser.  Call it
 * often (every control tick is fine); it never blocks waiting for bytes.
 *
 * Returns the number of complete, checksum-valid channel frames decoded during
 * this call (0 is normal between frames), or a negative IBUS_ERR_* code.
 */
int ibus_update(void);

/* Latest value (microseconds) for one channel, or 0 if never received.
 * Out-of-range indices return 0. */
uint16_t ibus_read_channel(uint8_t channel);

/* true once at least one valid frame has arrived and the last one was seen
 * within IBUS_LINK_TIMEOUT_MS.  Pass the current time in ms (hal_time_ms()). */
bool ibus_link_ok(uint32_t now_ms);

/* Timestamp (ms) of the last valid frame, and total valid frame count. */
uint32_t ibus_last_frame_ms(void);
uint32_t ibus_frame_count(void);

#endif /* LATTICE_IBUS_H */
