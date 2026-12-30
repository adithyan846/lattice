#ifndef LATTICE_PPM_H
#define LATTICE_PPM_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_gpio.h"

/* ============================================================================
 * PPM RC RECEIVER (one wire, 8 channels), for the Recnaile REC BT-101
 *
 *      __    __    __         __                __
 *   __|  |__|  |__|  |_ ... _|  |______________|  |__
 *     |<-1->|<-2->|           8 >|<--- gap --->|
 *
 * The time from one rising edge to the next is one channel, about 1000..2000 us.
 * After the last channel comes a longer gap, and then channel 1 again.  Short
 * high pulses and short low pulses both work.
 *
 * PPM HAS NO CHECKSUM and no "no signal" message.  So a frame counts only when
 * EVERYTHING fits: a gap, exactly PPM_CHANNELS good widths, another gap, and no
 * noise pulse.  One fault and the whole frame is thrown away.
 *
 *   >>> A receiver that repeats its old values after the transmitter is gone
 *       looks perfectly healthy here.  See notes/agents/NOTE_rx.md. <<<
 * ========================================================================== */

#define PPM_CHANNELS            8U

/* A channel.  Real sticks give 900..2100; same limits as the iBUS driver. */
#define PPM_WIDTH_MIN_US        800U
#define PPM_WIDTH_MAX_US        2200U

/* The gap between frames.  Between PPM_WIDTH_MAX_US and PPM_GAP_MIN_US a time is
 * neither a channel nor a gap.  Longer than the maximum: the pulses stopped. */
#define PPM_GAP_MIN_US          3000U
#define PPM_GAP_MAX_US          20000U

/* Good frames in a row before the link is valid (about 0.1 s).  Again after
 * every loss. */
#define PPM_GOOD_FRAMES         5U

/* No good frame for this long: link lost.  Counted from the last pulse of the
 * last good frame.  The limit asked for is 500; 100 are left for a slow loop. */
#define PPM_LINK_TIMEOUT_MS     400U

/* Pulses younger than this at the moment of a loss: the wire is alive, the
 * frames are bad.  Older: silence. */
#define PPM_PULSES_ALIVE_MS     100U

#define PPM_OK                  0
#define PPM_ERR_NOT_READY      -1
#define PPM_ERR_INVALID        -2
#define PPM_ERR_CAPTURE        -3   /* interrupts misbehaved: receiver off */

typedef struct
{
    uint32_t width;         /* time too short for a channel                  */
    uint32_t gap;           /* between a channel and a gap, or too long      */
    uint32_t count;         /* not exactly PPM_CHANNELS channels             */
    uint32_t noise;         /* pulse too short, or pulses lost               */
} ppm_errors_t;

/* Start the capture on a pin.  PPM_OK or the negative HAL error. */
int ppm_init(hal_gpio_pin_t pin);

/* Decode what has arrived.  Never waits.  Call it often: every control tick.
 * Returns the number of new good frames, or PPM_ERR_*. */
int ppm_update(void);

/* Latest value in us, index 0 = first channel.  0: never received. */
uint16_t ppm_read_channel(uint8_t channel);

bool     ppm_link_ok(uint32_t now_ms);
uint32_t ppm_last_frame_ms(void);       /* last pulse of the last good frame */
uint32_t ppm_frame_count(void);         /* good frames */
uint32_t ppm_bad_count(void);           /* sum of the errors below */
void     ppm_get_errors(ppm_errors_t *out);
bool     ppm_pulses_alive(uint32_t now_ms);

/* The last times between two edges, newest last, for the board test.  Returns
 * how many (at most max). */
#define PPM_RAW                 12U
uint32_t ppm_raw_times(uint32_t *us, uint32_t max);

#endif /* LATTICE_PPM_H */
