#ifndef LATTICE_RC_INPUT_H
#define LATTICE_RC_INPUT_H

#include <stdint.h>
#include <stdbool.h>

/*
 * RECEIVER INTERFACE
 *
 * The flight code reads the pilot only through these functions and does not know
 * which receiver is connected.  Chosen when the firmware is built:
 *   make             FlySky iBUS on UART1        (devices/ibus)
 *   make RC=ppm      PPM on GPIO3, GPS on UART1  (devices/ppm)
 * Channel order and directions: rc_config.h.
 */

/* By function, not by the receiver's order. */
typedef enum
{
    RC_CH_ROLL = 0,
    RC_CH_PITCH,
    RC_CH_THROTTLE,
    RC_CH_YAW,
    RC_CH_ARM,          /* CH5: arm / kill switch                            */
    RC_CH_MODE,         /* CH6: today altitude hold, and the motor test      */
    RC_CH_MISSION,      /* CH7: passed on; nothing in this branch acts on it */
    RC_CH_RTL,          /* CH8: the same                                     */
    RC_CHANNELS
} rc_channel_t;

#define RC_US_MIN               1000U
#define RC_US_MID               1500U
#define RC_US_MAX               2000U

/* 0, or a negative error: then there is no receiver, the rest stays safe to
 * call and the link is never ok. */
int rc_input_init(void);

/* Decode what has arrived.  Never waits.  Every control tick.  Returns the
 * number of new frames, or < 0 on error. */
int rc_input_update(void);

/* Latest value in us, order and direction already applied.  0: never received,
 * or no such channel. */
uint16_t rc_input_channel(uint8_t channel);

/* The link is good and the values may be used. */
bool rc_input_link_ok(uint32_t now_ms);

/* Cause of a loss.  true: the receiver is still sending, but nothing usable
 * (iBUS: its "no signal" messages; PPM: pulses that make no valid frame).
 * false: silence. */
bool rc_input_no_signal(uint32_t now_ms);

uint32_t rc_input_last_frame_ms(void);      /* last good frame               */
uint32_t rc_input_frame_count(void);        /* messages decoded              */
uint32_t rc_input_no_signal_count(void);    /* "no signal" messages; PPM: 0  */
uint32_t rc_input_bad_count(void);          /* damaged                       */

const char *rc_input_name(void);            /* receiver and port             */
const char *rc_input_wiring_hint(void);     /* what to check, for the console */

#endif
