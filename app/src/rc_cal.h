/***********************************************************************************
 * FILE ID         : rc_cal.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Receiver calibration: which channel each stick is on, its
 *                   end points, its centre and its direction
 *
 * devices/ibus gives the raw channel values.  rc_cal_read() turns them into
 * what the rest of the firmware expects for every transmitter:
 *     1000 = left / back / throttle down / yaw left
 *     1500 = centre
 *     2000 = right / forward / throttle up / yaw right
 * Without a calibration (defaults: channels 1-4, 1000/1500/2000, not reversed)
 * the values pass through unchanged, clamped to 1000..2000.
 *
 * The numbers are parameters (RC_ROLL_MIN ... in params.c), so they are saved
 * in the board's flash.  Lattice GCS measures them (RCCAL in gcs_link.h).
 *
 * Only channels 1-4 can carry sticks: devices/ibus looks for the receiver's
 * failsafe marks on those four.  The switches stay on channels 5 and 6.
 ***********************************************************************************/
#ifndef LATTICE_RC_CAL_H
#define LATTICE_RC_CAL_H

#include <stdint.h>
#include <stdbool.h>

/* Same order as IBUS_CH_ROLL..IBUS_CH_YAW */
typedef enum
{
    RC_AXIS_ROLL = 0,
    RC_AXIS_PITCH,
    RC_AXIS_THROTTLE,
    RC_AXIS_YAW,
    RC_AXIS_COUNT
} rc_axis_t;

typedef struct
{
    uint8_t  ch;            /* receiver channel, 1..4 */
    uint8_t  rev;           /* 1 = the raw value falls towards right / forward / up */
    uint16_t min;           /* lowest raw value, us  */
    uint16_t mid;           /* raw value with the stick released (not throttle) */
    uint16_t max;           /* highest raw value, us */
} rc_cal_axis_t;

/* Accepted raw values.  A stick outside these is a transmitter set-up fault
 * (end points, trims, sub-trim) to fix there, not to calibrate away. */
#define RC_CAL_MIN_LO       800
#define RC_CAL_MIN_HI       1300
#define RC_CAL_MID_LO       1300
#define RC_CAL_MID_HI       1700
#define RC_CAL_MAX_LO       1700
#define RC_CAL_MAX_HI       2200
#define RC_CAL_HALF_SPAN    200     /* least travel on each side of the centre */

/* Calibration mode ends by itself this long after the last rc_cal_begin(). */
#define RC_CAL_TIMEOUT_MS   3000U

void rc_cal_defaults(void);

void rc_cal_get(rc_axis_t axis, rc_cal_axis_t *c);
void rc_cal_set(rc_axis_t axis, const rc_cal_axis_t *c);

/* NULL if the four axes make a usable calibration, else what is wrong. */
const char *rc_cal_check(const rc_cal_axis_t c[RC_AXIS_COUNT]);

/* The calibration in use passes rc_cal_check().  If not (damaged or hand-made
 * parameters) arming is refused and rc_cal_read() falls back to raw values. */
bool rc_cal_valid(void);

/* Raw -> calibrated.  0 (never received) stays 0. */
uint16_t rc_cal_apply(const rc_cal_axis_t *c, rc_axis_t axis, uint16_t raw);

/* Newest calibrated value of a stick, 1000..2000, or 0 if never received. */
uint16_t rc_cal_read(rc_axis_t axis);

/* Calibration mode: the pilot moves the sticks to be measured, so the flight
 * code must ignore them and must not arm.  begin() also keeps it alive. */
void rc_cal_begin(uint32_t now_ms);
void rc_cal_end(void);
bool rc_cal_active(uint32_t now_ms);

#endif
