/***********************************************************************************
 * FILE ID         : mavlink_out.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : MAVLink v2 telemetry for Mission Planner: message builder
 *
 * SEND ONLY.  There is no MAVLink receiver on the board, so nothing that
 * arrives as MAVLink can arm, move a motor or change a setting.
 *
 *   HEARTBEAT            1 Hz   quadrotor, generic autopilot
 *   SYS_STATUS           1 Hz   sensor health, loop load, battery (unknown without a sensor)
 *   ATTITUDE            10 Hz   yaw = uncalibrated compass, 0 without one
 *   GLOBAL_POSITION_INT  2 Hz   only with a fresh, good 3D GPS fix
 *   STATUSTEXT           on every new event (events.h), at most 5 per second
 *
 * This module only builds packets.  tune_link.c carries them to the ESP32 and
 * decides when there is room; a message that has to wait is not queued: the
 * next one is built from newer data.
 *
 * Integer code only: the float fields of ATTITUDE are written as IEEE-754 bit
 * patterns made from fixed point (soft-float is unreliable on THEJAS32).
 ***********************************************************************************/
#ifndef LATTICE_MAVLINK_OUT_H
#define LATTICE_MAVLINK_OUT_H

#include <stdint.h>
#include <stdbool.h>

/* Largest packet: 12 bytes of framing + STATUSTEXT with 50 characters (51).
 * It must fit in one tuner frame (64 bytes). */
#define MAVLINK_OUT_MAX     64U

typedef struct
{
    bool     starting;      /* self-test still running                     */
    bool     not_safe;      /* self-test failed, flight control not started */
    uint8_t  fail_mask;     /* TL_FAIL_* of the self-test                  */
    uint16_t tick_us_max;   /* longest control tick lately                 */
} mavlink_out_board_t;

/* A listener appeared: every message is due at once.  Events continue after
 * the last one sent (the first time: from the oldest still kept). */
void mavlink_out_start(void);

/* Build the most urgent message that is due.  Returns its length (at most
 * MAVLINK_OUT_MAX), or 0 when nothing is due.  Never blocks; one message per
 * call, so the cost of a loop pass stays small. */
uint32_t mavlink_out_next(uint32_t now_ms, const mavlink_out_board_t *board,
                          uint8_t out[MAVLINK_OUT_MAX]);

/* IEEE-754 single bits of m * 2^e, rounded to nearest even.  Values too small
 * for a normal float become 0.  Public for the host test. */
uint32_t mavlink_out_float_bits(int64_t m, int32_t e);

#endif
