/***********************************************************************************
 * FILE ID         : mavlink_out.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : MAVLink v2 telemetry for Mission Planner: message builder
 *
 * SEND ONLY.  Nothing here receives; the two-way radio link is mav_link.c.
 *
 *   HEARTBEAT            1 Hz   quadrotor; see `vehicle` below
 *   SYS_STATUS           1 Hz   sensor health, loop load, battery (radio only)
 *   ATTITUDE            10 Hz   yaw = uncalibrated compass, 0 without one
 *                               (radio: 4 Hz)
 *   GLOBAL_POSITION_INT  2 Hz   only with a fresh, good 3D GPS fix
 *   STATUSTEXT           on every new event (events.h), at most 5 per second
 *   GPS_RAW_INT          1 Hz   radio only: fix type and satellites
 *   MISSION_CURRENT      1 Hz   radio only: mission progress
 *
 * TWO USERS, never both in one build (board.h):
 *   tune_link.c  wraps the packets for the ESP32.  View only, generic autopilot,
 *                `vehicle` is NULL.
 *   mav_link.c   sends them raw to the telemetry radio, as an ArduPilot copter,
 *                so mode names and mission upload work in Mission Planner.
 * They decide when there is room; a message that has to wait is not queued: the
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

/* What only the radio link shows.  Mode numbers are ArduCopter's: the ground
 * station turns them into names. */
typedef enum
{
    MAVLINK_MODE_STABILIZE = 0,
    MAVLINK_MODE_ALT_HOLD  = 2,
    MAVLINK_MODE_AUTO      = 3,
    MAVLINK_MODE_LOITER    = 5,
    MAVLINK_MODE_RTL       = 6,
    MAVLINK_MODE_LAND      = 9,
    MAVLINK_MODE_POSHOLD   = 16,
    MAVLINK_MODE_BRAKE     = 17,
} mavlink_mode_t;

typedef struct
{
    mavlink_mode_t mode;
    bool     battery_ok;        /* false: sent as "unknown"               */
    uint16_t battery_mv;
    int16_t  battery_ca;        /* 10 mA units, -1 = not measured         */
    int8_t   battery_pct;       /* 0..100, -1 = unknown                   */
    uint16_t mission_seq;       /* wire number: 0 = home, 1 = first item  */
    uint16_t mission_total;     /* items without home, 0xFFFF = none      */
    uint8_t  mission_state;     /* MAVLink MISSION_STATE                  */
    bool     heartbeat_only;    /* keep the link quiet: a transfer runs   */
} mavlink_out_vehicle_t;

typedef struct
{
    bool     starting;      /* self-test still running                     */
    bool     not_safe;      /* self-test failed, flight control not started */
    uint8_t  fail_mask;     /* TL_FAIL_* of the self-test                  */
    uint16_t tick_us_max;   /* longest control tick lately                 */
    const mavlink_out_vehicle_t *vehicle;   /* NULL: the view-only ESP32 link */
} mavlink_out_board_t;

/* A listener appeared: every message is due at once.  Events continue after
 * the last one sent (the first time: from the oldest still kept). */
void mavlink_out_start(void);

/* Send MISSION_CURRENT at the next chance (the current item changed). */
void mavlink_out_mission_now(void);

/* Build the most urgent message that is due.  Returns its length (at most
 * MAVLINK_OUT_MAX), or 0 when nothing is due.  Never blocks; one message per
 * call, so the cost of a loop pass stays small. */
uint32_t mavlink_out_next(uint32_t now_ms, const mavlink_out_board_t *board,
                          uint8_t out[MAVLINK_OUT_MAX]);

/* IEEE-754 single bits of m * 2^e, rounded to nearest even.  Values too small
 * for a normal float become 0.  Public for the host test. */
uint32_t mavlink_out_float_bits(int64_t m, int32_t e);

#endif
