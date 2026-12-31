/***********************************************************************************
 * FILE ID         : events.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Flight events and errors: a small ring buffer
 *
 * Anything worth knowing later (arming, failsafes, sensor faults, loop
 * overruns, motor saturation, parameter saves...) is posted here with a
 * severity, a code and two numbers.  tune_link sends every new event to the
 * app and to the ESP32 logger at once, and can replay the last
 * EVENTS_RING_SIZE events to an app that connects later.  The text for each
 * code lives in the app (tools/tuner/tune_proto.py EVENT_TEXT), so the board
 * spends 14 bytes per event, not a string.
 *
 * events_post() never blocks and may be called from any main-loop code.
 ***********************************************************************************/
#ifndef LATTICE_EVENTS_H
#define LATTICE_EVENTS_H

#include <stdint.h>
#include <stdbool.h>

#define EVENTS_RING_SIZE    32U

typedef enum
{
    EV_INFO = 0,
    EV_NOTICE,
    EV_WARNING,
    EV_ERROR,
    EV_CRITICAL,
} ev_severity_t;

/* aux / value meaning per code - keep in step with tune_proto.py EVENT_TEXT */
typedef enum
{
    EV_BOOT = 1,            /* aux: protocol version, value: params loaded from flash (-1 none) */
    EV_SELFTEST_FAIL,       /* aux: fail mask (1 ESC, 2 IMU, 4 baro, 8 receiver)                */
    EV_STATE,               /* aux: new orchestrator state, value: 1 = compass off while armed  */
    EV_ARM_REFUSED,         /* aux: ev_arm_reason_t                                             */
    EV_RC_LOST,             /* aux: 0 not armed, 1 armed on the ground (disarmed),
                               2 flying (descending, see EV_FS_DESCENT);
                               value: ms since the last good frame, + silence,
                               - the receiver reported "no signal"                      */
    EV_RC_RESTORED,         /* aux: losses since power-up, value: length of this loss in ms
                               (from the last good frame), sign = cause as above            */
    EV_IMU_ERROR,           /* value: driver error code, aux: consecutive errors                */
    EV_IMU_FAILSAFE,        /* IMU lost: failsafe, motors stopped                               */
    EV_IMU_RECOVERED,
    EV_BARO_FAIL,           /* value: driver error code (posted once until it works)           */
    EV_ESC_FAIL,            /* aux: 1 disarm write failed                                       */
    EV_LOOP_OVERRUN,        /* value: longest tick us, aux: latest start us (max 1 per second)  */
    EV_TAKEOFF,             /* I-term released, value: throttle x1000                           */
    EV_LANDED,              /* throttle back at the bottom while armed                          */
    EV_MOTOR_SATURATION,    /* value: duration ms the mixer had to squeeze the corrections     */
    EV_PARAM_CHANGED,       /* aux: parameter id, value: new value (scaled decimal)             */
    EV_PARAMS_SAVED,        /* value: save sequence number                                      */
    EV_PARAMS_LOADED,       /* value: values loaded, aux: names skipped                         */
    EV_PARAMS_ERASED,
    EV_PARAMS_RESET,        /* back to firmware defaults (RAM)                                  */
    EV_LEVEL_CAL,           /* aux: 0 ok, 5 moved, 6 tilted, 8 aborted, or ev_level_refused_t   */
    EV_LINK_DROPS,          /* value: samples the link could not send (max 1 per 5 s)           */
    EV_GYRO_CAL,            /* aux: 1 if noisy (bias left at 0)                                 */
    EV_SAVE_FAILED,         /* value: flash error                                               */
    EV_SELFTEST_ITEM,       /* aux: check (1 ESC, 2 IMU, 3 baro, 4 receiver, 5 sticks, 6 motors),
                               value: 0 skipped, 1 pass, 2 warn, 3 FAIL                          */
    EV_ALTHOLD,             /* aux: 0 engaged, 1 disengaged, 2 aborted (baro fault);
                               value: altitude cm                                           */
    EV_FS_DESCENT,          /* aux: ev_fs_descent_t, value: altitude cm                         */
    EV_MOTOR_GUARD,         /* the hang guard cut the motors: disarmed and locked until the
                               arm switch goes off and on; value: ms without a motor write  */
    EV_BATTERY,             /* aux: battery_state_t, value: pack mV, 0 = unknown                */
} ev_code_t;

/* Descent after a lost radio link */
typedef enum
{
    EV_FS_START_BARO = 0,   /* descending by barometer                    */
    EV_FS_START_BLIND,      /* no barometer: slow throttle ramp           */
    EV_FS_BARO_STALE,       /* barometer lost on the way: ramp from here  */
    EV_FS_ATTITUDE_BACK,    /* link back: pilot has roll, pitch, yaw      */
    EV_FS_THROTTLE_BACK,    /* stick met the throttle: pilot has it all   */
    EV_FS_TOUCHDOWN,        /* the rest: disarmed, because ...            */
    EV_FS_TIME_LIMIT,
    EV_FS_TILT,
    EV_FS_SWITCH_OFF,
} ev_fs_descent_t;

typedef enum
{
    EV_ARM_NOT_DISARMED = 1,
    EV_ARM_THROTTLE_UP,
    EV_ARM_TILTED,
    EV_ARM_NO_IMU,
    EV_ARM_ESC,
    EV_ARM_OTHER,
    EV_ARM_NO_BARO,         /* 7, see ORCH_ARM_NEEDS_BARO                       */
    EV_ARM_UNSETTLED,       /* estimate over 3 deg from the accelerometer angle */
    EV_ARM_NOT_1G,          /* accelerometer not near 1 g                       */
    EV_ARM_GYRO_CAL,        /* gyro calibration failed: keep still and restart  */
    EV_ARM_BATTERY,         /* battery critical                                 */
} ev_arm_reason_t;

/* Level calibration not started; also the ACK status of LEVEL_CAL (tune_link.h) */
typedef enum
{
    EV_LEVEL_UNSETTLED = 12,
    EV_LEVEL_NOT_1G,
} ev_level_refused_t;

typedef struct
{
    uint32_t time_ms;       /* board uptime */
    uint16_t seq;           /* 1, 2, 3 ... since boot (wraps at 65535) */
    uint8_t  severity;
    uint8_t  code;
    uint16_t aux;
    int32_t  value;
} event_t;

void events_post(ev_severity_t severity, ev_code_t code, uint16_t aux, int32_t value);

/* Sequence number of the newest event (0 = none yet). */
uint16_t events_latest(void);

/* Event with this sequence number, if it is still in the ring. */
bool events_get(uint16_t seq, event_t *e);

#endif
