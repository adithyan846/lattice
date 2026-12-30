#ifndef MODES_H
#define MODES_H

#include <stdbool.h>
#include <stdint.h>

#include "fix16.h"

/* ============================================================================
 * FLIGHT MODES: one place that decides who flies the drone
 *
 * This module only decides.  It does not fly: alt_hold, nav and fs_descent do.
 * Plain flags in, one mode out.  No hardware, no floats, no waiting.
 *
 *   STABILISE         pilot, angle mode.          needs the radio
 *   ALT_HOLD          pilot, height is kept.      + altitude
 *   POS_HOLD          stays at a place.           + position, heading
 *   MISSION           flies the waypoints.        + mission, home
 *   RTL               flies home and lands.       all but radio and mission
 *   LAND              goes down here.             needs altitude; drifts
 *                                                 without position or heading
 *   FAILSAFE_DESCENT  last way down, level.       needs nothing
 *
 * RULES (full table in notes/agents/NOTE_modes.md)
 *   - A mode starts only if everything it needs is valid at that moment.
 *   - By itself the mode only falls back, never forward.  To get a mode back,
 *     the pilot flips the switch again, or a new command comes.  This is also
 *     why a flickering sensor cannot switch it back and forth.
 *   - The pilot takes over with the switch to STABILISE, or with a stick.  Half
 *     a second after a lost radio returns, not at once: it must be stable.
 *   - Arm switch off (radio working): stop_motors, in every mode, at once.
 *   - Taking over must not make the throttle jump.  That is the job of the
 *     caller: see the connection steps in the note.
 * ========================================================================== */

typedef enum
{
    MODE_STABILISE = 0,
    MODE_ALT_HOLD,
    MODE_POS_HOLD,
    MODE_MISSION,
    MODE_RTL,
    MODE_LAND,
    MODE_FAILSAFE_DESCENT,
    MODE_COUNT
} flight_mode_t;

/* Why this mode, or why stop_motors. */
typedef enum
{
    MODE_WHY_DISARMED = 0,          /* waiting on the ground                 */
    MODE_WHY_PILOT_SWITCH,
    MODE_WHY_PILOT_STICKS,          /* moved a stick in an automatic mode    */
    MODE_WHY_RADIO_LOST,
    MODE_WHY_ALTITUDE_LOST,
    MODE_WHY_POSITION_LOST,
    MODE_WHY_HEADING_LOST,
    MODE_WHY_HOME_LOST,
    MODE_WHY_MISSION_LOST,
    MODE_WHY_ABORT,
    MODE_WHY_LAND_COMMAND,
    MODE_WHY_RTL_COMMAND,
    MODE_WHY_NAV_FAILED,            /* nav refused, or gave up               */
    MODE_WHY_BATTERY,               /* only with battery_action              */
    MODE_WHY_UNSTABLE,              /* only with unstable_action             */
    MODE_WHY_ARM_SWITCH,            /* stop_motors                           */
    MODE_WHY_LANDED,                /* stop_motors                           */
} mode_reason_t;

/* The most important one is reported.  A warning never changes the flight. */
typedef enum
{
    MODE_WARN_NONE = 0,
    MODE_WARN_BATTERY_UNKNOWN,
    MODE_WARN_SWITCH_IGNORED,       /* not in STABILISE since before arming, */
                                    /* or after a fallback: flip it again    */
    MODE_WARN_BATTERY_LOW,
    MODE_WARN_DRIFTING,             /* coming down without position          */
    MODE_WARN_TAKE_OVER,            /* radio is back: move a stick           */
    MODE_WARN_CENTRE_STICKS,        /* the request waits for that            */
    MODE_WARN_REFUSED,              /* see `missing`                         */
    MODE_WARN_BATTERY_CRITICAL,
    MODE_WARN_UNSTABLE,
    MODE_WARN_RADIO_LOST,
} mode_warning_t;

typedef enum
{
    MODE_ARM_OK = 0,
    MODE_ARM_RADIO,                 /* not up for 0.5 s                      */
    MODE_ARM_THROTTLE,
    MODE_ARM_TILT,
    MODE_ARM_BATTERY,               /* critical                              */
    MODE_ARM_COMMAND,               /* abort, land or RTL is still asserted  */
    MODE_ARM_SWITCHES,              /* a mode switch is not in its start position */
} mode_arm_t;

/* Bits of `missing` */
#define MODE_NEEDS_RADIO     0x01U
#define MODE_NEEDS_ALTITUDE  0x02U
#define MODE_NEEDS_POSITION  0x04U
#define MODE_NEEDS_HEADING   0x08U
#define MODE_NEEDS_HOME      0x10U
#define MODE_NEEDS_MISSION   0x20U
#define MODE_NEEDS_FLYING    0x40U
#define MODE_NEEDS_CENTRED   0x80U

typedef enum                        /* same order as battery_state_t         */
{
    MODE_BATT_UNKNOWN = 0,
    MODE_BATT_OK,
    MODE_BATT_LOW,
    MODE_BATT_CRITICAL,
} mode_battery_t;

/* Every *_ok must already include an age limit: old data is not ok. */
typedef struct
{
    uint32_t now_ms;
    bool     armed;                 /* the motors are enabled now            */

    bool     radio_ok;
    bool     arm_switch;            /* used only while radio_ok              */
    flight_mode_t mode_switch;      /* STABILISE .. RTL, others ignored      */
    bool     switches_ok;           /* all in the start position; to arm     */
    fix16_t  stick_roll_deg;
    fix16_t  stick_pitch_deg;
    fix16_t  stick_throttle;        /* 0..1                                  */

    bool     altitude_ok;           /* barometer                             */
    bool     position_ok;
    bool     heading_ok;
    bool     home_ok;               /* stored at arming                      */
    bool     mission_ok;            /* loaded and checked                    */
    bool     nav_failed;            /* nav refuses the active mode, or gave  */
                                    /* it up (too slow, too far)             */
    bool     on_ground;             /* never from the throttle stick alone   */
    fix16_t  roll_deg;
    fix16_t  pitch_deg;
    mode_battery_t battery;

    bool     cmd_abort;             /* a command acts when it becomes true   */
    bool     cmd_land;
    bool     cmd_rtl;
} modes_input_t;

typedef struct
{
    flight_mode_t  mode;
    mode_reason_t  reason;
    mode_warning_t warning;
    uint8_t        missing;         /* why the last request was refused      */
    mode_arm_t     arm;             /* MODE_ARM_OK = arming allowed.  Always */
                                    /* OK while armed: it never disarms      */
    bool           stop_motors;     /* disarm now                            */
    bool           switch_open;     /* mode_switch asks for something that   */
                                    /* is neither started nor refused yet    */
} modes_output_t;

/* Both are OFF after modes_default_config(). */
typedef struct
{
    bool battery_action;            /* CRITICAL: RTL, else LAND; once        */
    bool unstable_action;           /* tilt > 45 deg for 0.5 s while nav     */
                                    /* flies: take the position loop away    */
} modes_config_t;

typedef struct
{
    modes_config_t cfg;
    modes_output_t out;
    bool     started;
    uint32_t last_ms;

    /* How long, in ms.  They stop at MODES_TIME_MAX, so nothing wraps. */
    uint32_t radio_ms, ground_ms, tilt_ms;
    uint32_t mode_ms;               /* in this mode                          */
    uint32_t switch_ms;             /* switch at switch_new                  */
    uint32_t refused_ms;

    flight_mode_t switch_ref;       /* last position that was acted on       */
    flight_mode_t switch_new;
    bool     switch_waits;          /* switch_ref is asked for, not active   */
    bool     rtl_off;               /* ... because RTL was switched off      */
    fix16_t  throttle_ref;          /* stick when this mode began            */
    uint8_t  cmd_seen, cmd_waits;
    bool     away;                  /* radio was lost, no pilot action since */
    bool     battery_done;
} modes_t;

#define MODES_TIME_MAX      10000U
#define MODES_RADIO_MS      500U    /* a returned radio must be stable       */
#define MODES_GROUND_MS     1000U   /* on_ground without a break             */
#define MODES_SWITCH_MS     100U    /* a 3-position switch passes the middle */
#define MODES_NAV_MS        200U    /* nav works every 10 ms, and may retry  */
#define MODES_TILT_MS       500U
#define MODES_REFUSED_MS    3000U   /* how long that warning stays           */

void modes_default_config(modes_config_t *cfg);
void modes_init(modes_t *m, const modes_config_t *cfg);

/* Every control tick, armed or not. */
void modes_update(modes_t *m, const modes_input_t *in, modes_output_t *out);

#endif
