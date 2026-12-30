#ifndef MODE_SWITCH_H
#define MODE_SWITCH_H

#include <stdbool.h>
#include <stdint.h>

#include "modes.h"

/* ============================================================================
 * MODE SWITCHES: receiver channels in, inputs of modes.c out
 *
 *   CH5  arm          off / on
 *   CH6  mode         STABILISE / ALT_HOLD / POS_HOLD
 *   CH7  MISSION      off / on
 *   CH8  RTL          off / on
 *
 * Priority: arm, RTL, MISSION, CH6.  Channels, directions and ranges are
 * settings.  No hardware, no floats, no waiting.
 *
 * RULES
 *   - A new position counts after 0.1 s without a break.  Only arm OFF acts at
 *     once: it stops the motors.
 *   - The request changes only when the pilot moves a switch.
 *   - MISSION and RTL are used up when the drone leaves that mode for another
 *     reason than a switch (failsafe, stick, command), when they are refused,
 *     and when the radio is lost.  Then the switch must go off and on again,
 *     and until then the lower switches work.
 *   - RTL switched off: CH6 decides.  CH7 still on is used up: no mission.
 *   - Arming needs CH6 in STABILISE, CH7 and CH8 off, all for 0.1 s.
 *
 * MOTOR TEST: the self test at start-up spins the motors when CH6 (AUX2) goes
 * above 1500.  It is over before this module runs.  But if STABILISE were above
 * 1500, going to STABILISE would start it: such settings are not accepted.
 * ========================================================================== */

#define MODE_SWITCH_CHANNELS        14U     /* in one iBUS frame               */
#define MODE_SWITCH_MS              100U
#define MODE_SWITCH_MOTOR_TEST_US   1500U   /* PF_RC_SWITCH_ON_US, preflight.c */

typedef struct
{
    uint8_t  channel;               /* 5 = CH5.  0: this switch does not exist */
    bool     reversed;              /* turn the values round 1500 first        */
    uint16_t low_max_us;            /* off / STABILISE: up to here             */
    uint16_t high_min_us;           /* on / POS_HOLD: from here                */
} mode_switch_cfg_t;                /* between them: no new position           */

typedef struct
{
    mode_switch_cfg_t arm, mode, mission, rtl;
    bool     mode_has_middle;       /* false: CH6 is STABILISE / POS_HOLD      */
    uint16_t middle_min_us;         /* ALT_HOLD                                */
    uint16_t middle_max_us;
    uint16_t min_us, max_us;        /* outside: not a switch, ignored          */
    uint8_t  motor_test_channel;    /* AUX2 = 6.  0: no such test              */
} mode_switch_config_t;

typedef enum
{
    MODE_SWITCH_OK = 0,
    MODE_SWITCH_LEFT_ON,            /* used up: switch it off                  */
    MODE_SWITCH_BAD_VALUE,          /* a channel is in none of its ranges      */
    MODE_SWITCH_BAD_CONFIG,         /* settings refused: no arming             */
} mode_switch_warning_t;

typedef struct
{
    bool     arm_switch;            /* -> modes_input_t.arm_switch             */
    flight_mode_t mode_switch;      /* -> modes_input_t.mode_switch            */
    bool     switches_ok;           /* -> modes_input_t.switches_ok            */
    mode_switch_warning_t warning;
} mode_switch_output_t;

typedef struct
{
    int8_t   pos;                   /* accepted: 0 low, 1 middle, 2 high       */
    int8_t   now;                   /* read now, -1: none                      */
    uint32_t ms;                    /* so long                                 */
} mode_switch_pos_t;

typedef struct
{
    mode_switch_config_t cfg;
    bool     cfg_ok;
    bool     started;
    uint32_t last_ms;
    mode_switch_pos_t arm, mode, mission, rtl;
    bool     mission_ready;         /* was off, so "on" is a new request       */
    bool     rtl_ready;
    uint8_t  moved;                 /* switches that moved, not acted on yet   */
    flight_mode_t request;
    flight_mode_t last_mode;
} mode_switch_t;

/* radio_channels = 6: only CH5 and CH6 (bench).  8 or more: all four. */
void mode_switch_default_config(mode_switch_config_t *cfg, uint8_t radio_channels);

/* false: the settings contradict each other.  Then it never allows arming. */
bool mode_switch_init(mode_switch_t *s, const mode_switch_config_t *cfg);

/* Every control tick, armed or not, just before modes_update().
 *   us      MODE_SWITCH_CHANNELS values, us[0] = CH1
 *   modes   what modes_update() gave on the last tick */
void mode_switch_update(mode_switch_t *s, const uint16_t *us, uint32_t now_ms, bool radio_ok,
                        bool armed, const modes_output_t *modes, mode_switch_output_t *out);

#endif
