#ifndef NAV_H
#define NAV_H

#include <stdbool.h>
#include <stdint.h>

#include "fix16.h"
#include "fs_descent.h"
#include "pos_est.h"

/* ============================================================================
 * NAVIGATION: position hold, waypoint mission, return to launch, landing
 *
 *   position error -> speed target -> speed error -> lean angle (max 15 deg)
 *   height error   -> climb target -> climb error -> throttle
 *
 * Position and speed come from pos_est, the heading and the barometer height
 * from the caller.  The result is a roll and a pitch setpoint for the angle
 * loop and a throttle.  YAW ALWAYS STAYS WITH THE PILOT.
 *
 * SAFETY RULES
 *   - Roll or pitch stick beyond 3 deg, or throttle stick moved by 10%: the
 *     pilot takes over at once (NAV_RELEASE).  Roll and pitch follow the stick
 *     from that call on.  The throttle follows as soon as the stick meets the
 *     throttle in use, so there is no jump; moving the stick away from it
 *     instead brings the throttle to the stick at 0.5 per second.
 *     Navigation never comes back by itself.
 *   - GPS older than 1 s, heading older than 0.2 s or height older than 0.5 s
 *     is not used.  What happens is in the table in nav.c (check_inputs).
 *     It is reported in nav_output_t.fault.
 *     Turning the mode switch is a takeover too.
 *   - Radio lost in hold, mission or the pilot's altitude hold: level for 1 s,
 *     then RTL, or down here if position, heading, height or home is missing.
 *     A returning radio changes nothing until the pilot moves something.
 *   - RTL has a time limit and a largest distance: see nav_config_t.
 *   - The arm switch stays the kill switch.  This module never arms.
 *
 * No floats, no hardware access, no waiting.  Not connected to the flight
 * build: see notes/agents/NOTE_nav.md for the connection steps.
 * ========================================================================== */

#define NAV_MAX_ITEMS       16U

/* One waypoint.  Same fields as the mission item of the MAVLink agent. */
typedef struct
{
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_cm;                /* above home, up = positive             */
    uint16_t hold_s;                /* stay there this long, without a break */
    uint16_t accept_radius_cm;      /* must stay this close meanwhile; the   */
                                    /* time starts at a quarter.  0 = 200    */
} nav_item_t;

typedef enum
{
    NAV_OFF = 0,                    /* the pilot has everything              */
    NAV_HOLD,
    NAV_MISSION,
    NAV_RTL,
    NAV_LAND,
    NAV_RELEASE,                    /* pilot steers, nav still has the       */
                                    /* throttle until the stick meets it     */
} nav_mode_t;

typedef enum
{
    NAV_STEP_NONE = 0,
    NAV_STEP_CLIMB,                 /* RTL: straight up to the safe height   */
    NAV_STEP_FLY,                   /* to the waypoint, or home              */
    NAV_STEP_WAIT,                  /* at the waypoint; or level after a     */
                                    /* sensor fault, so the pilot can react; */
                                    /* in RTL: level, radio just lost        */
    NAV_STEP_DOWN,                  /* landing, 1 m/s                        */
    NAV_STEP_TOUCHDOWN,             /* landing, last part (fs_descent)       */
    NAV_STEP_LANDED,                /* stop_motors is set                    */
} nav_step_t;

/* Why nav left what it was told to do.  Stays until the next command. */
typedef enum
{
    NAV_FAULT_NONE = 0,
    NAV_FAULT_GPS,
    NAV_FAULT_HEADING,              /* or attitude                           */
    NAV_FAULT_ALTITUDE,
    NAV_FAULT_LINK,                 /* radio lost                            */
    NAV_FAULT_SLOW,                 /* did not get there in time (wind?)     */
    NAV_FAULT_TILT,                 /* fs_descent stopped the motors         */
    NAV_FAULT_TIME_LIMIT,           /* the same                              */
    NAV_FAULT_FAR,                  /* RTL: too far from home, landing here  */
} nav_fault_t;

/* Answer to a command.  Anything but OK: nothing has changed. */
typedef enum
{
    NAV_OK = 0,
    NAV_ERR_NOT_FLYING,
    NAV_ERR_STICKS,                 /* roll / pitch stick not in the middle  */
    NAV_ERR_GPS,
    NAV_ERR_HEADING,
    NAV_ERR_ALTITUDE,
    NAV_ERR_HOME,                   /* no position at arming                 */
    NAV_ERR_ITEMS,                  /* empty, too many, or a bad item        */
    NAV_ERR_LINK,                   /* hold, mission: no radio               */
    NAV_ERR_FAR,                    /* RTL: farther away than rtl_max_m      */
} nav_result_t;

typedef struct
{
    fix16_t max_lean_deg;           /* 15 at first; limited to 5..25         */
    fix16_t speed_mps;              /* mission and RTL, limited to 0.5..8    */
    int32_t rtl_alt_cm;             /* above home, limited to 300..10000     */

    /* RTL limits.  At either one it stops, waits 5 s and lands where it is.
     * Time: 60 s + 1 s per metre + 2 s per metre of climb, but at most this.
     * Distance: 20 m more is allowed for GPS error and wind.  Waypoints beyond
     * it are refused, or a mission could go where RTL cannot come back from. */
    int32_t rtl_max_s;              /* limited to 20..900                    */
    int32_t rtl_max_m;              /* from home, limited to 20..2000        */
} nav_config_t;

typedef struct
{
    uint32_t now_ms;
    bool     armed;

    const pos_est_t *est;           /* after pos_est_predict() / _gps()      */
    fix16_t  heading_deg;           /* nose from TRUE north, clockwise +     */
    bool     heading_valid;
    uint32_t heading_ms;            /* when it was measured                  */

    int32_t  altitude_cm;           /* barometer estimate, any zero point    */
    fix16_t  climb_cm_s;            /* its climb rate, up = positive         */
    bool     altitude_valid;
    uint32_t altitude_ms;           /* last barometer SAMPLE                 */

    fix16_t  accel_g[3];            /* low-pass filtered, FRD                */
    fix16_t  gyro_dps[3];
    fix16_t  roll_deg;              /* with the level trim, as the angle     */
    fix16_t  pitch_deg;             /* loop sees it                          */
    fix16_t  throttle;              /* what the motors get now, 0..1         */

    bool     stick_valid;           /* radio link up                         */
    bool     alt_hold;              /* the pilot flies with altitude hold    */
    uint8_t  mode_switch;           /* its position; any change = takeover   */
    fix16_t  stick_roll_deg;
    fix16_t  stick_pitch_deg;
    fix16_t  stick_throttle;        /* 0..1                                  */
} nav_input_t;

typedef struct
{
    bool     use_attitude;          /* use roll_deg / pitch_deg, else sticks */
    bool     use_throttle;          /* use throttle, else the stick          */
    bool     stop_motors;           /* landed: disarm now                    */
    fix16_t  roll_deg;              /* + = right side down                   */
    fix16_t  pitch_deg;             /* + = nose up                           */
    fix16_t  throttle;

    nav_mode_t  mode;
    nav_step_t  step;
    nav_fault_t fault;
    bool     gps_ok, heading_ok, altitude_ok;   /* right now                 */
    bool     home_ok;               /* RTL is possible                       */
    uint8_t  item;                  /* mission: item now, 0..count-1         */
    bool     mission_done;          /* all items flown: holding at the last  */
    fix16_t  target_m[2];           /* north, east in the pos_est frame      */
    int32_t  target_alt_cm;         /* same zero point as altitude_cm        */
} nav_output_t;

typedef struct
{
    nav_config_t cfg;
    fix16_t  acc_max;               /* m/s^2 that the largest lean gives     */

    bool     started;               /* last_ms is set                        */
    uint32_t last_ms;
    nav_output_t out;

    /* inputs that passed the checks */
    pos_est_output_t p;
    fix16_t  heading_deg;
    bool     heading_seen, alt_seen;
    uint32_t heading_good_ms, alt_good_ms;
    int32_t  alt_cm;
    uint32_t alt_sample_ms;
    bool     sticks_centred;
    fix16_t  att_roll, att_pitch, thr_now;

    /* home, taken while armed on the ground */
    bool     home_pos_ok, home_alt_ok;
    fix16_t  home_m[2];
    int32_t  home_alt_cm;

    /* horizontal */
    fix16_t  target_m[2];
    bool     target_is_here;        /* captured, not a place on the map      */
    bool     braking;               /* stop first, then capture              */
    uint8_t  resets_seen;
    fix16_t  last_pos[2];
    fix16_t  vel_target[2];
    fix16_t  acc_i[2];              /* m/s^2: what the wind takes            */
    fix16_t  lean[2];               /* roll, pitch setpoints, rate limited   */

    /* vertical */
    int32_t  target_alt_cm;
    fix16_t  climb_target;          /* cm/s                                  */
    int64_t  thr_i_q32;             /* wind-up of the climb control          */
    fix16_t  thr;
    fs_descent_t fs;                /* hover throttle, climb rate, touchdown */

    /* timing */
    uint32_t step_ms;               /* start of this step                    */
    uint32_t leg_ms, leg_limit_ms;
    bool     at_item;               /* the hold time runs                    */
    uint32_t at_item_ms;
    bool     blocked;               /* asked to go down, but does not        */
    uint32_t blocked_ms;

    /* pilot */
    bool     link_ok;
    bool     levelling;             /* first second without radio            */
    uint32_t levelling_ms;
    bool     pilot_alt_hold;        /* at the last tick with radio           */
    bool     switch_seen;
    uint8_t  switch_ref;            /* mode switch when nav started          */
    bool     stick_seen;
    fix16_t  stick_ref;             /* throttle stick when nav started       */
    fix16_t  stick_prev;
    bool     thr_to_stick;

    /* zero point and scale of pos_est, to convert the waypoints */
    bool     geo_ok;
    int32_t  geo_lat_e7, geo_lon_e7, geo_north_scale, geo_east_scale;

    /* mission, in local metres */
    uint8_t  items;
    struct
    {
        fix16_t  pos_m[2];
        int32_t  alt_cm;            /* above home                            */
        uint16_t hold_s, radius_cm;
    } item[NAV_MAX_ITEMS];
} nav_t;

void nav_default_config(nav_config_t *cfg);
void nav_init(nav_t *n, const nav_config_t *cfg);

/* Every control tick, armed or not, flying by hand or not: it also learns the
 * hover throttle and remembers home.  Does its work every 10 ms. */
void nav_update(nav_t *n, const nav_input_t *in, nav_output_t *out);

/* Commands.  They need a running nav_update(). */
nav_result_t nav_hold(nav_t *n);
nav_result_t nav_mission(nav_t *n, const nav_item_t *items, uint32_t count);
nav_result_t nav_rtl(nav_t *n);
nav_result_t nav_land(nav_t *n);            /* also without GPS: level, down */
void         nav_release(nav_t *n);         /* the same as a pilot takeover  */

#endif
