#ifndef FS_DESCENT_H
#define FS_DESCENT_H

#include <stdint.h>
#include <stdbool.h>

#include "fix16.h"

/* ============================================================================
 * FAILSAFE DESCENT
 *
 * Brings an airborne drone down when the radio link is lost.  This module only
 * decides the throttle and when to disarm; the caller holds the attitude level
 * and owns arming.  No hardware access, integers only.
 *
 *   BARO  : climb-rate PI control to -50 cm/s
 *   BLIND : barometer stale: nothing measures height, so it must never climb.
 *           Starts at 70% of the learned hover (91% if that was 30% too high)
 *           and ramps down: a hard landing.  Never back to BARO.
 *
 * TOUCHDOWN in BARO needs all of these for 1 s without a break, so that no
 * single sensor can cut the motors in the air:
 *   - throttle at or below 60% of the hover reference (cannot stay up on that)
 *   - accelerometer near 1 g (a drone falling at 60% thrust reads about 0.6 g;
 *     on the ground the ground makes up the rest)
 *   - all gyro axes quiet
 *   - climb rate near zero
 * In BARO the throttle gets that low only through a test: asked to descend but
 * not descending, lower the throttle; if the drone starts to fall it was still
 * flying, and the throttle comes back.
 *
 * TOUCHDOWN in BLIND: 1 g proves nothing, a fast fall reads that too (air drag).
 * Instead: does the accelerometer follow the throttle?  Move the throttle by 20%
 * of hover for 0.5 s and back.  In the air the reading moves by 0.14 g or more,
 * on the ground it does not.  Compared with the average of before and after,
 * so that drag which grows while it falls cancels out.  Twice in a row.
 * If this never answers, the motors stop after 15 s.
 * ========================================================================== */

typedef enum
{
    FS_DESCENT_OFF = 0,
    FS_DESCENT_BARO,
    FS_DESCENT_BLIND,
} fs_descent_mode_t;

typedef enum
{
    FS_DESCENT_RUNNING = 0,
    FS_DESCENT_TOUCHDOWN,       /* the rest: disarm now */
    FS_DESCENT_TIME_LIMIT,
    FS_DESCENT_TILT,
} fs_descent_result_t;

typedef struct
{
    uint32_t now_ms;
    fix16_t  dt_s;
    bool     baro_fresh;
    bool     baro_new;          /* a sample arrived since the last call   */
    fix16_t  vs_cm_s;           /* estimated climb rate, up = positive    */
    fix16_t  vel_p;             /* throttle per (cm/s): ALT_VEL_P         */
    fix16_t  vel_i;             /* throttle per (cm/s)*s: ALT_VEL_I       */
    fix16_t  accel_g[3];        /* low-pass filtered, see accel_is_body   */
    bool     accel_is_body;     /* true: body axes, a lean is corrected here.
                                 * false: [2] is already the vertical part */
    fix16_t  gyro_dps[3];
    fix16_t  roll_deg;
    fix16_t  pitch_deg;
    fix16_t  throttle;          /* what the motors get now                */
    int32_t  altitude_cm;       /* barometer estimate                     */
} fs_descent_input_t;

/* Throttles ending in _q32 are Q32.32: the slow ramp moves less than one
 * Q16.16 count per 2 ms tick. */
typedef struct
{
    int64_t  hover_q32;         /* throttle that just carries the weight  */
    bool     flying;            /* it has really left the ground          */
    bool     lift_timing;
    uint32_t lift_ms;
    int32_t  ground_cm;         /* altitude when the throttle was low     */
    fix16_t  learn_s;           /* flying time learned from, up to 3 s    */
    fix16_t  up_cm_s;           /* climb rate, also from the accelerometer */
    fix16_t  acc_err;           /* accelerometer error found so, cm/s^2   */
    fix16_t  still_s;           /* time on the ground it was averaged over */

    fs_descent_mode_t mode;
    uint32_t start_ms;
    int64_t  out_q32;           /* commanded throttle                     */
    int64_t  blind_q32;         /* BLIND: where the ramp is               */
    uint32_t blind_ms;          /* BLIND: since when                      */
    uint8_t  probe;             /* BLIND: 0 waiting, 1 throttle moved, 2 back */
    uint32_t probe_ms;
    fix16_t  probe_lpf;         /* thrust reading, g                      */
    fix16_t  probe_before;
    fix16_t  probe_during;
    int64_t  i_q32;             /* BARO: integral part                    */
    fix16_t  vs_lpf;
    fix16_t  vs_target;         /* BARO: eases in to -50 cm/s             */
    bool     testing;           /* BARO: lowering the throttle to feel for the ground
                                 * BLIND: the first of two probes said ground */
    bool     still_timing;      /* asked to descend, but not descending   */
    uint32_t still_ms;
    bool     ground_timing;     /* BARO: every touchdown condition holds  */
    uint32_t ground_ms;

    bool     stick_seen;
    fix16_t  stick_prev;
} fs_descent_t;

void fs_descent_init(fs_descent_t *fd);

/* Call every tick while disarmed (throttle 0) or flying normally.  Notices when the drone has
 * left the ground and from then on measures its hover throttle: in the air the
 * accelerometer reads thrust / weight, so hover = throttle / reading, for any
 * drone.  On the ground it reads 1 g whatever the throttle: nothing to learn. */
void fs_descent_learn(fs_descent_t *fd, const fs_descent_input_t *in);
void fs_descent_forget(fs_descent_t *fd);       /* on arming */
bool fs_descent_flying(const fs_descent_t *fd);

/* Start from the throttle in use right now, so there is no step. */
void fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                      fix16_t vs_cm_s, bool baro_fresh);
void fs_descent_stop(fs_descent_t *fd);
bool fs_descent_active(const fs_descent_t *fd);

/* One control tick.  Anything but RUNNING means: disarm now. */
fs_descent_result_t fs_descent_update(fs_descent_t *fd, const fs_descent_input_t *in);
fix16_t fs_descent_throttle(const fs_descent_t *fd);

/* Link back: true once the pilot's stick is within 3% of the current throttle
 * or has just moved across it.  Call _link_back() when the link returns. */
void fs_descent_link_back(fs_descent_t *fd);
bool fs_descent_stick_matches(fs_descent_t *fd, fix16_t stick);

#endif
