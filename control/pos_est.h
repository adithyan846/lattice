#ifndef POS_EST_H
#define POS_EST_H

#include <stdbool.h>
#include <stdint.h>

#include "fix16.h"
#include "gps.h"

/*
 * POSITION AND VELOCITY ESTIMATOR (for a later position hold)
 *
 * Fast but drifting:  accelerometer, integrated every loop tick (500 Hz).
 * Slow but not drifting: GPS position and velocity (5 Hz, late).
 * The estimator integrates the first and pulls it gently towards the second.
 *
 * Frame: local NED in metres, relative to a home point.
 *     [0] = north, [1] = east, [2] = down
 *
 * The accelerometer measures SPECIFIC FORCE (everything except gravity), so
 * a still, level drone reads (0, 0, -1 g) in FRD.  The acceleration is
 *     a_earth = R(roll, pitch, heading) * f + (0, 0, +g)
 *
 * HEADING must be the direction of the NOSE from TRUE north, tilt
 * compensated and gyro smoothed.  Not good enough: compass_data_t.heading_cdeg
 * (magnetic, level only) and gps_data_t.heading_e5 (direction of travel,
 * meaningless in hover).
 *
 * No floats, no hardware access, no waiting.  Not connected to anything yet.
 */

#define POS_EST_HIST_LEN   25       /* x 20 ms = 500 ms of past states */

/* What the 500 Hz loop knows at this tick. */
typedef struct
{
    int32_t  accel_mg[3];           /* specific force, FRD body, milli-g      */
    fix16_t  roll_deg;              /* attitude WITHOUT the pilot level trim: */
    fix16_t  pitch_deg;             /* it must match the raw accel axes       */
    bool     att_valid;
    uint32_t att_ms;                /* when accel and attitude were measured  */
    fix16_t  heading_deg;           /* nose from true north, clockwise +      */
    bool     heading_valid;
    uint32_t heading_ms;
} pos_est_input_t;

typedef struct
{
    fix16_t  pos_m[3];              /* NED from home   */
    fix16_t  vel_mps[3];            /* NED             */
    bool     horiz_valid;           /* north and east may be used             */
    bool     down_valid;            /* down may be used (GPS height is poor:  */
                                    /* do not use it for altitude hold)       */
    bool     degraded;              /* no good fix for 0.5 s: coasting        */
    bool     gps_only;              /* no usable heading or attitude: north / */
                                    /* east follow GPS alone, slow and rough  */
    uint32_t gps_age_ms;            /* since the last fix used (horizontal)   */
    uint8_t  horiz_resets;          /* +1 each time the position is set anew  */
    uint8_t  down_resets;           /* (it JUMPS): move the hold target too   */
} pos_est_output_t;

/* What happened to a GPS solution (horizontal part). */
typedef enum
{
    POS_EST_GPS_USED = 0,
    POS_EST_GPS_RESET,              /* used to start or restart the estimate  */
    POS_EST_GPS_WAITING,            /* good, collecting 1 s before starting   */
    POS_EST_GPS_DUPLICATE,          /* already seen: not fresh                */
    POS_EST_GPS_STALE,              /* received too long ago                  */
    POS_EST_GPS_BAD_FIX,            /* no 3D fix, few satellites, inaccurate  */
    POS_EST_GPS_JUMP,               /* does not fit the estimate              */
} pos_est_gps_result_t;

/* North + east, and down, are started, checked and lost separately. */
typedef struct
{
    bool     ready;
    bool     homed;                 /* home is final, never moves again       */
    uint32_t last_good_ms;
    uint8_t  resets;

    /* restart candidate: a run of fixes that agree with each other */
    uint32_t cand_n, cand_start_ms, cand_last_ms;
    int64_t  cand_pos[3], cand_vel[3];
} pos_est_group_t;

typedef struct
{
    uint32_t t_ms;
    fix16_t  pos[3];
    fix16_t  vel[3];
} pos_est_hist_t;

typedef struct
{
    /* Q31.32: v * dt at 500 Hz is only ~1 LSB of Q16.16 at 1 cm/s */
    int64_t  pos_q32[3];            /* m, NED                     */
    int64_t  vel_q32[3];            /* m/s, NED                   */
    int64_t  bias_q32[3];           /* accelerometer bias, m/s^2, BODY frame */

    int32_t  sr, cr, sp, cp, sy, cy;    /* Q30 sines of the last attitude */
    bool     use_accel_h;           /* last tick used accel for north/east */
    bool     use_accel_d;           /* last tick used accel for down       */

    pos_est_hist_t hist[POS_EST_HIST_LEN];
    uint32_t hist_next, hist_count;

    int32_t  home_lat_e7, home_lon_e7, home_alt_mm;
    int32_t  north_scale, east_scale;   /* metres per 1e-7 degree, Q32 */

    pos_est_group_t horiz, down;
    uint32_t last_predict_ms;
    uint32_t last_itow_ms;
    bool     itow_seen;
    uint32_t gps_delay_ms;
} pos_est_t;

/* gps_delay_ms: how old a GPS solution already is when it is received. */
void pos_est_init(pos_est_t *e, uint32_t gps_delay_ms);

/* Every control tick.  dt_us = time since the previous call. */
void pos_est_predict(pos_est_t *e, const pos_est_input_t *in,
                     uint32_t dt_us, uint32_t now_ms);

/* With the latest GPS solution, after pos_est_predict().  May be called every
 * tick: a solution seen before is ignored. */
pos_est_gps_result_t pos_est_gps(pos_est_t *e, const gps_data_t *gps, uint32_t now_ms);

/* Check the valid flags every time; they also drop if predict() stops. */
void pos_est_get(const pos_est_t *e, uint32_t now_ms, pos_est_output_t *out);

#endif
