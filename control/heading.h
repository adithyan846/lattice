#ifndef HEADING_H
#define HEADING_H

#include <stdbool.h>
#include <stdint.h>

#include "fix16.h"

/*
 * NOSE HEADING FROM TRUE NORTH (input for pos_est.h)
 *
 * Fast but drifting:  yaw rate from the gyro, integrated every tick (500 Hz).
 * Slow but not drifting: compass, tilt compensated (20 Hz, late, disturbed).
 *
 * Frame: FRD body.  roll + = right side down, pitch + = nose up,
 * heading + = clockwise from above, 0 = true north, 90 = east.
 *
 * SAFETY RULES
 *   - Not calibrated, or a senseless configuration: never valid.
 *   - The first heading comes from the compass alone, so it is taken only
 *     while `on_ground` (disarmed, motors off).  In flight a compass that
 *     disagrees with the gyro is ignored, and after 5 s the heading becomes
 *     invalid.  It is never replaced by the disagreeing value.
 *   - A disturbance that is steady and small (under about 15 deg) can NOT be
 *     seen from the inside.  Measure the motors' effect, see NOTE_heading.md.
 *
 * No floats, no hardware access, no waiting.  Not connected to anything yet.
 */

/* corrected = (raw - hard_iron) * soft_iron, per axis */
typedef struct
{
    bool     calibrated;            /* false (e.g. all zero): never valid    */
    int32_t  hard_iron_mg[3];       /* FRD, milli-Gauss                      */
    fix16_t  soft_iron[3];          /* 1.0 = no change                       */
    int32_t  field_mg;              /* Earth field strength at this place    */
    fix16_t  dip_deg;               /* field below horizontal, + = down      */
    fix16_t  declination_deg;       /* true minus magnetic north, + = east   */
    uint32_t mag_delay_ms;          /* age of a sample when it is read       */
} heading_cfg_t;

/* The IST8310 driver reads the conversion that it started at the previous
 * read, 50 ms earlier at 20 Hz.  It takes 6 ms (datasheet v1.5, 3.1.2, 16x
 * average), so its middle is 47 ms old.  Change this with the read period. */
#define HEADING_IST8310_DELAY_MS   47U
#define HEADING_MAX_DELAY_MS       150U

/* What the 500 Hz loop knows at this tick. */
typedef struct
{
    fix16_t gyro_dps[3];            /* bias removed, FRD                     */
    fix16_t roll_deg;               /* attitude WITHOUT the pilot level trim */
    fix16_t pitch_deg;
    bool    att_valid;
    bool    on_ground;              /* disarmed: may start from the compass  */
} heading_input_t;

/* What happened to a compass sample. */
typedef enum
{
    HEADING_MAG_USED = 0,
    HEADING_MAG_WAITING,            /* good, collecting before (re)starting  */
    HEADING_MAG_NOT_READY,          /* no calibration or no attitude         */
    HEADING_MAG_DUPLICATE,          /* already seen                          */
    HEADING_MAG_STALE,              /* read too long ago                     */
    HEADING_MAG_RANGE,              /* impossible value                      */
    HEADING_MAG_TILT,               /* drone tilted too far                  */
    HEADING_MAG_STRENGTH,           /* field too strong or too weak          */
    HEADING_MAG_DIP,                /* field points up or down wrongly       */
    HEADING_MAG_DISAGREES,          /* does not fit the gyro                 */
    HEADING_MAG_RESULTS             /* number of results                     */
} heading_mag_result_t;

typedef struct
{
    fix16_t  heading_deg;           /* 0 <= h < 360, from TRUE north         */
    bool     valid;
    bool     coasting;              /* gyro only: no good sample for 0.5 s   */
    uint32_t mag_age_ms;            /* since the last sample used            */
    uint8_t  resets;                /* +1 each time the heading is set anew  */
    int32_t  field_mg;              /* last corrected sample: strength       */
    fix16_t  dip_deg;               /* and dip, to compare with the config   */
} heading_output_t;

#define HEADING_HIST_LEN   20       /* x 10 ms = 200 ms of past attitudes    */

typedef struct
{
    uint32_t t_ms;
    uint32_t yaw;
    fix16_t  roll, pitch;
} heading_hist_t;

typedef struct
{
    heading_cfg_t cfg;
    bool     cfg_ok;

    /* Angles that wrap by themselves: the full uint32 range is one turn.
     * heading = yaw (gyro only, never corrected) + offset (from the compass) */
    uint32_t yaw, offset;
    bool     locked;                /* offset has been set                   */
    bool     valid;                 /* and has recent compass support        */
    bool     running;               /* yaw is being integrated               */
    bool     on_ground;
    uint32_t pending_us;            /* ticks without attitude, to catch up   */
    uint32_t last_tick_ms;          /* last tick with an attitude            */
    uint32_t last_good_ms;
    uint8_t  resets;

    heading_hist_t hist[HEADING_HIST_LEN];
    uint32_t hist_next, hist_count;

    uint32_t last_sample_ms;
    bool     sample_seen;

    /* run of samples that agree with each other */
    uint32_t cand_n, cand_ref;
    int64_t  cand_sum;

    int32_t  field_mg;
    fix16_t  dip_deg;
} heading_t;

/* Returns false if the configuration is not usable (never valid then). */
bool heading_init(heading_t *h, const heading_cfg_t *cfg);

/* Every control tick.  dt_us = REAL time since the previous call. */
void heading_update(heading_t *h, const heading_input_t *in,
                    uint32_t dt_us, uint32_t now_ms);

/* With the latest compass sample (compass_data_t.mag_mg, timestamp_ms), after
 * heading_update().  May be called every tick: a seen sample is ignored. */
heading_mag_result_t heading_mag(heading_t *h, const int32_t mag_mg[3],
                                 uint32_t sample_ms, uint32_t now_ms);

/* Check `valid` every time; it also drops if heading_update() stops. */
void heading_get(const heading_t *h, uint32_t now_ms, heading_output_t *out);

/* ============================================================================
 * CALIBRATION (on the bench, disarmed)
 *
 * Turn the drone slowly so that each of its six sides points along the field.
 * Pass 1 finds the largest and smallest value per axis: the middle is the hard
 * iron, the half-width the soft iron.  Pass 2, the same turns again, checks
 * the result: an incomplete pass 1 gives a wrong middle, and only new data
 * shows that.
 * ========================================================================== */
typedef enum
{
    HEADING_CAL_RUNNING = 0,
    HEADING_CAL_OK,
    HEADING_CAL_FEW_SAMPLES,
    HEADING_CAL_RADIUS,             /* an axis was not turned fully, or the  */
                                    /* field here is not the expected one    */
    HEADING_CAL_SIDES,              /* pass 2: not all six sides seen        */
    HEADING_CAL_UNEVEN,             /* pass 2: strength changes with angle   */
} heading_cal_result_t;

typedef struct
{
    int32_t  field_mg;
    int32_t  min[3], max[3];
    uint32_t count;
    bool     checking;              /* pass 2 */
    int32_t  hard_iron_mg[3];
    fix16_t  soft_iron[3];
    int32_t  len_min, len_max;      /* corrected strength seen in pass 2     */
    uint8_t  sides;                 /* bit 0..5 = +x -x +y -y +z -z          */
} heading_cal_t;

void heading_cal_start(heading_cal_t *c, int32_t field_mg);
void heading_cal_add(heading_cal_t *c, const int32_t mag_mg[3]);

/* End of pass 1.  RUNNING = go on with pass 2, anything else = failed. */
heading_cal_result_t heading_cal_solve(heading_cal_t *c);

/* End of pass 2.  Only OK writes hard_iron_mg, soft_iron, field_mg and
 * calibrated into cfg; the other fields are left alone. */
heading_cal_result_t heading_cal_finish(const heading_cal_t *c, heading_cfg_t *cfg);

#endif
